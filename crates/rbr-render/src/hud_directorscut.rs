//! Packed GPU atlas & 1:1 overlay renderer for shipped `Plugins/DirectorsCut.dll` v1.0.0
//! (`compass512.dds`, `logos1024.dds`, `pluginMenu1024.dds`, left menu, mode badge, tooltips,
//! shortcuts footer, 2.5 s FOV/Near HUD, rotated Car Compass, Notifier toast, `Ctrl+H` Debug Data,
//! Help/Shortcuts panels, 10-page Tutorial, and RIP Richard FrontEnd Memorial).
//!
//! Renders inside the existing `hud.wgsl` pipeline via `@binding(7)` (`mode == 7.0`) with **0**
//! extra GPU render pipelines.
//!
//! Provenance: directorscut_dll:0x10022b10, directorscut_dll:0x10024670, directorscut_dll:0x100248e0, directorscut_dll:0x10027cb0, directorscut_dll:0x10028520, directorscut_dll:0x100546d0, directorscut_dll:0x10054e70, directorscut_dll:0x100554d0, directorscut_dll:0x10055630, directorscut_dll:0x10078c70, directorscut_dll:0x100793b0, directorscut_dll:0x1007bc30, directorscut_dll:0x10087960

use std::fs;
use std::path::Path;

use rbr_formats::dds::DdsImage;
use rbr_formats::vfs::resolve_path_ci;

use crate::hud::HudBatch;

const DC_ATLAS_W: u32 = 2560;
const DC_ATLAS_H: u32 = 1024;

/// UV sub-rectangles inside the packed `2560×1024` [`DirectorsCutHudAtlas`].
pub mod dc_uv {
    const W: f32 = 2560.0;
    const H: f32 = 1024.0;
    /// Horizontal DC Banner inside `logos1024.dds` (`px 0,149..1024,298`, `0x10054ce5`).
    pub const BANNER: ([f32; 2], [f32; 2]) = ([0.0 / W, 149.0 / H], [1024.0 / W, 298.0 / H]);
    /// Square Toast Icon inside `logos1024.dds` (`px 0,350..256,606`, `0x10055473`).
    pub const ICON: ([f32; 2], [f32; 2]) = ([0.0 / W, 350.0 / H], [256.0 / W, 606.0 / H]);
    /// Pacenote Illustration inside `logos1024.dds` (`px 310,350..978,606`, `0x100898a1`).
    pub const PACENOTE_ILLUS: ([f32; 2], [f32; 2]) =
        ([310.0 / W, 350.0 / H], [978.0 / W, 606.0 / H]);
    /// FrontEnd Plugins->Directors Cut backdrop inside `pluginMenu1024.dds` (`1024×576`, `0x10028520`).
    pub const PLUGIN_BACKDROP: ([f32; 2], [f32; 2]) =
        ([1024.0 / W, 0.0 / H], [2048.0 / W, 576.0 / H]);
    /// Car Compass dial inside `compass512.dds` (`512×512`, `0x10022b10`).
    pub const COMPASS: ([f32; 2], [f32; 2]) = ([2048.0 / W, 0.0 / H], [2560.0 / W, 512.0 / H]);
}

/// Decoded & packed `Rgba8UnormSrgb` GPU atlas for shipped `DirectorsCut` DDS assets.
pub struct DirectorsCutHudAtlas {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    pub has_logos: bool,
    pub has_plugin_menu: bool,
    pub has_compass: bool,
}

impl DirectorsCutHudAtlas {
    #[must_use]
    pub fn empty() -> Self {
        Self {
            width: 1,
            height: 1,
            rgba: vec![0, 0, 0, 0],
            has_logos: false,
            has_plugin_menu: false,
            has_compass: false,
        }
    }

    #[must_use]
    pub fn available(&self) -> bool {
        self.has_logos || self.has_plugin_menu || self.has_compass
    }

    /// Loads and packs `Plugins/DirectorsCut/data/textures/{logos1024,pluginMenu1024,compass512}.dds`.
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        let Some(root) = game_root else {
            return Self::empty();
        };
        let Some(tex_dir) = resolve_path_ci(root, "Plugins/DirectorsCut/data/textures") else {
            return Self::empty();
        };
        let load_dds = |name: &str| -> Option<DdsImage> {
            let p = resolve_path_ci(&tex_dir, name)?;
            let bytes = fs::read(&p).ok()?;
            DdsImage::parse(&bytes).ok()
        };
        let logos = load_dds("logos1024.dds");
        let plugin_menu = load_dds("pluginMenu1024.dds");
        let compass = load_dds("compass512.dds");
        if logos.is_none() && plugin_menu.is_none() && compass.is_none() {
            return Self::empty();
        }

        let mut rgba = vec![0u8; (DC_ATLAS_W as usize) * (DC_ATLAS_H as usize) * 4];
        let blit = |dst: &mut [u8], img: &DdsImage, dst_x: u32, dst_y: u32, max_w: u32, max_h: u32| -> bool {
            let Ok(src_rgba) = img.decode_rgba8(0) else {
                return false;
            };
            let copy_w = img.width.min(max_w);
            let copy_h = img.height.min(max_h);
            for y in 0..copy_h {
                let src_row = (y * img.width * 4) as usize;
                let dst_row = (((dst_y + y) * DC_ATLAS_W + dst_x) * 4) as usize;
                let len = (copy_w * 4) as usize;
                if src_row + len <= src_rgba.len() && dst_row + len <= dst.len() {
                    dst[dst_row..dst_row + len].copy_from_slice(&src_rgba[src_row..src_row + len]);
                }
            }
            true
        };

        let has_logos = logos.as_ref().is_some_and(|img| blit(&mut rgba, img, 0, 0, 1024, 1024));
        let has_plugin_menu = plugin_menu
            .as_ref()
            .is_some_and(|img| blit(&mut rgba, img, 1024, 0, 1024, 576));
        let has_compass = compass
            .as_ref()
            .is_some_and(|img| blit(&mut rgba, img, 2048, 0, 512, 512));

        Self {
            width: DC_ATLAS_W,
            height: DC_ATLAS_H,
            rgba,
            has_logos,
            has_plugin_menu,
            has_compass,
        }
    }
}

/// Active mode badge rendered by `DirectorsCut` (`0x10054e70`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcHudModeBadge {
    Setup,
    Action,
    Recording,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcHudMenuRow {
    pub label: String,
    pub value: String,
    pub enabled: bool,
    pub selected: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcHudMenuPanel {
    pub title: String,
    pub rows: Vec<DcHudMenuRow>,
    pub tooltip: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcHudHelpPanel {
    pub title: String,
    pub lines: Vec<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcHudTutorialPanel {
    pub page_idx: usize,
    pub page_count: usize,
    pub title: String,
    pub body: String,
    pub show_pacenote_illustration: bool,
    pub show_compass_example: bool,
    pub show_fov_near_example: bool,
    pub example_menu: Option<DcHudMenuPanel>,
    pub example_action_note: Option<String>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DcHudDebugData {
    pub cam_pos: [f32; 3],
    pub cam_near: f32,
    pub cam_near_raw: f32,
    pub cam_fov: f32,
    pub car_rel_yaw_deg: f32,
    pub on_screen_ndc: [f32; 2],
    pub chase_blend: f32,
    pub helmet_yaw_deg: f32,
    pub helmet_pitch_deg: f32,
    pub helmet_blend: f32,
    pub main_loop_id: u32,
    pub replay_loop_id: u32,
}

/// Per-frame `DirectorsCut` HUD overlay state supplied by `rbr-viewer` to `HudRenderer`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DirectorsCutOverlay {
    pub active: bool,
    pub menu_background_opacity: u8,
    pub mode_badge: Option<DcHudModeBadge>,
    pub main_menu: Option<DcHudMenuPanel>,
    pub shortcuts_footer: Vec<(String, String)>,
    pub fov_near_hud: Option<(f32, f32)>,
    pub compass: Option<(f32, f32)>,
    pub toast: Option<String>,
    pub debug_data: Option<DcHudDebugData>,
    pub help_or_hotkeys: Option<DcHudHelpPanel>,
    pub tutorial: Option<DcHudTutorialPanel>,
    pub frontend_plugin_backdrop: bool,
    pub memorial_scene_zero_overlay: bool,
}

// Retail RGBA palette from `DirectorsCut.dll!0x100e5980..0x100e5a00` (linearized via sRGB transfer)
fn dc_rgba(r: u8, g: u8, b: u8, a: u8) -> [f32; 4] {
    let lin = |c: u8| {
        let s = f32::from(c) / 255.0;
        if s <= 0.04045 {
            s / 12.92
        } else {
            ((s + 0.055) / 1.055).powf(2.4)
        }
    };
    [lin(r), lin(g), lin(b), f32::from(a) / 255.0]
}

fn dc_res_scale(sh: f32) -> f32 {
    if sh > 640.0 {
        1.0
    } else if sh >= 540.0 {
        1.05
    } else {
        1.15
    }
}

/// Renders all active `DirectorsCut` overlays (`0x10024670`, `0x10022b10`, `0x10054e70..0x1008e1f0`).
pub(crate) fn draw_directorscut_overlay(
    b: &mut HudBatch<'_>,
    dc: &DirectorsCutOverlay,
    atlas: &DirectorsCutHudAtlas,
    sw: f32,
    sh: f32,
) {
    if !dc.active || !sw.is_finite() || !sh.is_finite() || sw <= 0.0 || sh <= 0.0 {
        return;
    }
    let rs = dc_res_scale(sh);
    let unit = (sh / 720.0).max(0.5) * rs;
    let panel_bg = dc_rgba(0, 0, 0, dc.menu_background_opacity.max(40));
    let col_white = dc_rgba(255, 255, 255, 220);
    let col_yellow = dc_rgba(255, 255, 100, 220);
    let col_green = dc_rgba(100, 255, 120, 220);
    let col_gray = dc_rgba(135, 135, 135, 220);
    let col_lavender = dc_rgba(185, 178, 255, 220);
    let col_selected = dc_rgba(185, 178, 255, 240);
    let col_crimson = dc_rgba(178, 42, 43, 255);

    // 1. FrontEnd Plugins -> Directors Cut backdrop (`0x10028520`)
    if dc.frontend_plugin_backdrop && atlas.has_plugin_menu {
        let aspect = 1024.0 / 576.0;
        let w = (sh * aspect).min(sw);
        let h = w / aspect;
        let x = (sw - w) * 0.5;
        let y = (sh - h) * 0.5;
        b.dc_quad(
            [x, y, w, h],
            dc_uv::PLUGIN_BACKDROP.0,
            dc_uv::PLUGIN_BACKDROP.1,
            [1.0, 1.0, 1.0, 1.0],
        );
    }

    // 2. FrontEnd RIP Richard Memorial Scene 0 text (`0x10027cb0`)
    if dc.memorial_scene_zero_overlay {
        let sx = sw / 640.0;
        let sy = sh / 480.0;
        let tx = (8.0 * sx).clamp(0.0, sw);
        let avail_w = (sw - tx).max(0.0);
        dc_draw_fitted_line(
            b,
            tx,
            (88.0 * sy).clamp(0.0, sh),
            avail_w,
            (21.0 * sy).min((sh - (88.0 * sy).clamp(0.0, sh)).max(0.0)),
            2.1 * unit,
            "REST IN PEACE,",
            col_white,
            DcTextAlign::Left,
        );
        dc_draw_fitted_line(
            b,
            tx,
            (109.0 * sy).clamp(0.0, sh),
            avail_w,
            (28.0 * sy).min((sh - (109.0 * sy).clamp(0.0, sh)).max(0.0)),
            2.4 * unit,
            "RICHARD!",
            col_yellow,
            DcTextAlign::Left,
        );
        let y3 = (442.0 * sy).clamp(0.0, sh);
        dc_draw_fitted_line(
            b,
            tx,
            y3,
            avail_w,
            (sh - y3).max(0.0),
            1.4 * unit,
            "Switch scenes with TAB, or use DC Freecam.",
            col_lavender,
            DcTextAlign::Left,
        );
    }

    // 3. Mode Badge bottom-right (`DirectorsCut.dll!0x10051350`, `0x10054e70..0x10055079`,
    //    `0x10055270..0x1005536f`, `A5-O1-2`, `A5-O4-1`, `A5-O5-1`):
    //    - `ACTION MODE`/`SETUP MODE`: `left = (W/H)*100 - 49.0`, `w = 35.0`, `h = 7.0`, `top = 86.0% H`
    //    - `REC`: `left = (W/H)*100 - 14.25`, `w = 8.0`, `h = 7.0`, `top = 86.0% H`
    if let Some(badge) = dc.mode_badge {
        let (lbl, col, right_off_h, w_h) = match badge {
            DcHudModeBadge::Action => ("ACTION MODE", col_green, 0.49_f32, 0.35_f32),
            DcHudModeBadge::Setup => ("SETUP MODE", col_yellow, 0.49_f32, 0.35_f32),
            DcHudModeBadge::Recording => ("REC", col_crimson, 0.1425_f32, 0.08_f32),
        };
        let bw = (w_h * sh).min(sw).max(0.0);
        let bh = (0.07 * sh).min(sh).max(0.0);
        let bx = (sw - right_off_h * sh).clamp(0.0, (sw - bw).max(0.0));
        let by = (0.86 * sh).clamp(0.0, (sh - bh).max(0.0));
        if bw > 0.0 && bh > 0.0 {
            b.rect(bx, by, bw, bh, panel_bg);
            let pad_x = (8.0 * unit).min(bw * 0.10);
            dc_draw_fitted_line(
                b,
                bx + pad_x,
                by,
                (bw - 2.0 * pad_x).max(0.0),
                bh,
                1.45 * unit,
                lbl,
                col,
                DcTextAlign::Center,
            );
        }
    }

    // 4. Main Left Menu + Banner + Tooltip + Shortcuts Footer (`0x10054ce5`, `0x10057123..0x10057168`,
    //    `0x100e6660 = [20.0, 3.3, 5.5, 46.0]` -> `top = 20.0% H`, `left = 5.5% H`, `w = 46.0% H`,
    //    `A5-O4-1`, `A5-O5-1`)
    if let Some(menu) = &dc.main_menu {
        let mx = (0.055 * sh).min(sw * 0.5);
        let mw = (0.46 * sh).min((sw - mx).max(0.0));
        draw_dc_menu_panel(
            b,
            menu,
            atlas,
            mx,
            0.20 * sh,
            mw,
            sw,
            sh,
            unit,
            panel_bg,
            col_white,
            col_gray,
            col_lavender,
            col_selected,
        );
    }

    if !dc.shortcuts_footer.is_empty() {
        let fh = (26.0 * unit).min(sh).max(0.0);
        let margin_b = (10.0 * unit).min((sh - fh).max(0.0));
        let fy = (sh - fh - margin_b).clamp(0.0, (sh - fh).max(0.0));
        let line: String = dc
            .shortcuts_footer
            .iter()
            .map(|(k, d)| format!("[{k}] {d}"))
            .collect::<Vec<_>>()
            .join("   ");
        let pad_outer = (12.0 * unit).min(sw * 0.10);
        let max_fw = (sw - 2.0 * pad_outer).max(0.0);
        let desired_w = b.text_width_unfloored(&line, 1.05 * unit) + 24.0 * unit;
        let fw = desired_w.min(max_fw).max(0.0);
        let fx = ((sw - fw) * 0.5).clamp(0.0, (sw - fw).max(0.0));
        if fw > 0.0 && fh > 0.0 {
            b.rect(fx, fy, fw, fh, panel_bg);
            let pad_x = (12.0 * unit).min(fw * 0.10);
            dc_draw_fitted_line(
                b,
                fx + pad_x,
                fy,
                (fw - 2.0 * pad_x).max(0.0),
                fh,
                1.05 * unit,
                &line,
                col_white,
                DcTextAlign::Left,
            );
        }
    }

    // 5. 2.5 s FOV & Near On-Screen HUD (`0x1007bc30..0x1007be31`, `0x1007bf50..0x1007c49b`,
    //    `A5-O4-1` / `R1-A5-1` / `R2-A5-1`: `left = (W/H)*100 - 30.0`, `w = 30.0% H`, `top = 18.0% H`,
    //    `bottom = 26.9% H`, with sanitized `FOV` and `NEAR` on 2 non-overlapping stacked rows)
    if let Some((fov, near)) = dc.fov_near_hud {
        let fov_s = if fov.is_finite() {
            fov.clamp(-999.9, 999.9)
        } else {
            0.0
        };
        let near_s = if near.is_finite() {
            near.clamp(-999.9, 999.9)
        } else {
            0.0
        };
        let fov_line = format!("FOV: {fov_s:.1} deg");
        let near_line = format!("NEAR: {near_s:.1} m");
        let w = (0.30 * sh).min(sw);
        let h = (0.269 - 0.18) * sh;
        let x = (sw - 0.30 * sh).max(0.0);
        let y = 0.18 * sh;
        b.rect(x, y, w, h, panel_bg);
        let pad_x = (10.0 * unit).min(w * 0.10);
        let avail_w = w - 2.0 * pad_x;
        let row_h = h * 0.5;
        if avail_w > 0.0 && row_h > 0.0 {
            // Fit both row SDF quad height (`[-1.5*sc, +10.3*sc]` = `11.8*sc <= 0.78*row_h`) and
            // horizontal SDF quad extent (`text_width_unfloored + 2.6*sc <= avail_w`) without the
            // `0.75` readability floor (`R2-A5-1`/`R3-A5-1`/`R3-A5-2`). Skip unreadable sub-`0.15`
            // text rather than clamping up to `0.15` and overflowing/overlapping tiny boxes.
            let w1 = b
                .text_width_unfloored(&fov_line, 1.0)
                .max(b.text_width_unfloored(&near_line, 1.0));
            let max_scale_h = (row_h * 0.78) / 12.0;
            let max_scale_w = avail_w / (w1 + 2.6).max(1e-3);
            let eff_scale = (1.15 * unit).min(max_scale_h).min(max_scale_w).min(64.0);
            if eff_scale >= 0.15 {
                let tx = x + pad_x + 1.3 * eff_scale;
                let ty1 = y + 0.5 * row_h - 4.4 * eff_scale;
                let ty2 = y + row_h + 0.5 * row_h - 4.4 * eff_scale;
                b.text_unfloored(tx, ty1, &fov_line, eff_scale, col_yellow);
                b.text_unfloored(tx, ty2, &near_line, eff_scale, col_yellow);
            }
        }
    }

    // 6. Rotated Car Compass (`0x10022b10`, `0x10055630`: right 26%*H, top 70%*H, diam 18%*H)
    if let Some((angle_deg, dist_m)) = dc.compass {
        draw_dc_compass(b, atlas, angle_deg, dist_m, sw, sh, unit, panel_bg, col_white, col_green);
    }

    // 7. Toast Notifier with square DC Icon (`0x100554d0`, `A5-O5-1`)
    if let Some(msg) = &dc.toast {
        let lines: Vec<&str> = msg.lines().collect();
        let max_lw = lines
            .iter()
            .map(|l| b.text_width_unfloored(l, 1.25 * unit))
            .fold(0.0f32, f32::max);
        let icon_sz = if atlas.has_logos {
            (40.0 * unit).min(sw * 0.25).min(sh * 0.60)
        } else {
            0.0
        };
        let w = (max_lw + icon_sz + 32.0 * unit).min(sw).max(0.0);
        let h = (lines.len().max(1) as f32 * 20.0 * unit + 18.0 * unit)
            .max(icon_sz + 14.0 * unit)
            .min(sh)
            .max(0.0);
        let x = ((sw - w) * 0.5).clamp(0.0, (sw - w).max(0.0));
        let y = (18.0 * unit).clamp(0.0, (sh - h).max(0.0));
        if w > 0.0 && h > 0.0 {
            b.rect(x, y, w, h, panel_bg);
            let pad_x = (8.0 * unit).min(w * 0.08);
            let mut tx = x + pad_x;
            if atlas.has_logos && icon_sz > 0.0 && icon_sz <= h && x + pad_x + icon_sz <= x + w {
                b.dc_quad(
                    [x + pad_x, y + (h - icon_sz) * 0.5, icon_sz, icon_sz],
                    dc_uv::ICON.0,
                    dc_uv::ICON.1,
                    [1.0, 1.0, 1.0, 1.0],
                );
                tx = x + pad_x + icon_sz + (10.0 * unit).min(w * 0.06);
            }
            let avail_w = (x + w - pad_x - tx).max(0.0);
            let pad_y = (9.0 * unit).min(h * 0.12);
            let avail_h = (h - 2.0 * pad_y).max(0.0);
            let n_lines = lines.len().max(1);
            let row_h = (20.0 * unit).min(avail_h / n_lines as f32);
            for (i, line) in lines.iter().enumerate() {
                let ry = y + pad_y + i as f32 * row_h;
                if ry + row_h > y + h + 0.1 {
                    break;
                }
                dc_draw_fitted_line(
                    b,
                    tx,
                    ry,
                    avail_w,
                    row_h,
                    1.25 * unit,
                    line,
                    col_white,
                    DcTextAlign::Left,
                );
            }
        }
    }

    // 8. Debug Data Overlay (`Ctrl+H`, `0x10079634..0x1007bb6a`: exact 16 rows + header, `A5-O5-1`)
    if let Some(dbg) = &dc.debug_data {
        let rows: [(&str, String); 16] = [
            ("Cam X [m]", format!("{:.2}", dbg.cam_pos[0])),
            ("Cam Y [m]", format!("{:.2}", dbg.cam_pos[1])),
            ("Cam Z [m]", format!("{:.2}", dbg.cam_pos[2])),
            ("Cam Near [m]", format!("{:.4}", dbg.cam_near)),
            ("Cam Near Raw [m]", format!("{:.4}", dbg.cam_near_raw)),
            ("Cam Fov [m]", format!("{:.2}", dbg.cam_fov)),
            ("Car Rel. Yaw [deg]", format!("{:.2}", dbg.car_rel_yaw_deg)),
            ("Car Rel. Yaw [deg]", format!("{:.2}", dbg.car_rel_yaw_deg)),
            ("On Screen X [%]", format!("{:.2}", dbg.on_screen_ndc[0])),
            ("On Screen Y [%]", format!("{:.2}", dbg.on_screen_ndc[1])),
            ("Chase Blend [%]", format!("{:.3}", dbg.chase_blend)),
            ("Main Loop ID [%]", format!("{:.0}", dbg.main_loop_id as f32)),
            ("Replay Loop ID [%]", format!("{:.0}", dbg.replay_loop_id as f32)),
            ("Yaw Head", format!("{:.2}", dbg.helmet_yaw_deg)),
            ("Pitch Head", format!("{:.2}", dbg.helmet_pitch_deg)),
            ("Blend Head", format!("{:.2}", dbg.helmet_blend)),
        ];
        // Exact `DirectorsCut.dll!0x1007944d..0x1007969c` (`A5-O4-1`): full-height right panel
        // `left = (W/H)*100 - 29.0`, `w = 27.0% H`, `top = 0.0`, `bottom = 100.0% H`.
        let w = (0.27 * sh).min(sw).max(0.0);
        let h = sh.max(0.0);
        let x = (sw - 0.29 * sh).clamp(0.0, (sw - w).max(0.0));
        let y = 0.0;
        if w > 0.0 && h > 0.0 {
            b.rect(x, y, w, h, panel_bg);
            let pad_x = (10.0 * unit).min(w * 0.08);
            let inner_w = (w - 2.0 * pad_x).max(0.0);
            let top_pad = (6.0 * unit).min(h * 0.04);
            let hdr_h = (22.0 * unit).min((h - top_pad).max(0.0) * 0.14);
            dc_draw_fitted_line(
                b,
                x + pad_x,
                y + top_pad,
                inner_w,
                hdr_h,
                1.15 * unit,
                "Debug Data",
                col_yellow,
                DcTextAlign::Left,
            );
            let rows_y0 = y + top_pad + hdr_h;
            let avail_rows_h = (y + h - rows_y0).max(0.0);
            let row_h = (17.0 * unit).min(avail_rows_h / rows.len() as f32);
            for (i, (lbl, val)) in rows.iter().enumerate() {
                let ry = rows_y0 + i as f32 * row_h;
                if ry + row_h > y + h + 0.1 {
                    break;
                }
                dc_draw_fitted_pair(
                    b,
                    x + pad_x,
                    ry,
                    inner_w,
                    row_h,
                    1.0 * unit,
                    lbl,
                    val,
                    col_lavender,
                    col_white,
                );
            }
        }
    }

    // 9. Help / Shortcuts Panel (`F1` / `F2`, `0x10004140`, `A5-O5-1`)
    if let Some(panel) = &dc.help_or_hotkeys {
        let min_w = (360.0 * unit).min(sw);
        let max_w = (760.0 * unit).min(sw).max(min_w);
        let w = (sw * 0.54).clamp(min_w, max_w).min(sw).max(0.0);
        let max_lines = 26;
        let visible_lines = panel.lines.len().min(max_lines);
        let v_margin = (60.0 * unit).min(sh * 0.15);
        let max_h = (sh - v_margin).max(0.0).min(sh);
        let h = (visible_lines as f32 * 17.0 * unit + 58.0 * unit)
            .min(max_h)
            .max(0.0);
        let r_margin = (24.0 * unit).min((sw - w).max(0.0));
        let x = (sw - w - r_margin).clamp(0.0, (sw - w).max(0.0));
        let y = ((sh - h) * 0.5).clamp(0.0, (sh - h).max(0.0));
        if w > 0.0 && h > 0.0 {
            b.rect(x, y, w, h, dc_rgba(0, 0, 0, dc.menu_background_opacity.max(170)));
            let pad_x = (16.0 * unit).min(w * 0.08);
            let inner_w = (w - 2.0 * pad_x).max(0.0);
            let pad_top = (10.0 * unit).min(h * 0.10);
            let pad_bot = (8.0 * unit).min(h * 0.08);
            let title_h = (28.0 * unit).min((h - pad_top - pad_bot).max(0.0));
            dc_draw_fitted_line(
                b,
                x + pad_x,
                y + pad_top,
                inner_w,
                title_h,
                1.65 * unit,
                &panel.title,
                col_yellow,
                DcTextAlign::Left,
            );
            let mut cy = y + pad_top + title_h + (4.0 * unit).min(h * 0.04);
            let row_h = 17.0 * unit;
            for line in panel.lines.iter().take(max_lines) {
                if cy + row_h > y + h - pad_bot + 0.1 {
                    break;
                }
                dc_draw_fitted_line(
                    b,
                    x + pad_x,
                    cy,
                    inner_w,
                    row_h,
                    1.05 * unit,
                    line,
                    col_white,
                    DcTextAlign::Left,
                );
                cy += row_h;
            }
        }
    }

    // 10. 10-Page Tutorial Overlay (`0x10087960`, `0x1008798c..0x10087ab4`, `0x1008e1f0`,
    //     `A5-O1-1`, `A5-O5-1`):
    // Retail sizes the centered modal as `76% * sh` wide by `68% * sh` tall (`x = 0.5*sw - 0.38*sh`,
    // `y = 0.16*sh`), clearing both the left Example Menu and the right Page 8 Car Compass across
    // all widescreen resolutions (strictly clamped to `[0, sw] x [0, sh]` on narrow/tiny viewports).
    if let Some(tut) = &dc.tutorial {
        let side_margin = 16.0f32.min(sw * 0.10);
        let w = (sh * 0.76).min((sw - side_margin).max(0.0)).max(0.0);
        let h = (sh * 0.68).min(sh).max(0.0);
        let x = ((sw - w) * 0.5).clamp(0.0, (sw - w).max(0.0));
        let y = (sh * 0.16).clamp(0.0, (sh - h).max(0.0));
        if w > 0.0 && h > 0.0 {
            b.rect(x, y, w, h, dc_rgba(0, 0, 0, 210));
            let pad_x = (20.0 * unit).min(w * 0.08);
            let max_text_w = (w - 2.0 * pad_x).max(0.0);
            let pad_y = (14.0 * unit).min(h * 0.06);
            let footer_h = (28.0 * unit).min(h * 0.20);
            let footer_y = (y + h - footer_h).max(y);
            let footer_clearance_y = (footer_y - (8.0 * unit).min(h * 0.04)).max(y);
            let mut cy = y + pad_y;
            if atlas.has_logos && max_text_w > 0.0 {
                let bw = (w - 2.0 * pad_x).min(460.0 * unit).max(0.0);
                let bh = bw * (149.0 / 1024.0);
                if bw > 0.0 && bh > 0.0 && cy + bh <= footer_clearance_y {
                    b.dc_quad(
                        [x + (w - bw) * 0.5, cy, bw, bh],
                        dc_uv::BANNER.0,
                        dc_uv::BANNER.1,
                        [1.0, 1.0, 1.0, 1.0],
                    );
                    cy += bh + (12.0 * unit).min(h * 0.04);
                }
            }
            let header = format!(
                "{}  ({}/{})",
                tut.title,
                tut.page_idx + 1,
                tut.page_count
            );
            let hdr_h = (28.0 * unit).min((footer_clearance_y - cy).max(0.0));
            if hdr_h > 0.0 {
                dc_draw_fitted_line(
                    b,
                    x + pad_x,
                    cy,
                    max_text_w,
                    hdr_h,
                    1.75 * unit,
                    &header,
                    col_yellow,
                    DcTextAlign::Left,
                );
                cy += hdr_h;
            }
            let total_body_h = (footer_clearance_y - cy).max(0.0);
            let illus_dims = if tut.show_pacenote_illustration && atlas.has_logos && total_body_h > 0.0 {
                let mut iw = (w * 0.55).min(380.0 * unit).min(max_text_w);
                let mut ih = iw * (256.0 / 668.0);
                let max_ih = total_body_h * 0.36;
                if ih > max_ih && max_ih > 0.0 {
                    ih = max_ih;
                    iw = (ih * (668.0 / 256.0)).min(max_text_w);
                }
                if iw > 0.0 && ih > 0.0 && ih <= total_body_h {
                    Some((iw, ih))
                } else {
                    None
                }
            } else {
                None
            };
            let illus_reserve = illus_dims.map_or(0.0, |(_, ih)| ih + (10.0 * unit).min(total_body_h * 0.10));
            let text_bottom_limit = (footer_clearance_y - illus_reserve).max(cy);
            let avail_h = (text_bottom_limit - cy).max(0.0);
            if max_text_w > 0.0 && avail_h > 0.0 {
                let mut body_scale = (1.15 * unit).min((avail_h * 0.82) / 12.0);
                let mut wrapped =
                    wrap_dc_lines(&tut.body, max_text_w, |s| b.text_width_unfloored(s, body_scale));
                let mut line_step = 18.5 * unit;
                if !wrapped.is_empty() && (wrapped.len() as f32) * line_step > avail_h {
                    body_scale = (body_scale * 0.85).max(0.15);
                    wrapped = wrap_dc_lines(&tut.body, max_text_w, |s| {
                        b.text_width_unfloored(s, body_scale)
                    });
                    if (wrapped.len() as f32) * (12.0 * unit) > avail_h {
                        body_scale = (body_scale * 0.82).max(0.15);
                        wrapped = wrap_dc_lines(&tut.body, max_text_w, |s| {
                            b.text_width_unfloored(s, body_scale)
                        });
                    }
                    line_step = (avail_h / wrapped.len() as f32).clamp(2.5, 17.0 * unit);
                }
                for line in &wrapped {
                    if cy + line_step > text_bottom_limit + 0.1 {
                        break;
                    }
                    if !line.is_empty() {
                        dc_draw_fitted_line(
                            b,
                            x + pad_x,
                            cy,
                            max_text_w,
                            line_step,
                            body_scale,
                            line,
                            col_white,
                            DcTextAlign::Left,
                        );
                    }
                    cy += line_step;
                }
            }
            if let Some((iw, ih)) = illus_dims
                && cy + ih <= footer_clearance_y + 0.1
            {
                let iy_max = (footer_clearance_y - ih).max(cy);
                let iy = (cy + (6.0 * unit).min((iy_max - cy).max(0.0))).min(iy_max);
                b.dc_quad(
                    [x + (w - iw) * 0.5, iy, iw, ih],
                    dc_uv::PACENOTE_ILLUS.0,
                    dc_uv::PACENOTE_ILLUS.1,
                    [1.0, 1.0, 1.0, 1.0],
                );
            }
            let footer = if tut.page_idx + 1 >= tut.page_count {
                "Press Space to finish"
            } else {
                "Press Space to continue"
            };
            dc_draw_fitted_line(
                b,
                x + pad_x,
                footer_y,
                max_text_w,
                footer_h,
                1.1 * unit,
                footer,
                col_lavender,
                DcTextAlign::Left,
            );
        }
        if let Some(ex_menu) = &tut.example_menu {
            let ex_x = (18.0 * unit).min(sw * 0.25);
            let ex_w = (260.0 * unit).min((sw - ex_x).max(0.0));
            draw_dc_menu_panel(
                b,
                ex_menu,
                atlas,
                ex_x,
                y,
                ex_w,
                sw,
                sh,
                unit,
                panel_bg,
                col_white,
                col_gray,
                col_lavender,
                col_selected,
            );
        }
        if let Some(note) = &tut.example_action_note {
            let nx = (28.0 * unit).min(sw * 0.25);
            let nw = (240.0 * unit).min((sw - nx).max(0.0));
            let nh = (68.0 * unit).min(sh).max(0.0);
            let ny = (y + 230.0 * unit).clamp(0.0, (sh - nh).max(0.0));
            if nw > 0.0 && nh > 0.0 {
                b.rect(nx, ny, nw, nh, dc_rgba(20, 40, 20, 220));
                let pad_x = (10.0 * unit).min(nw * 0.08);
                let pad_y = (8.0 * unit).min(nh * 0.12);
                let lines: Vec<&str> = note.lines().collect();
                let n_lines = lines.len().max(1);
                let row_h = (18.0 * unit).min(((nh - 2.0 * pad_y).max(0.0)) / n_lines as f32);
                for (i, l) in lines.iter().enumerate() {
                    let ry = ny + pad_y + i as f32 * row_h;
                    if ry + row_h > ny + nh + 0.1 {
                        break;
                    }
                    dc_draw_fitted_line(
                        b,
                        nx + pad_x,
                        ry,
                        (nw - 2.0 * pad_x).max(0.0),
                        row_h,
                        1.1 * unit,
                        l,
                        col_green,
                        DcTextAlign::Left,
                    );
                }
            }
        }
        // Page 7 (`0x1008e138`) activates live `dc.fov_near_hud` and Page 8 (`0x1008e187`) activates
        // live `dc.compass` in `build_overlay_snapshot`, drawn in sections 5 & 6 above.
    }
}

#[derive(Clone, Copy)]
enum DcTextAlign {
    Left,
    Center,
}

/// Computes an unfloored SDF scale fitting `text` strictly inside `avail_w x avail_h`
/// (`[-1.5*sc, +10.3*sc]` vertically and `[x - 1.3*sc, x + w1*sc + 1.3*sc]` horizontally),
/// returning `None` when the resulting scale falls below the `0.15` readability cutoff (`A5-O5-1`).
fn dc_fit_scale(
    b: &HudBatch<'_>,
    text: &str,
    desired_scale: f32,
    avail_w: f32,
    avail_h: f32,
) -> Option<f32> {
    if text.is_empty() || avail_w <= 0.0 || avail_h <= 0.0 {
        return None;
    }
    let w1 = b.text_width_unfloored(text, 1.0);
    let max_scale_h = (avail_h * 0.82) / 12.0;
    let max_scale_w = avail_w / (w1 + 2.6).max(1e-3);
    let sc = desired_scale.min(max_scale_h).min(max_scale_w).min(64.0);
    (sc >= 0.15).then_some(sc)
}

#[allow(clippy::too_many_arguments)]
fn dc_draw_fitted_line(
    b: &mut HudBatch<'_>,
    x: f32,
    y: f32,
    avail_w: f32,
    avail_h: f32,
    desired_scale: f32,
    text: &str,
    color: [f32; 4],
    align: DcTextAlign,
) {
    let Some(sc) = dc_fit_scale(b, text, desired_scale, avail_w, avail_h) else {
        return;
    };
    let tw = b.text_width_unfloored(text, sc);
    let tx = match align {
        DcTextAlign::Left => x + 1.3 * sc,
        DcTextAlign::Center => x + ((avail_w - tw) * 0.5).clamp(1.3 * sc, (avail_w - tw - 1.3 * sc).max(1.3 * sc)),
    };
    let ty = y + 0.5 * avail_h - 4.4 * sc;
    b.text_unfloored(tx, ty, text, sc, color);
}

#[allow(clippy::too_many_arguments)]
fn dc_draw_fitted_pair(
    b: &mut HudBatch<'_>,
    x: f32,
    y: f32,
    avail_w: f32,
    avail_h: f32,
    desired_scale: f32,
    lbl: &str,
    val: &str,
    lbl_col: [f32; 4],
    val_col: [f32; 4],
) {
    if avail_w <= 0.0 || avail_h <= 0.0 {
        return;
    }
    if val.is_empty() {
        dc_draw_fitted_line(b, x, y, avail_w, avail_h, desired_scale, lbl, lbl_col, DcTextAlign::Left);
        return;
    }
    let w_lbl = b.text_width_unfloored(lbl, 1.0);
    let w_val = b.text_width_unfloored(val, 1.0);
    // Reserve `2.6*sc` SDF pad per side + `2.0*sc` inter-column gap (`7.2*sc` total) so label
    // and value glyph quads never overlap horizontally even on narrow panels (`A5-O5-1`).
    let max_scale_h = (avail_h * 0.82) / 12.0;
    let max_scale_w = avail_w / (w_lbl + w_val + 7.2).max(1e-3);
    let sc = desired_scale.min(max_scale_h).min(max_scale_w).min(64.0);
    if sc < 0.15 {
        return;
    }
    let ty = y + 0.5 * avail_h - 4.4 * sc;
    if !lbl.is_empty() {
        b.text_unfloored(x + 1.3 * sc, ty, lbl, sc, lbl_col);
    }
    let vw = w_val * sc;
    b.text_unfloored(x + avail_w - vw - 1.3 * sc, ty, val, sc, val_col);
}

#[allow(clippy::too_many_arguments)]
fn draw_dc_menu_panel(
    b: &mut HudBatch<'_>,
    menu: &DcHudMenuPanel,
    atlas: &DirectorsCutHudAtlas,
    x: f32,
    y: f32,
    w: f32,
    sw: f32,
    sh: f32,
    unit: f32,
    panel_bg: [f32; 4],
    col_white: [f32; 4],
    col_gray: [f32; 4],
    col_lavender: [f32; 4],
    col_selected: [f32; 4],
) {
    let x = x.clamp(0.0, sw);
    let y = y.clamp(0.0, sh);
    let w = w.min((sw - x).max(0.0)).max(0.0);
    let max_h = (sh - y).max(0.0);
    if w <= 0.0 || max_h <= 0.0 {
        return;
    }
    let pad_outer = (4.0 * unit).min(w * 0.08);
    let banner_w = (w - 2.0 * pad_outer).max(0.0);
    let banner_h = if atlas.has_logos && banner_w > 0.0 {
        banner_w * (149.0 / 1024.0)
    } else {
        0.0
    };
    let row_h = 22.0 * unit;
    let header_h = banner_h + 30.0 * unit;
    let body_h = menu.rows.len() as f32 * row_h + 12.0 * unit;
    let tip_lines: Vec<&str> = menu.tooltip.lines().take(5).collect();
    let tip_h = if tip_lines.is_empty() {
        0.0
    } else {
        tip_lines.len() as f32 * 16.0 * unit + 18.0 * unit
    };
    let total_h = (header_h + body_h + tip_h).min(max_h);

    b.rect(x, y, w, total_h, panel_bg);
    let pad_x = (12.0 * unit).min(w * 0.08);
    let inner_w = (w - 2.0 * pad_x).max(0.0);
    let mut cy = y + (4.0 * unit).min(total_h * 0.05);
    if atlas.has_logos && banner_w > 0.0 && banner_h > 0.0 && cy + banner_h <= y + total_h {
        b.dc_quad(
            [x + pad_outer, cy, banner_w, banner_h],
            dc_uv::BANNER.0,
            dc_uv::BANNER.1,
            [1.0, 1.0, 1.0, 1.0],
        );
        cy += banner_h + (4.0 * unit).min(total_h * 0.04);
    }
    let title_h = (24.0 * unit).min((y + total_h - cy).max(0.0));
    if title_h > 0.0 {
        dc_draw_fitted_line(
            b,
            x + pad_x,
            cy,
            inner_w,
            title_h,
            1.45 * unit,
            &menu.title,
            col_lavender,
            DcTextAlign::Left,
        );
        cy += title_h;
    }

    for row in &menu.rows {
        if cy + row_h > y + total_h + 0.1 {
            break;
        }
        if row.selected && banner_w > 0.0 {
            let sel_h = (row_h - 2.0 * unit).max(0.0).min(y + total_h - cy);
            if sel_h > 0.0 {
                b.rect(x + pad_outer, cy, banner_w, sel_h, dc_rgba(185, 178, 255, 55));
            }
        }
        let col = if !row.enabled {
            col_gray
        } else if row.selected {
            col_selected
        } else {
            col_white
        };
        dc_draw_fitted_pair(
            b,
            x + pad_x,
            cy,
            inner_w,
            row_h,
            1.2 * unit,
            &row.label,
            &row.value,
            col,
            col,
        );
        cy += row_h;
    }

    if !tip_lines.is_empty() {
        let sep_y = cy + 6.0 * unit;
        if sep_y + 1.0 <= y + total_h && w > 2.0 * pad_outer {
            let sep_pad = (8.0 * unit).min(w * 0.10);
            b.rect(x + sep_pad, sep_y, (w - 2.0 * sep_pad).max(0.0), 1.0, dc_rgba(185, 178, 255, 90));
            cy = sep_y + 6.0 * unit;
            let tip_row_h = 16.0 * unit;
            for line in tip_lines {
                if cy + tip_row_h > y + total_h + 0.1 {
                    break;
                }
                dc_draw_fitted_line(
                    b,
                    x + pad_x,
                    cy,
                    inner_w,
                    tip_row_h,
                    1.0 * unit,
                    line,
                    col_lavender,
                    DcTextAlign::Left,
                );
                cy += tip_row_h;
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_dc_compass(
    b: &mut HudBatch<'_>,
    atlas: &DirectorsCutHudAtlas,
    angle_deg: f32,
    dist_m: f32,
    sw: f32,
    sh: f32,
    unit: f32,
    panel_bg: [f32; 4],
    col_white: [f32; 4],
    col_green: [f32; 4],
) {
    let angle_rad = if angle_deg.is_finite() {
        angle_deg.to_radians()
    } else {
        0.0
    };
    let dist_s = if dist_m.is_finite() { dist_m } else { 0.0 };
    // Bounding half-extent for a rotated square of side `diam`: `0.5 * diam * (|cos| + |sin|) <= 0.5 * SQRT_2 * diam`.
    let rot_factor = if atlas.has_compass {
        angle_rad.cos().abs() + angle_rad.sin().abs()
    } else {
        1.0
    };
    let max_diam = (sw.min(sh) / rot_factor.max(1.0)).max(0.0);
    let diam = (0.18 * sh).min(max_diam).max(0.0);
    if diam <= 0.0 {
        return;
    }
    let half_ext = 0.5 * diam * rot_factor;
    let cx = (sw - 0.26 * sh).clamp(half_ext, (sw - half_ext).max(half_ext));
    let cy = (0.70 * sh).clamp(half_ext, (sh - half_ext).max(half_ext));
    if atlas.has_compass {
        b.dc_rotated_quad(
            [cx, cy],
            diam,
            diam,
            angle_rad,
            dc_uv::COMPASS.0,
            dc_uv::COMPASS.1,
            [1.0, 1.0, 1.0, 1.0],
        );
    } else {
        b.rect(cx - diam * 0.5, cy - diam * 0.5, diam, diam, panel_bg);
    }
    let inner_w = diam * 0.85;
    let half_h = diam * 0.42;
    let dist_txt = format!("{dist_s:.0}");
    dc_draw_fitted_line(
        b,
        cx - inner_w * 0.5,
        cy - half_h,
        inner_w,
        half_h,
        1.4 * unit,
        &dist_txt,
        col_green,
        DcTextAlign::Center,
    );
    // Retail `0x10022847..0x100228d6`: separate `"m"` unit label in `0xdcffffff` below distance integer.
    dc_draw_fitted_line(
        b,
        cx - inner_w * 0.5,
        cy,
        inner_w,
        half_h,
        1.0 * unit,
        "m",
        col_white,
        DcTextAlign::Center,
    );
    let lbl_y = cy + half_ext + (4.0 * unit).min(sh * 0.02);
    let lbl_h = (16.0 * unit).min((sh - lbl_y).max(0.0));
    if lbl_h > 0.0 {
        let lbl_x = (cx - inner_w * 0.5).clamp(0.0, sw);
        let lbl_w = inner_w.min((sw - lbl_x).max(0.0));
        dc_draw_fitted_line(
            b,
            lbl_x,
            lbl_y,
            lbl_w,
            lbl_h,
            1.05 * unit,
            "Car Compass",
            col_white,
            DcTextAlign::Center,
        );
    }
}

/// Word-wraps multi-paragraph text to `max_w` using the caller's font-width metric
/// (matching `ID3DXFont::DrawTextA` `DT_WORDBREAK` at `DirectorsCut.dll!0x1000ee50`).
fn wrap_dc_lines<F>(body: &str, max_w: f32, mut measure: F) -> Vec<String>
where
    F: FnMut(&str) -> f32,
{
    let mut out = Vec::new();
    for para in body.split('\n') {
        let trimmed = para.trim();
        if trimmed.is_empty() {
            out.push(String::new());
            continue;
        }
        let mut cur = String::new();
        for word in trimmed.split_whitespace() {
            if !cur.is_empty() {
                let mut cand = String::with_capacity(cur.len() + 1 + word.len());
                cand.push_str(&cur);
                cand.push(' ');
                cand.push_str(word);
                if measure(&cand) <= max_w {
                    cur = cand;
                    continue;
                }
                out.push(std::mem::take(&mut cur));
            }
            if measure(word) <= max_w {
                cur.push_str(word);
            } else {
                for ch in word.chars() {
                    let mut cand = cur.clone();
                    cand.push(ch);
                    if !cur.is_empty() && measure(&cand) > max_w {
                        out.push(std::mem::take(&mut cur));
                    }
                    cur.push(ch);
                }
            }
        }
        if !cur.is_empty() {
            out.push(cur);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dc_hud_atlas_loads_shipped_dds_textures_and_subrects() {
        let game_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !game_root
            .join("Plugins/DirectorsCut/data/textures/compass512.dds")
            .is_file()
        {
            return;
        }
        let atlas = DirectorsCutHudAtlas::load(Some(&game_root));
        assert!(atlas.available());
        assert!(atlas.has_logos);
        assert!(atlas.has_plugin_menu);
        assert!(atlas.has_compass);
        assert_eq!((atlas.width, atlas.height), (2560, 1024));
        assert_eq!(atlas.rgba.len(), 2560 * 1024 * 4);
    }

    #[test]
    fn reg1_l2_3_tutorial_word_wrap_fits_modal_width_and_height_all_resolutions() {
        let page2 = "No Modifications Allowed\n\
            Direct modification, decompilation, or reverse engineering of the software is strictly prohibited.\n\n\
            RallySimFans plugin compatibility note\n\
            This plugin should only be used with RallySimFans, where its compatibility has been tested and guaranteed.\n\n\
            No Unauthorized Distribution or Commercial Use\n\
            Redistribution, sale, or commercial exploitation of the software without prior written consent is not allowed.\n\n\
            Modding Etiquette\n\
            Do not use graphic mods that alter the original appearance of third-party stages or vehicles if the original creators do not want these modifications.\n\n\
            Proper Attribution\n\
            If your videos could imply that you or someone associated with you created third - party content, it's crucial to clearly attribute the original creators to avoid any confusion regarding authorship.";
        // Exact verbatim shipped `eng.toml:314-322` (`pagePagenotePlugin1..3`) joined with `\n\n`
        // including TOML multiline trailing `\n`s (matching `DcLanguage::parse_toml` + `director_ui.rs`).
        let page3 = "Control your replay with the ever-great Pacenote Plugin by WorkerBee. Try a double click, left or right, to access the plugin's UI. Play / Pause the replay and set your car's position on the stage to move forward or backward, and modify the replay speed for great slow motion captures. For more details, refer to the Pacenote Plugin documentation.\n\n\n\
            An alternative for play/pause functionality is the Freeze Frame feature in the RSF plugin. With Freeze Frame activated in RSF Launcher, the PAUSE hotkey from RBR allows you to stop the replay. For the best experience, it is recommended to use the 'Freeze only' mode.\n\n\n\
            Before you continue, make sure you pause the replay as instructed to complete this tutorial before the replay ends. To disable camera shake, switch to the RBR onboard cameras by pressing the RBR Change Camera hotkey.\n";
        let page10 = "Congratulation! You've made it!\n\n\
            Go ahead and unleash the full potential of this tool to elevate RBR even further.\n\
            Enjoy crafting your cinematic masterpieces!\n\n\
            Made by\nMister Arek\n\n\
            Special Thanks\nmika-n\nWorkerBee\n\n\
            This software uses portions of RBR-PLUGIN-SDK application and other help\nand consultation from mika-n/www.RallySimFans.hu\nCopyright (c) 2024 Mister Arek - RBR Masterclass";
        let long_token = "https://www.rallysimfans.hu/rbr/directorscut/super_long_unbroken_token_without_any_spaces_at_all_1234567890_extended_extra_segment_end";
        let long_header = "Important Notes on using RBR Directors Cut — Extended Long Title Beyond Modal Width";

        let mut atlas_with_logos = DirectorsCutHudAtlas::empty();
        atlas_with_logos.has_logos = true;

        for (sw, sh) in [
            (640.0_f32, 480.0_f32),
            (800.0, 600.0),
            (1024.0, 600.0),
            (1024.0, 768.0),
            (1280.0, 720.0),
            (1920.0, 1080.0),
        ] {
            let unit = (sh / 720.0).max(0.5) * dc_res_scale(sh);
            let w = (sh * 0.76).min((sw - 16.0).max(160.0));
            let h = sh * 0.68;
            let modal_left = (sw - w) * 0.5;
            let modal_right = modal_left + w;
            let modal_top = sh * 0.16;
            let modal_bottom = modal_top + h;
            let footer_y = modal_top + h - 28.0 * unit;

            // Over-long unbroken token must split strictly within max_text_w
            let max_w = (w - 40.0 * unit).max(120.0 * unit);
            let measure = |s: &str| s.chars().count() as f32 * 6.0 * (1.15 * unit);
            let wrapped_tok = wrap_dc_lines(long_token, max_w, measure);
            assert!(wrapped_tok.len() >= 2);
            for ln in &wrapped_tok {
                assert!(measure(ln) <= max_w + 1e-3);
            }

            // End-to-end HudBatch X+Y bounds, header fit, & Page 3 illustration/body/footer separation:
            for (page_idx, title, body, show_illus, atlas) in [
                (
                    1usize,
                    "Important Notes on using RBR Directors Cut",
                    page2,
                    false,
                    &atlas_with_logos,
                ),
                (
                    2usize,
                    "Controlling the Replay (Pacenote Plugin)",
                    page3,
                    true,
                    &atlas_with_logos,
                ),
                (9usize, "Special thanks", page10, false, &atlas_with_logos),
                (0usize, long_header, long_token, false, &atlas_with_logos),
            ] {
                let mut verts = Vec::new();
                let mut inds = Vec::new();
                let mut batch = HudBatch::new_for_test(sw, sh, &mut verts, &mut inds);
                let dc = DirectorsCutOverlay {
                    active: true,
                    tutorial: Some(DcHudTutorialPanel {
                        page_idx,
                        page_count: 10,
                        title: title.to_string(),
                        body: body.to_string(),
                        show_pacenote_illustration: show_illus,
                        show_compass_example: false,
                        show_fov_near_example: false,
                        example_menu: None,
                        example_action_note: None,
                    }),
                    ..Default::default()
                };
                draw_directorscut_overlay(&mut batch, &dc, atlas, sw, sh);
                assert!(!verts.is_empty());
                let mut saw_illus_vert = false;
                let mut body_max_py = f32::NEG_INFINITY;
                let mut illus_min_py = f32::INFINITY;
                for v in &verts {
                    let px = (v.pos[0] + 1.0) * 0.5 * sw;
                    let py = (1.0 - v.pos[1]) * 0.5 * sh;
                    assert!(
                        px >= modal_left - 2.0 && px <= modal_right + 2.0,
                        "Page {} clipped horizontally [{modal_left}, {modal_right}] at {sw}x{sh}: px={px}",
                        page_idx + 1
                    );
                    assert!(
                        py >= modal_top - 2.0 && py <= modal_bottom + 2.0,
                        "Page {} clipped vertically [{modal_top}, {modal_bottom}] at {sw}x{sh}: py={py}",
                        page_idx + 1
                    );
                    // Body text glyphs (`params[0] == 1.0` SDF text in neutral `col_white`,
                    // distinct from yellow header & lavender footer).
                    if (v.params[0] - 1.0).abs() < 0.1 && (v.color[0] - v.color[2]).abs() < 1e-3 {
                        body_max_py = body_max_py.max(py);
                    }
                    // On Page 3, every PACENOTE_ILLUS quad vertex (`params[0] == 7.0` with PACENOTE_ILLUS UV)
                    // must stay strictly below body text and strictly above the footer baseline.
                    if show_illus
                        && (v.params[0] - 7.0).abs() < 0.1
                        && v.uv[0] >= dc_uv::PACENOTE_ILLUS.0[0] - 1e-4
                        && v.uv[1] >= dc_uv::PACENOTE_ILLUS.0[1] - 1e-4
                    {
                        saw_illus_vert = true;
                        illus_min_py = illus_min_py.min(py);
                        assert!(
                            py <= footer_y - 4.0 * unit,
                            "Page 3 PACENOTE_ILLUS overlapped footer at {sw}x{sh}: py={py}, footer_y={footer_y}"
                        );
                    }
                }
                if show_illus {
                    assert!(saw_illus_vert, "expected PACENOTE_ILLUS quad on Page 3 at {sw}x{sh}");
                    assert!(
                        illus_min_py > body_max_py - 1.0,
                        "Page 3 PACENOTE_ILLUS overlapped body text at {sw}x{sh}: illus_min_py={illus_min_py}, body_max_py={body_max_py}"
                    );
                }
            }
        }
    }

    #[test]
    fn full_game_outer_r1_a5_1_and_2_tutorial_retail_clearance_and_rec_badge() {
        // A5-O1-1 + A5-O1-1-R1: Invoke real `draw_directorscut_overlay` on Page 5 (example menu +
        // action note) and Page 8 (Car Compass) across `1280x720`, `1920x1080`, `2560x1440`, and
        // assert emitted pixel quad bounds clear both left `example_menu`/`action_note` AND right compass!
        let mut atlas_full = DirectorsCutHudAtlas::empty();
        atlas_full.has_compass = true;
        let modal_bg_col = dc_rgba(0, 0, 0, 210);
        let ex_menu_bg_col = dc_rgba(0, 0, 0, 160);
        let ex_note_bg_col = dc_rgba(20, 40, 20, 220);
        let color_eq = |a: [f32; 4], b: [f32; 4]| {
            (0..4).all(|i| (a[i] - b[i]).abs() < 1e-3)
        };
        for (sw, sh) in [(1280.0_f32, 720.0_f32), (1920.0, 1080.0), (2560.0, 1440.0)] {
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let mut batch = HudBatch::new_for_test(sw, sh, &mut verts, &mut inds);
            let dc = DirectorsCutOverlay {
                active: true,
                menu_background_opacity: 160,
                compass: Some((0.0, 10.0)),
                tutorial: Some(DcHudTutorialPanel {
                    page_idx: 4,
                    page_count: 10,
                    title: "Example Menu & Compass".to_string(),
                    body: "Tutorial body".to_string(),
                    show_pacenote_illustration: false,
                    show_compass_example: true,
                    show_fov_near_example: false,
                    example_menu: Some(DcHudMenuPanel {
                        title: "Example Menu".to_string(),
                        rows: vec![DcHudMenuRow {
                            label: "Item 1".to_string(),
                            value: "42".to_string(),
                            enabled: true,
                            selected: true,
                        }],
                        tooltip: "Tooltip".to_string(),
                    }),
                    example_action_note: Some("Press Left/Right".to_string()),
                }),
                ..Default::default()
            };
            draw_directorscut_overlay(&mut batch, &dc, &atlas_full, sw, sh);

            let mut modal_left = f32::INFINITY;
            let mut modal_right = f32::NEG_INFINITY;
            let mut ex_right = f32::NEG_INFINITY;
            let mut compass_left = f32::INFINITY;
            for v in &verts {
                let px = (v.pos[0] + 1.0) * 0.5 * sw;
                if v.params[0].abs() < 0.1 {
                    if color_eq(v.color, modal_bg_col) {
                        modal_left = modal_left.min(px);
                        modal_right = modal_right.max(px);
                    } else if color_eq(v.color, ex_menu_bg_col) || color_eq(v.color, ex_note_bg_col)
                    {
                        ex_right = ex_right.max(px);
                    }
                } else if (v.params[0] - 7.0).abs() < 0.1
                    && v.uv[0] >= dc_uv::COMPASS.0[0] - 1e-4
                {
                    compass_left = compass_left.min(px);
                }
            }
            assert!(
                modal_left.is_finite() && ex_right.is_finite() && compass_left.is_finite(),
                "A5-O1-1-R1: expected emitted modal, example_menu, and compass quads at {sw}x{sh}"
            );
            assert!(
                modal_left > ex_right + 16.0,
                "A5-O1-1: emitted Tutorial left {modal_left:.1} must clear example_menu right {ex_right:.1} at {sw}x{sh}"
            );
            assert!(
                modal_right < compass_left - 16.0,
                "A5-O1-1: emitted Tutorial right {modal_right:.1} must clear Page 8 compass left {compass_left:.1} at {sw}x{sh}"
            );
        }

        // A5-O1-2: Recording mode badge renders exact 3-glyph retail `"REC"` (`0x100551f6`), NOT 9-glyph `"RECORDING"`.
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        let mut batch = HudBatch::new_for_test(1280.0, 720.0, &mut verts, &mut inds);
        let atlas = DirectorsCutHudAtlas::empty();
        let dc = DirectorsCutOverlay {
            active: true,
            mode_badge: Some(DcHudModeBadge::Recording),
            ..Default::default()
        };
        draw_directorscut_overlay(&mut batch, &dc, &atlas, 1280.0, 720.0);
        // Each text glyph emits 4 vertices with `params[0] == 1.0`. `"REC"` = 3 glyphs = 12 verts (`"RECORDING"` = 36 verts).
        let text_verts = verts.iter().filter(|v| (v.params[0] - 1.0).abs() < 0.1).count();
        assert_eq!(
            text_verts, 12,
            "A5-O1-2: Recording badge must emit 3-glyph 'REC' (12 verts), got {text_verts}"
        );

        // A5-O4-1 (`DirectorsCut.dll!0x10051350..0x1007be31`): verify `%H` panel geometry at `1920x1080`
        // for `ACTION MODE` (bottom-right `86..93% H`), `REC`, Main Menu (`top=20% H, left=5.5% H, w=46% H`),
        // `FOV/Near` (`18..26.9% H`), and `Debug Data` (`top=0, bottom=100% H, w=27% H`).
        let measure_bg_rect = |dc_ov: &DirectorsCutOverlay| -> (f32, f32, f32, f32) {
            let (sw, sh) = (1920.0_f32, 1080.0_f32);
            let mut vs = Vec::new();
            let mut is = Vec::new();
            let mut bt = HudBatch::new_for_test(sw, sh, &mut vs, &mut is);
            draw_directorscut_overlay(&mut bt, dc_ov, &atlas, sw, sh);
            let (mut x0, mut y0, mut x1, mut y1) =
                (f32::INFINITY, f32::INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY);
            for v in vs.iter().filter(|v| v.params[0].abs() < 0.1).take(4) {
                let px = (v.pos[0] + 1.0) * 0.5 * sw;
                let py = (1.0 - v.pos[1]) * 0.5 * sh;
                x0 = x0.min(px);
                y0 = y0.min(py);
                x1 = x1.max(px);
                y1 = y1.max(py);
            }
            (x0, y0, x1 - x0, y1 - y0)
        };
        let (ax, ay, aw, ah) = measure_bg_rect(&DirectorsCutOverlay {
            active: true,
            mode_badge: Some(DcHudModeBadge::Action),
            ..Default::default()
        });
        assert!(
            (ax - (1920.0 - 0.49 * 1080.0)).abs() < 1.5
                && (ay - 0.86 * 1080.0).abs() < 1.5
                && (aw - 0.35 * 1080.0).abs() < 1.5
                && (ah - 0.07 * 1080.0).abs() < 1.5,
            "A5-O4-1: ACTION MODE rect mismatch ({ax:.1}, {ay:.1}, {aw:.1}, {ah:.1})"
        );
        let (rx, ry, rw, rh) = measure_bg_rect(&DirectorsCutOverlay {
            active: true,
            mode_badge: Some(DcHudModeBadge::Recording),
            ..Default::default()
        });
        assert!(
            (rx - (1920.0 - 0.1425 * 1080.0)).abs() < 1.5
                && (ry - 0.86 * 1080.0).abs() < 1.5
                && (rw - 0.08 * 1080.0).abs() < 1.5
                && (rh - 0.07 * 1080.0).abs() < 1.5,
            "A5-O4-1: REC rect mismatch ({rx:.1}, {ry:.1}, {rw:.1}, {rh:.1})"
        );
        let (fx, fy, fw, fh) = measure_bg_rect(&DirectorsCutOverlay {
            active: true,
            fov_near_hud: Some((60.0, 0.2)),
            ..Default::default()
        });
        assert!(
            (fx - (1920.0 - 0.30 * 1080.0)).abs() < 1.5
                && (fy - 0.18 * 1080.0).abs() < 1.5
                && (fw - 0.30 * 1080.0).abs() < 1.5
                && (fh - 0.089 * 1080.0).abs() < 1.5,
            "A5-O4-1: FOV/Near rect mismatch ({fx:.1}, {fy:.1}, {fw:.1}, {fh:.1})"
        );
        // R1-A5-1 + R2-A5-1 + R3-A5-1..3 (`DirectorsCut.dll!0x1007bf50..0x1007c49b`):
        // (1) Verify `text_width_unfloored` matches `text_unfloored` emitted glyph X-advance across
        // sub-`0.75`, clamped (`0.0`/`-1.0`), and non-finite (`NaN`/`Inf`) scales (`R3-A5-1`).
        for sc in [0.15_f32, 0.30, 0.50, 0.75, 1.0, 0.0, -1.0, f32::NAN, f32::INFINITY] {
            let sample = "FOV: -999.9 deg";
            let sample_with_marker = format!("{sample}|");
            let mut v0 = Vec::new();
            let mut i0 = Vec::new();
            let mut b0 = HudBatch::new_for_test(1000.0, 1000.0, &mut v0, &mut i0);
            let measured = b0.text_width_unfloored(sample, sc);
            b0.text_unfloored(0.0, 0.0, "|", sc, [1.0; 4]);
            let mut v1 = Vec::new();
            let mut i1 = Vec::new();
            let mut b1 = HudBatch::new_for_test(1000.0, 1000.0, &mut v1, &mut i1);
            b1.text_unfloored(0.0, 0.0, &sample_with_marker, sc, [1.0; 4]);
            let x0 = (v0[0].pos[0] + 1.0) * 500.0;
            let x1 = (v1[v1.len() - 4].pos[0] + 1.0) * 500.0;
            let emitted = x1 - x0;
            assert!(
                (measured - emitted).abs() < 1e-2,
                "R3-A5-1: text_width_unfloored({sc:?})={measured:.4} != emitted advance {emitted:.4}"
            );
        }
        // (2) Verify 2 stacked FOV / NEAR rows stay strictly inside `0.30*H x 0.089*H` without
        // row overlap across standard, narrow, short-wide, and sub-320x200 viewports.
        let cases = [
            (640.0_f32, 480.0_f32, (120.0_f32, 10.0_f32)),
            (800.0, 600.0, (120.0, 10.0)),
            (1920.0, 1080.0, (120.0, 10.0)),
            (640.0, 480.0, (f32::MAX, -50.0)),
            (800.0, 600.0, (f32::NAN, f32::INFINITY)),
            (320.0, 200.0, (120.0, 10.0)),
            (240.0, 180.0, (120.0, 10.0)),
            (200.0, 150.0, (120.0, 10.0)),
            (1280.0, 200.0, (120.0, 10.0)),
            (60.0, 480.0, (120.0, 10.0)),
            (60.0, 480.0, (-999.9, -999.9)),
        ];
        for (sw, sh, vals) in cases {
            let mut vs = Vec::new();
            let mut is = Vec::new();
            let mut bt = HudBatch::new_for_test(sw, sh, &mut vs, &mut is);
            draw_directorscut_overlay(
                &mut bt,
                &DirectorsCutOverlay {
                    active: true,
                    fov_near_hud: Some(vals),
                    ..Default::default()
                },
                &atlas,
                sw,
                sh,
            );
            let box_x0 = (sw - 0.30 * sh).max(0.0);
            let box_x1 = box_x0 + (0.30 * sh).min(sw);
            let box_y0 = 0.18 * sh;
            let box_y1 = 0.269 * sh;
            let mid_y = 0.5 * (box_y0 + box_y1);
            let mut row1_max_y = f32::NEG_INFINITY;
            let mut row2_min_y = f32::INFINITY;
            let mut glyph_quads = 0usize;
            for quad in vs.as_chunks::<4>().0 {
                if quad[0].params[0] < 0.5 {
                    continue;
                }
                glyph_quads += 1;
                let mut q_min_y = f32::INFINITY;
                let mut q_max_y = f32::NEG_INFINITY;
                for v in quad {
                    assert!(
                        v.pos[0].is_finite() && v.pos[1].is_finite(),
                        "R3-A5-2: non-finite vertex at {sw}x{sh}"
                    );
                    let px = (v.pos[0] + 1.0) * 0.5 * sw;
                    let py = (1.0 - v.pos[1]) * 0.5 * sh;
                    assert!(
                        px >= box_x0 - 0.1 && px <= box_x1 + 0.1 && py >= box_y0 - 0.1 && py <= box_y1 + 0.1,
                        "R2-A5-1: FOV/Near glyph vertex ({px:.2}, {py:.2}) escaped box [{box_x0:.2}..{box_x1:.2}, {box_y0:.2}..{box_y1:.2}] at {sw}x{sh} vals={vals:?}"
                    );
                    q_min_y = q_min_y.min(py);
                    q_max_y = q_max_y.max(py);
                }
                let q_cy = 0.5 * (q_min_y + q_max_y);
                if q_cy < mid_y {
                    row1_max_y = row1_max_y.max(q_max_y);
                } else {
                    row2_min_y = row2_min_y.min(q_min_y);
                }
            }
            assert!(glyph_quads >= 10, "R2-A5-1: expected stacked FOV & NEAR glyphs at {sw}x{sh}");
            assert!(
                row1_max_y.is_finite() && row2_min_y.is_finite() && row1_max_y < row2_min_y,
                "R2-A5-1/R3-A5-3: Row 1 (max_y={row1_max_y:.2}) overlapped or missed Row 2 (min_y={row2_min_y:.2}) at {sw}x{sh} vals={vals:?}"
            );
        }
        // (3) Verify degenerate `<= 0` / non-finite viewports emit zero vertices and tiny positive
        // boxes emit finite panel quads without overflowing/overlapping sub-`0.15` text (`R3-A5-2`).
        for (sw, sh) in [
            (0.0_f32, 0.0_f32),
            (-10.0, 480.0),
            (640.0, 0.0),
            (f32::NAN, 600.0),
            (f32::INFINITY, 600.0),
        ] {
            let mut vs = Vec::new();
            let mut is = Vec::new();
            let mut bt = HudBatch::new_for_test(sw, sh, &mut vs, &mut is);
            draw_directorscut_overlay(
                &mut bt,
                &DirectorsCutOverlay {
                    active: true,
                    fov_near_hud: Some((120.0, 10.0)),
                    ..Default::default()
                },
                &atlas,
                sw,
                sh,
            );
            assert!(
                vs.is_empty(),
                "R3-A5-2: degenerate viewport ({sw:?}x{sh:?}) must emit 0 vertices, got {}",
                vs.len()
            );
        }
        for (sw, sh) in [(20.0_f32, 20.0_f32), (10.0, 480.0), (640.0, 20.0)] {
            let mut vs = Vec::new();
            let mut is = Vec::new();
            let mut bt = HudBatch::new_for_test(sw, sh, &mut vs, &mut is);
            draw_directorscut_overlay(
                &mut bt,
                &DirectorsCutOverlay {
                    active: true,
                    fov_near_hud: Some((-999.9, -999.9)),
                    ..Default::default()
                },
                &atlas,
                sw,
                sh,
            );
            assert_eq!(
                vs.len(),
                4,
                "R3-A5-2: tiny viewport {sw}x{sh} must emit panel rect only without overflowing text"
            );
            for v in &vs {
                assert!(v.pos[0].is_finite() && v.pos[1].is_finite());
            }
        }
        // (4) Discriminate `NaN`/`Inf` -> `0.0` and out-of-range `[-999.9, 999.9]` clamping (`R3-A5-3`).
        let render_positions = |vals: (f32, f32)| -> Vec<[u32; 2]> {
            let mut vs = Vec::new();
            let mut is = Vec::new();
            let mut bt = HudBatch::new_for_test(800.0, 600.0, &mut vs, &mut is);
            draw_directorscut_overlay(
                &mut bt,
                &DirectorsCutOverlay {
                    active: true,
                    fov_near_hud: Some(vals),
                    ..Default::default()
                },
                &atlas,
                800.0,
                600.0,
            );
            vs.iter().map(|v| [v.pos[0].to_bits(), v.pos[1].to_bits()]).collect()
        };
        let pos_zero = render_positions((0.0, 0.0));
        let pos_nan_inf = render_positions((f32::NAN, f32::INFINITY));
        let pos_clamp = render_positions((999.9, -999.9));
        let pos_huge = render_positions((1500.0, -1500.0));
        assert_eq!(pos_nan_inf, pos_zero, "R3-A5-3: (NaN, Inf) must sanitize identically to (0.0, 0.0)");
        assert_eq!(pos_huge, pos_clamp, "R3-A5-3: (1500, -1500) must clamp identically to (999.9, -999.9)");
        assert_ne!(pos_huge, pos_zero, "R3-A5-3: clamped vs zero vertex streams must differ");
        let (dx, dy, dw, dh) = measure_bg_rect(&DirectorsCutOverlay {
            active: true,
            debug_data: Some(DcHudDebugData::default()),
            ..Default::default()
        });
        assert!(
            (dx - (1920.0 - 0.29 * 1080.0)).abs() < 1.5
                && dy.abs() < 1.5
                && (dw - 0.27 * 1080.0).abs() < 1.5
                && (dh - 1080.0).abs() < 1.5,
            "A5-O4-1: Debug Data rect mismatch ({dx:.1}, {dy:.1}, {dw:.1}, {dh:.1})"
        );
        let (mx, my, mw, _) = measure_bg_rect(&DirectorsCutOverlay {
            active: true,
            main_menu: Some(DcHudMenuPanel {
                title: "DC".into(),
                rows: vec![DcHudMenuRow {
                    label: "R".into(),
                    value: "V".into(),
                    enabled: true,
                    selected: true,
                }],
                tooltip: String::new(),
            }),
            ..Default::default()
        });
        assert!(
            (mx - 0.055 * 1080.0).abs() < 1.5
                && (my - 0.20 * 1080.0).abs() < 1.5
                && (mw - 0.46 * 1080.0).abs() < 1.5,
            "A5-O4-1: Main Left Menu rect mismatch ({mx:.1}, {my:.1}, {mw:.1})"
        );

        // `A5-O5-1`: All 7 non-FOV/Near DirectorsCut panels must keep every emitted vertex strictly
        // inside `[0, sw] x [0, sh]` (and panel text inside its panel box) across narrow, portrait,
        // short-wide, and tiny viewports (`20x20`, `10x480`, `120x480`, `320x200`, `640x480`).
        let full_dc = DirectorsCutOverlay {
            active: true,
            memorial_scene_zero_overlay: true,
            mode_badge: Some(DcHudModeBadge::Action),
            main_menu: Some(DcHudMenuPanel {
                title: "DIRECTORS CUT MAIN MENU".into(),
                rows: vec![
                    DcHudMenuRow {
                        label: "Free Camera Mode".into(),
                        value: "ENABLED".into(),
                        enabled: true,
                        selected: true,
                    },
                    DcHudMenuRow {
                        label: "Follow Distance".into(),
                        value: "12.5 m".into(),
                        enabled: true,
                        selected: false,
                    },
                ],
                tooltip: "Tooltip line 1\nTooltip line 2".into(),
            }),
            shortcuts_footer: vec![
                ("F1".into(), "Help".into()),
                ("F2".into(), "Hotkeys".into()),
                ("Tab".into(), "Switch Camera".into()),
            ],
            compass: Some((45.0, 123.0)),
            toast: Some("Saved camera preset to slot 1\nSecond line of notification".into()),
            debug_data: Some(DcHudDebugData::default()),
            help_or_hotkeys: Some(DcHudHelpPanel {
                title: "DIRECTORS CUT HELP & SHORTCUTS".into(),
                lines: vec![
                    "Use WASD to move the camera around the stage freely".into(),
                    "Press F1 to toggle this help panel at any time".into(),
                ],
            }),
            tutorial: Some(DcHudTutorialPanel {
                title: "Welcome to Directors Cut Tutorial".into(),
                body: "Long tutorial paragraph explaining camera controls and replay editing.".into(),
                page_idx: 0,
                page_count: 10,
                show_pacenote_illustration: true,
                show_fov_near_example: false,
                show_compass_example: false,
                example_menu: Some(DcHudMenuPanel {
                    title: "EXAMPLE MENU".into(),
                    rows: vec![DcHudMenuRow {
                        label: "Camera Speed".into(),
                        value: "100%".into(),
                        enabled: true,
                        selected: true,
                    }],
                    tooltip: "Example tip".into(),
                }),
                example_action_note: Some("Action note line 1\nAction note line 2".into()),
            }),
            ..Default::default()
        };
        let atlas_with_logos = DirectorsCutHudAtlas {
            has_logos: true,
            has_compass: true,
            has_plugin_menu: false,
            rgba: vec![0u8; 4],
            width: 1,
            height: 1,
        };
        for (sw, sh) in [
            (20.0_f32, 20.0_f32),
            (10.0, 480.0),
            (120.0, 480.0),
            (320.0, 200.0),
            (640.0, 480.0),
        ] {
            let mut vs = Vec::new();
            let mut is = Vec::new();
            let mut bt = HudBatch::new_for_test(sw, sh, &mut vs, &mut is);
            draw_directorscut_overlay(&mut bt, &full_dc, &atlas_with_logos, sw, sh);
            assert!(!vs.is_empty(), "A5-O5-1: expected clamped panel geometry at {sw}x{sh}");
            for v in &vs {
                assert!(
                    v.pos[0].is_finite() && v.pos[1].is_finite(),
                    "A5-O5-1: non-finite vertex at {sw}x{sh}"
                );
                let px = (v.pos[0] + 1.0) * 0.5 * sw;
                let py = (1.0 - v.pos[1]) * 0.5 * sh;
                assert!(
                    px >= -0.25 && px <= sw + 0.25 && py >= -0.25 && py <= sh + 0.25,
                    "A5-O5-1: vertex ({px:.2}, {py:.2}) escaped viewport {sw}x{sh}"
                );
            }
            // Specifically verify Debug Data text at `320x200` stays inside its `w = 54.0` right panel!
            if (sw - 320.0).abs() < 1.0 && (sh - 200.0).abs() < 1.0 {
                let mut vs_d = Vec::new();
                let mut is_d = Vec::new();
                let mut bd = HudBatch::new_for_test(sw, sh, &mut vs_d, &mut is_d);
                draw_directorscut_overlay(
                    &mut bd,
                    &DirectorsCutOverlay {
                        active: true,
                        debug_data: Some(DcHudDebugData::default()),
                        ..Default::default()
                    },
                    &atlas,
                    sw,
                    sh,
                );
                let dx0 = (sw - 0.29 * sh).clamp(0.0, sw - (0.27 * sh).min(sw));
                let dx1 = dx0 + (0.27 * sh).min(sw);
                for v in &vs_d {
                    let px = (v.pos[0] + 1.0) * 0.5 * sw;
                    let py = (1.0 - v.pos[1]) * 0.5 * sh;
                    assert!(
                        px >= dx0 - 0.25 && px <= dx1 + 0.25 && py >= -0.25 && py <= sh + 0.25,
                        "A5-O5-1: Debug Data vertex ({px:.2}, {py:.2}) escaped panel [{dx0:.2}..{dx1:.2}] at 320x200"
                    );
                }
            }
        }
    }
}
