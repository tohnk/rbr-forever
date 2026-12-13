//! Phase 6 Track 1 Launcher 2D Stage Minimap & Elevation Profile GPU visual regression tests.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use rbr_formats::btb::{is_btb_stage_dir, load_btb_driveline_and_markers};
use rbr_formats::dls::DlsFile;
use rbr_formats::lbs::{LbsDrivelinePoint, LbsFile};
use rbr_render::{
    Camera, MenuCarItem, MenuDetailLine, MenuFocusPane, MenuOverlayState, MenuPanelRow,
    MenuPanelView, MenuStageItem, MenuTab, MenuTone, Renderer, SceneData, StageMinimapPreview,
    save_png, stage_minimap_rect,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn build_preview_from_shipped(
    stage_base: &Path,
    title: &str,
    surface: &str,
) -> Option<StageMinimapPreview> {
    let (pts, markers): (Vec<LbsDrivelinePoint>, _) = if is_btb_stage_dir(stage_base) {
        load_btb_driveline_and_markers(stage_base)
    } else {
        let lbs = LbsFile::read_driveline_from_file(&stage_base.with_extension("lbs")).ok()?;
        let markers = fs::read(stage_base.with_extension("dls"))
            .ok()
            .and_then(|b| DlsFile::parse(&b).ok())
            .and_then(|d| d.stage_markers());
        (lbs, markers)
    };
    if pts.len() < 2 {
        return None;
    }
    let first_d = pts[0].distance;
    let last_d = pts.last()?.distance;
    let (eff_start, eff_finish) = match markers {
        Some(m) if m.finish_m > m.start_m + 1.0 => (
            m.start_m.clamp(first_d, last_d),
            m.finish_m.clamp(first_d, last_d),
        ),
        _ => (first_d, last_d),
    };
    let slice: Vec<&LbsDrivelinePoint> = pts
        .iter()
        .filter(|p| p.distance >= eff_start && p.distance <= eff_finish)
        .collect();
    if slice.len() < 2 {
        return None;
    }

    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    let mut min_e = f32::INFINITY;
    let mut max_e = f32::NEG_INFINITY;
    let mut climb = 0.0f32;
    let mut desc = 0.0f32;
    for (i, p) in slice.iter().enumerate() {
        let u = p.position[0];
        let v = -p.position[1];
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
        min_e = min_e.min(p.position[2]);
        max_e = max_e.max(p.position[2]);
        if i > 0 {
            let dz = p.position[2] - slice[i - 1].position[2];
            if dz > 0.0 {
                climb += dz;
            } else {
                desc += -dz;
            }
        }
    }
    let dx = max_u - min_u;
    let dy = max_v - min_v;
    let span = dx.max(dy).max(1e-3);
    let cu = 0.5 * (min_u + max_u);
    let cv = 0.5 * (min_v + max_v);

    let step = (slice.len() / 120).max(1);
    let mut sampled: Vec<&LbsDrivelinePoint> = slice.iter().step_by(step).copied().collect();
    if sampled.last().map(|p| p.distance) != slice.last().map(|p| p.distance) {
        sampled.push(slice[slice.len() - 1]);
    }
    sampled.truncate(144);
    let points_2d: Vec<[f32; 2]> = sampled
        .iter()
        .map(|p| [(p.position[0] - cu) / span, (-p.position[1] - cv) / span])
        .collect();
    let mut segment_severity = Vec::with_capacity(points_2d.len().saturating_sub(1));
    for i in 0..points_2d.len().saturating_sub(1) {
        let sev = if i > 0 && i + 1 < sampled.len() {
            let a = sampled[i - 1].position;
            let b = sampled[i].position;
            let c = sampled[i + 1].position;
            let ux = b[0] - a[0];
            let uy = b[1] - a[1];
            let vx = c[0] - b[0];
            let vy = c[1] - b[1];
            let wx = c[0] - a[0];
            let wy = c[1] - a[1];
            let lu = (ux * ux + uy * uy).sqrt();
            let lv = (vx * vx + vy * vy).sqrt();
            let lw = (wx * wx + wy * wy).sqrt();
            let area2 = (ux * vy - uy * vx).abs();
            let r = if area2 > 1e-4 && lu > 1.0 && lv > 1.0 {
                (lu * lv * lw) / (2.0 * area2)
            } else {
                f32::INFINITY
            };
            if r < 35.0 {
                2
            } else if r <= 95.0 {
                1
            } else {
                0
            }
        } else {
            0
        };
        segment_severity.push(sev);
    }

    let elevation_m: Vec<f32> = (0..64)
        .map(|i| {
            let idx = (i * (slice.len() - 1)) / 63;
            slice[idx].position[2]
        })
        .collect();
    let stage_len = (eff_finish - eff_start).max(1.0);
    let s1_frac = markers
        .and_then(|m| m.split1_m)
        .filter(|&d| d > eff_start + 1.0 && d < eff_finish - 1.0)
        .map(|d| (d - eff_start) / stage_len);
    let s2_frac = markers
        .and_then(|m| m.split2_m)
        .filter(|&d| d > eff_start + 1.0 && d < eff_finish - 1.0)
        .map(|d| (d - eff_start) / stage_len);

    Some(StageMinimapPreview {
        title: title.to_string(),
        surface: surface.to_string(),
        split1_vertex: s1_frac.map(|f| ((f * (points_2d.len() - 1) as f32).round() as usize).min(points_2d.len() - 1)),
        split2_vertex: s2_frac.map(|f| ((f * (points_2d.len() - 1) as f32).round() as usize).min(points_2d.len() - 1)),
        points_2d,
        extent_norm: [(dx / span).clamp(0.02, 1.0), (dy / span).clamp(0.02, 1.0)],
        segment_severity,
        split1_frac: s1_frac,
        split2_frac: s2_frac,
        elevation_m,
        length_km: stage_len / 1000.0,
        min_elev_m: min_e,
        max_elev_m: max_e,
        total_climb_m: climb,
        total_descent_m: desc,
        map_3d: None,
    })
}

#[test]
fn p6_stage_minimap_single_stage_and_panel_gpu_render_png() {
    let root = game_root_dir();
    if !root.join("Maps/track-61_O.lbs").is_file() {
        return;
    }

    let bareyo = build_preview_from_shipped(
        &root.join("RX_CONTENT/Tracks/Bareyo"),
        "BAREYO [BTB]",
        "TARMAC",
    )
    .expect("Bareyo BTB preview");
    let bergheim = build_preview_from_shipped(
        &root.join("Maps/151-Bergheim/track-151_O"),
        "SS1 BERGHEIM",
        "TARMAC",
    )
    .expect("151-Bergheim preview");
    let climb_stage = build_preview_from_shipped(
        &root.join("Maps/track-61_O"),
        "COTE D'ARBROZ",
        "TARMAC",
    )
    .expect("track-61_O climb preview");
    let flat_stage = build_preview_from_shipped(
        &root.join("Maps/track-69_O"),
        "RALLY SCHOOL SKIDPAD",
        "GRAVEL",
    )
    .expect("track-69_O flat preview");

    let mut renderer = Renderer::new_headless(&SceneData::new())
        .expect("create headless GPU renderer");
    let cam = Camera::look_at(glam::Vec3::new(0.0, 2.0, -5.0), glam::Vec3::ZERO, 60.0);
    let (w, h) = (1280u32, 720u32);

    // 1. SingleStage with Bareyo BTB minimap docked bottom-left
    let ss_menu = MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: vec![
            MenuStageItem {
                name: "BAREYO".to_string(),
                surface: "TARMAC".to_string(),
                length_text: "7.7 KM".to_string(),
                is_btb: true,
                pb_text: Some("PB 04:28.14".to_string()),
            },
            MenuStageItem {
                name: "BERGHEIM".to_string(),
                surface: "TARMAC".to_string(),
                length_text: "6.4 KM".to_string(),
                is_btb: false,
                pb_text: None,
            },
            MenuStageItem {
                name: "HARWOOD FOREST".to_string(),
                surface: "GRAVEL".to_string(),
                length_text: "6.0 KM".to_string(),
                is_btb: false,
                pb_text: None,
            },
        ],
        cars: vec![
            MenuCarItem {
                name: "CITROEN XSARA WRC".to_string(),
                tag: "NGP7".to_string(),
            },
            MenuCarItem {
                name: "124 ABARTH RGT".to_string(),
                tag: "NGP7".to_string(),
            },
        ],
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Stages,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: true,
        has_pb_replay: true,
        status_message: None,
        hovered_tab: None,
        hovered_row: Some((MenuFocusPane::Stages, 1)),
        panel: None,
        stage_minimap: Some(Arc::new(bareyo)),
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };
    let ss_rect = stage_minimap_rect((w, h), &ss_menu).expect("SingleStage minimap rect");
    renderer.set_menu(Some(ss_menu));
    let ss_rgba = renderer.render_to_rgba8(w, h, &cam).expect("render SingleStage minimap");
    save_png(
        renders_dir().join("p6_minimap_single_stage_1280.png"),
        w,
        h,
        &ss_rgba,
    )
    .expect("save SingleStage PNG");

    // Verify colored severity road pixels inside left 47% map well & cyan elevation pixels on right 53%
    let map_x0 = (ss_rect[0] + 10.0) as u32;
    let map_x1 = (ss_rect[0] + ss_rect[2] * 0.46) as u32;
    let elev_x0 = (ss_rect[0] + ss_rect[2] * 0.50) as u32;
    let elev_x1 = (ss_rect[0] + ss_rect[2] - 10.0) as u32;
    let body_y0 = (ss_rect[1] + 34.0) as u32;
    let body_y1 = (ss_rect[1] + ss_rect[3] - 16.0) as u32;

    let mut road_colored_px = 0usize;
    for y in body_y0..body_y1 {
        for x in map_x0..map_x1 {
            let o = ((y * w + x) * 4) as usize;
            let [r, g, b] = [ss_rgba[o], ss_rgba[o + 1], ss_rgba[o + 2]];
            if (g > 150 && g > r + 40) || (r > 180 && b < 80) {
                road_colored_px += 1;
            }
        }
    }
    let mut elev_cyan_px = 0usize;
    for y in body_y0..body_y1 {
        for x in elev_x0..elev_x1 {
            let o = ((y * w + x) * 4) as usize;
            let [r, g, b] = [ss_rgba[o], ss_rgba[o + 1], ss_rgba[o + 2]];
            if b > 90 && g > 60 && b > r + 25 {
                elev_cyan_px += 1;
            }
        }
    }
    assert!(
        road_colored_px > 200,
        "expected crisp AA severity-colored road pixels in left map well (got {road_colored_px})"
    );
    assert!(
        elev_cyan_px > 400,
        "expected filled cyan elevation area & AA ridge pixels in right well (got {elev_cyan_px})"
    );

    // 2. Rally right-pane panel with 151-Bergheim loop stage + zero leakage outside card rect!
    let base_rally = MenuOverlayState {
        active_tab: MenuTab::Rally,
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
            header_right: "6 RALLIES IN SEASON.DAT".to_string(),
            left_title: "CHAMPIONSHIP RALLIES (SEASON.DAT)".to_string(),
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            left_rows: vec![
                MenuPanelRow {
                    label: "RALLYE DE FRANCE".to_string(),
                    value_text: "6 STG | 18C".to_string(),
                    badge: Some("RAIN 25%".to_string()),
                    badge_tone: MenuTone::Good,
                    bar_01: None,
                    checked: None,
                },
                MenuPanelRow {
                    label: "RALLY GREAT BRITAIN".to_string(),
                    value_text: "6 STG | 11C".to_string(),
                    badge: Some("RAIN 65%".to_string()),
                    badge_tone: MenuTone::Accent,
                    bar_01: None,
                    checked: None,
                },
            ],
            selected_row: 0,
            right_title: "RALLY SCHEDULE & WEATHER".to_string(),
            right_lines: vec![
                MenuDetailLine {
                    left: "SEASON TIER 1 SCHEDULE".to_string(),
                    right: "8 AI RIVALS".to_string(),
                    tone: MenuTone::Heading,
                },
                MenuDetailLine {
                    left: "RALLY: RALLYE DE FRANCE".to_string(),
                    right: "TEMP 18C / FOG 10%".to_string(),
                    tone: MenuTone::Accent,
                },
                MenuDetailLine {
                    left: "SS1  BERGHEIM (09:00)".to_string(),
                    right: "PAR 03:42.50".to_string(),
                    tone: MenuTone::Normal,
                },
                MenuDetailLine {
                    left: "SS2  COTE D'ARBROZ (10:15)".to_string(),
                    right: "PAR 04:18.20".to_string(),
                    tone: MenuTone::Normal,
                },
            ],
            right_gauge: None,
            footer_summary: "CHAMPIONSHIP SEASON TIER 1  |  TIMED SERVICE PARK EVERY 2 STAGES".to_string(),
            footer_actions: "[ENTER] START RALLY   [LEFT/RIGHT] TIER (1-3)   [H] 2P HOTSEAT".to_string(),
        }),
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };
    renderer.set_menu(Some(base_rally.clone()));
    let rally_without = renderer.render_to_rgba8(w, h, &cam).expect("render Rally without minimap");

    let mut rally_with_menu = base_rally.clone();
    rally_with_menu.stage_minimap = Some(Arc::new(bergheim));
    let rally_rect = stage_minimap_rect((w, h), &rally_with_menu).expect("Rally minimap rect");
    renderer.set_menu(Some(rally_with_menu));
    let rally_with = renderer.render_to_rgba8(w, h, &cam).expect("render Rally with minimap");
    save_png(
        renders_dir().join("p6_minimap_rally_1280.png"),
        w,
        h,
        &rally_with,
    )
    .expect("save Rally PNG");

    // Verify 0 pixel leakage outside `rally_rect` (1px AA border slack)
    let rx0 = (rally_rect[0].floor() as i32 - 1).max(0) as u32;
    let ry0 = (rally_rect[1].floor() as i32 - 1).max(0) as u32;
    let rx1 = (rally_rect[0] + rally_rect[2]).ceil() as u32 + 1;
    let ry1 = (rally_rect[1] + rally_rect[3]).ceil() as u32 + 1;
    let mut leaked_px = 0usize;
    for y in 0..h {
        for x in 0..w {
            if x >= rx0 && x <= rx1 && y >= ry0 && y <= ry1 {
                continue;
            }
            let o = ((y * w + x) * 4) as usize;
            if rally_without[o..o + 3] != rally_with[o..o + 3] {
                leaked_px += 1;
            }
        }
    }
    assert_eq!(
        leaked_px, 0,
        "Rally minimap must have 0 pixel leakage outside stage_minimap_rect"
    );

    // 3. Mountain climb (track-61_O) vs flat skidpad (track-69_O) produce distinct elevation charts
    let mut climb_menu = base_rally.clone();
    climb_menu.stage_minimap = Some(Arc::new(climb_stage));
    renderer.set_menu(Some(climb_menu));
    let climb_rgba = renderer.render_to_rgba8(w, h, &cam).expect("render climb stage");

    let mut flat_menu = base_rally;
    flat_menu.stage_minimap = Some(Arc::new(flat_stage));
    renderer.set_menu(Some(flat_menu));
    let flat_rgba = renderer.render_to_rgba8(w, h, &cam).expect("render flat stage");

    let e_x0 = (rally_rect[0] + rally_rect[2] * 0.50) as u32;
    let e_x1 = (rally_rect[0] + rally_rect[2] - 8.0) as u32;
    let e_y0 = (rally_rect[1] + 50.0) as u32;
    let e_y1 = (rally_rect[1] + rally_rect[3] - 18.0) as u32;
    let mut elev_diff_px = 0usize;
    for y in e_y0..e_y1 {
        for x in e_x0..e_x1 {
            let o = ((y * w + x) * 4) as usize;
            let dr = climb_rgba[o].abs_diff(flat_rgba[o]);
            let dg = climb_rgba[o + 1].abs_diff(flat_rgba[o + 1]);
            let db = climb_rgba[o + 2].abs_diff(flat_rgba[o + 2]);
            if dr > 12 || dg > 12 || db > 12 {
                elev_diff_px += 1;
            }
        }
    }
    assert!(
        elev_diff_px > 500,
        "mountain climb (track-61_O) and flat stage (track-69_O) must render visibly distinct elevation profiles (diff={elev_diff_px})"
    );
}

#[test]
fn tier2a_menumap3d_rotating_ribbon_renders_distinct_angles_with_zero_leakage() {
    let root = game_root_dir();
    if !root.join("misc.rbz").is_file() {
        return;
    }
    let bank = rbr_formats::menumap::MenuMapBank::load_from_game_root(&root)
        .expect("load Misc/maps.rmb");
    let (entry, is_rev) = bank.lookup_stage(41).expect("track 41 in maps.rmb");
    assert!(!is_rev);
    let swap_yz = |p: [f32; 3]| [p[0], p[2], p[1]];
    let m3d = rbr_render::MenuMap3DPreview {
        ribbon_verts: entry.vertices.iter().map(|v| swap_yz(v.pos)).collect(),
        ribbon_v: entry.vertices.iter().map(|v| v.uv[1]).collect(),
        start_pos: entry
            .markers
            .iter()
            .find(|m| m.marker_type == rbr_formats::menumap::MENUMAP_MARKER_START)
            .map(|m| swap_yz(m.pos)),
        finish_pos: entry
            .markers
            .iter()
            .find(|m| m.marker_type == rbr_formats::menumap::MENUMAP_MARKER_FINISH)
            .map(|m| swap_yz(m.pos)),
        split_positions: entry
            .markers
            .iter()
            .filter(|m| m.marker_type == rbr_formats::menumap::MENUMAP_MARKER_SPLIT)
            .map(|m| swap_yz(m.pos))
            .collect(),
        is_reversed: false,
    };

    let (w, h) = (1280u32, 720u32);
    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::from_preset(rbr_render::CameraPreset::Chase, scene.start_pose);

    let base_menu = MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: vec![MenuStageItem {
            name: "HARWOOD FOREST".to_string(),
            surface: "GRAVEL".to_string(),
            length_text: "6.0 KM".to_string(),
            is_btb: false,
            pb_text: None,
        }],
        cars: vec![MenuCarItem {
            name: "SUBARU IMPREZA 03".to_string(),
            tag: "NGP7".to_string(),
        }],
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
        panel: None,
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };

    let mut preview = StageMinimapPreview {
        title: "HARWOOD FOREST".to_string(),
        surface: "GRAVEL".to_string(),
        points_2d: vec![[-0.4, 0.2], [0.4, -0.2]],
        extent_norm: [1.0, 0.5],
        segment_severity: vec![1],
        split1_vertex: None,
        split2_vertex: None,
        split1_frac: Some(0.35),
        split2_frac: Some(0.70),
        elevation_m: vec![100.0; 64],
        length_km: 6.0,
        min_elev_m: 100.0,
        max_elev_m: 140.0,
        total_climb_m: 40.0,
        total_descent_m: 25.0,
        map_3d: Some(m3d),
    };
    let mut menu_3d = base_menu.clone();
    menu_3d.stage_minimap = Some(Arc::new(preview.clone()));

    let rect = stage_minimap_rect((w, h), &menu_3d).expect("minimap rect");

    renderer.set_menu_map3d_yaw(0.2);
    renderer.set_menu(Some(menu_3d.clone()));
    let yaw_a = renderer.render_to_rgba8(w, h, &cam).expect("render yaw A");

    renderer.set_menu_map3d_yaw(1.45);
    let yaw_b = renderer.render_to_rgba8(w, h, &cam).expect("render yaw B");

    // 3D ribbon vs 2D fallback must be visually distinct inside the left map well AND have
    // 0 pixel leakage outside `stage_minimap_rect` across both rotations and 3D-vs-2D modes.
    preview.map_3d = None;
    let mut menu_2d = menu_3d;
    menu_2d.stage_minimap = Some(Arc::new(preview));
    renderer.set_menu(Some(menu_2d));
    let map_2d = renderer.render_to_rgba8(w, h, &cam).expect("render 2d fallback");

    let rx0 = rect[0].floor().max(0.0) as u32;
    let ry0 = rect[1].floor().max(0.0) as u32;
    let rx1 = (rect[0] + rect[2]).ceil().min(w as f32) as u32;
    let ry1 = (rect[1] + rect[3]).ceil().min(h as f32) as u32;
    let mut leaked = 0usize;
    let mut rotated_diff = 0usize;
    for y in 0..h {
        for x in 0..w {
            let o = ((y * w + x) * 4) as usize;
            let inside = x >= rx0 && x < rx1 && y >= ry0 && y < ry1;
            if !inside {
                if yaw_a[o..o + 3] != yaw_b[o..o + 3] || yaw_a[o..o + 3] != map_2d[o..o + 3] {
                    leaked += 1;
                }
            } else if yaw_a[o].abs_diff(yaw_b[o]) > 14
                || yaw_a[o + 1].abs_diff(yaw_b[o + 1]) > 14
                || yaw_a[o + 2].abs_diff(yaw_b[o + 2]) > 14
            {
                rotated_diff += 1;
            }
        }
    }
    assert_eq!(leaked, 0, "3D MenuMap must have 0 pixel leakage outside stage_minimap_rect");
    assert!(
        rotated_diff > 150,
        "rotating CPC_MenuMap3D yaw must visibly rotate the 3D road ribbon (diff={rotated_diff})"
    );
    let mut diff_3d_vs_2d = 0usize;
    for y in ry0..ry1 {
        for x in rx0..(rx0 + (rx1 - rx0) / 2) {
            let o = ((y * w + x) * 4) as usize;
            if yaw_a[o].abs_diff(map_2d[o]) > 14
                || yaw_a[o + 1].abs_diff(map_2d[o + 1]) > 14
                || yaw_a[o + 2].abs_diff(map_2d[o + 2]) > 14
            {
                diff_3d_vs_2d += 1;
            }
        }
    }
    assert!(
        diff_3d_vs_2d > 200,
        "3D CPC_MenuMap3D ribbon must render distinctly from 2D fallback (diff={diff_3d_vs_2d})"
    );
}
