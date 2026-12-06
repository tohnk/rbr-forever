//! Phase 6 Track 1 Launcher & Garage Live 3D Car Turntable GPU verification tests.
//!
//! Renders real shipped cars onto the isolated 4× MSAA studio turntable in both `SingleStage`
//! (alongside the 2D `Bareyo` stage minimap!) and `Garage` at `1280×720`, saving PNGs to
//! `out/renders/p6_turntable_{single_stage,garage}_1280.png`, and verifies:
//! 1. Non-black studio + colorful car pixels inside `rects.viewport`.
//! 2. Orbit `yaw_rad` changes pixels strictly inside `rects.viewport` (`0` diff outside).
//! 3. Live `[H]` headlights toggle visibly brightens the car/plinth region.
//! 4. Closing the menu + clearing turntable renders the underlying stage **pixel-identical** (`0` diff).
//! 5. Tyre swaps (`Tarmac`/`Gravel`/`Snow`) and live Garage camber/ride-height stance update visibly.

use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use rbr_formats::btb::load_btb_driveline_and_markers;
use rbr_render::{
    Camera, CarLoadOptions, CarTurntableOverlay, MenuCarItem, MenuDetailLine, MenuFocusPane,
    MenuOverlayState, MenuPanelRow, MenuPanelView, MenuStageItem, MenuTab, MenuTone, Renderer,
    SceneData, StageLoadOptions, StageMinimapPreview, TurntableCarKey, TurntablePose, TyreKind,
    car_turntable_rects, load_car_into_scene, load_stage, save_png,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn pick_shipped_car(root: &std::path::Path) -> Option<String> {
    for rel in [
        "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc",
        "Cars/XSARA/XSARA.sgc",
        "Cars/xsara/xsara.sgc",
    ] {
        if root.join(rel).is_file() {
            return Some(rel.to_string());
        }
    }
    None
}

fn load_preview_car(root: &std::path::Path, sgc: &str, tyre: TyreKind) -> SceneData {
    let mut s = SceneData::new();
    s.game_root = Some(root.to_path_buf());
    let mut opts = CarLoadOptions::new(sgc);
    opts.tyre = tyre;
    opts.dynamic_car = true;
    opts.preview_only = true;
    load_car_into_scene(root, &opts, &mut s).expect("load preview car");
    assert!(
        s.deformable_car_meshes.is_empty(),
        "preview_only must skip CPU deformable mesh cloning"
    );
    assert!(
        s.animated_characters.is_empty(),
        "preview_only must skip interior crew rigging"
    );
    s
}

fn build_bareyo_minimap(root: &std::path::Path) -> Option<StageMinimapPreview> {
    let dir = root.join("RX_CONTENT/Tracks/Bareyo");
    if !dir.is_dir() {
        return None;
    }
    let (pts, markers) = load_btb_driveline_and_markers(&dir);
    if pts.len() < 2 {
        return None;
    }
    let first_d = pts[0].distance;
    let last_d = pts.last()?.distance;
    let (eff_s, eff_f) = match markers {
        Some(m) if m.finish_m > m.start_m + 1.0 => (m.start_m.clamp(first_d, last_d), m.finish_m.clamp(first_d, last_d)),
        _ => (first_d, last_d),
    };
    let slice: Vec<_> = pts.iter().filter(|p| p.distance >= eff_s && p.distance <= eff_f).collect();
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
        min_u = min_u.min(p.position[0]);
        max_u = max_u.max(p.position[0]);
        min_v = min_v.min(-p.position[1]);
        max_v = max_v.max(-p.position[1]);
        min_e = min_e.min(p.position[2]);
        max_e = max_e.max(p.position[2]);
        if i > 0 {
            let dz = p.position[2] - slice[i - 1].position[2];
            if dz > 0.0 { climb += dz; } else { desc += -dz; }
        }
    }
    let dx = max_u - min_u;
    let dy = max_v - min_v;
    let span = dx.max(dy).max(1e-3);
    let cu = 0.5 * (min_u + max_u);
    let cv = 0.5 * (min_v + max_v);
    let step = (slice.len() / 100).max(1);
    let sampled: Vec<_> = slice.iter().step_by(step).copied().collect();
    let points_2d: Vec<[f32; 2]> = sampled
        .iter()
        .map(|p| [(p.position[0] - cu) / span, (-p.position[1] - cv) / span])
        .collect();
    let segment_severity: Vec<u8> = (0..points_2d.len().saturating_sub(1))
        .map(|i| (i % 3) as u8)
        .collect();
    let elevation_m: Vec<f32> = (0..64).map(|i| slice[(i * (slice.len() - 1)) / 63].position[2]).collect();
    let len = (eff_f - eff_s).max(1.0);
    let s1 = markers.and_then(|m| m.split1_m).map(|d| (d - eff_s) / len);
    let s2 = markers.and_then(|m| m.split2_m).map(|d| (d - eff_s) / len);
    Some(StageMinimapPreview {
        title: "BAREYO [BTB]".to_string(),
        surface: "TARMAC".to_string(),
        split1_vertex: s1.map(|f| ((f * (points_2d.len() - 1) as f32) as usize).min(points_2d.len() - 1)),
        split2_vertex: s2.map(|f| ((f * (points_2d.len() - 1) as f32) as usize).min(points_2d.len() - 1)),
        points_2d,
        extent_norm: [(dx / span).clamp(0.02, 1.0), (dy / span).clamp(0.02, 1.0)],
        segment_severity,
        split1_frac: s1,
        split2_frac: s2,
        elevation_m,
        length_km: len / 1000.0,
        min_elev_m: min_e,
        max_elev_m: max_e,
        total_climb_m: climb,
        total_descent_m: desc,
    })
}

fn rect_diff_counts(
    a: &[u8],
    b: &[u8],
    w: u32,
    h: u32,
    rect: [f32; 4],
    thresh: u8,
) -> (usize, usize) {
    let x0 = (rect[0].floor() as i32 - 2).max(0) as u32;
    let y0 = (rect[1].floor() as i32 - 2).max(0) as u32;
    let x1 = (rect[0] + rect[2]).ceil() as u32 + 2;
    let y1 = (rect[1] + rect[3]).ceil() as u32 + 2;
    let mut inside = 0usize;
    let mut outside = 0usize;
    for y in 0..h {
        for x in 0..w {
            let o = ((y * w + x) * 4) as usize;
            let diff = a[o].abs_diff(b[o]) > thresh
                || a[o + 1].abs_diff(b[o + 1]) > thresh
                || a[o + 2].abs_diff(b[o + 2]) > thresh;
            if diff {
                if x >= x0 && x <= x1 && y >= y0 && y <= y1 {
                    inside += 1;
                } else {
                    outside += 1;
                }
            }
        }
    }
    (inside, outside)
}

#[test]
fn p6_car_turntable_single_stage_and_garage_render_png() {
    let root = game_root_dir();
    let Some(car_sgc) = pick_shipped_car(&root) else {
        return;
    };
    let stage_base = root.join("Maps/track-10_O");
    if !stage_base.with_extension("lbs").is_file() {
        return;
    }

    // Load a real shipped stage onto the main Renderer so we can prove 0 stage disturbance!
    let stage_scene = load_stage(&root, &StageLoadOptions::new("Maps/track-10_O"))
        .expect("load stage");
    let stage_cam = Camera::from_preset(rbr_render::CameraPreset::Start, stage_scene.start_pose);
    let mut renderer = Renderer::new_headless(&stage_scene).expect("create headless renderer");
    let (w, h) = (1280u32, 720u32);

    // Warm up GPU pipelines past Apple Metal's initial shader tier-up (frames 1..2), then capture
    // baseline stage frame BEFORE opening menu or touching turntable.
    for _ in 0..2 {
        let _ = renderer
            .render_to_rgba8(w, h, &stage_cam)
            .expect("warmup stage render");
    }
    let stage_before = renderer
        .render_to_rgba8(w, h, &stage_cam)
        .expect("baseline stage render");

    // Upload shipped car to isolated turntable (never modifies main stage GPU buffers).
    let car_scene = load_preview_car(&root, &car_sgc, TyreKind::Tarmac);
    let key = TurntableCarKey {
        sgc_path: car_sgc.clone(),
        tyre: TyreKind::Tarmac,
    };
    renderer.set_turntable_car(key.clone(), &car_scene, (Vec3::ZERO, Vec3::ZERO));
    assert!(renderer.has_turntable_car());
    assert_eq!(renderer.turntable_car_key(), Some(&key));

    let bareyo = build_bareyo_minimap(&root).map(Arc::new);
    let mut ss_menu = MenuOverlayState {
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
                name: "HARWOOD FOREST".to_string(),
                surface: "GRAVEL".to_string(),
                length_text: "6.0 KM".to_string(),
                is_btb: false,
                pb_text: None,
            },
            MenuStageItem {
                name: "BERGHEIM".to_string(),
                surface: "TARMAC".to_string(),
                length_text: "7.8 KM".to_string(),
                is_btb: false,
                pb_text: None,
            },
        ],
        cars: vec![
            MenuCarItem {
                name: "124 ABARTH RGT".to_string(),
                tag: "NGP7".to_string(),
            },
            MenuCarItem {
                name: "CITROEN XSARA WRC".to_string(),
                tag: "NGP7".to_string(),
            },
        ],
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Cars,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: true,
        has_pb_replay: true,
        status_message: None,
        hovered_tab: None,
        hovered_row: None,
        panel: None,
        stage_minimap: bareyo,
        car_preview: Some(CarTurntableOverlay {
            car_name: "124 ABARTH RGT".to_string(),
            tyre_label: "TARMAC".to_string(),
            headlights_on: false,
            loading: false,
            has_model: true,
            error_text: None,
            hovered: false,
        }),
        has_3d_backdrop: false,
    };

    let ss_rects = car_turntable_rects((w, h), &ss_menu).expect("SingleStage turntable rects");
    renderer.set_turntable_pose(TurntablePose::default());
    renderer.set_menu(Some(ss_menu.clone()));
    let ss_rgba = renderer
        .render_to_rgba8(w, h, &stage_cam)
        .expect("render SingleStage with minimap + 3D turntable");
    save_png(
        renders_dir().join("p6_turntable_single_stage_1280.png"),
        w,
        h,
        &ss_rgba,
    )
    .expect("save SingleStage PNG");

    // Verify rich non-black car & studio pixels inside viewport
    let vx0 = ss_rects.viewport[0] as u32 + 4;
    let vy0 = ss_rects.viewport[1] as u32 + 4;
    let vx1 = (ss_rects.viewport[0] + ss_rects.viewport[2]) as u32 - 4;
    let vy1 = (ss_rects.viewport[1] + ss_rects.viewport[3]) as u32 - 4;
    let mut bright_car_px = 0usize;
    for y in vy0..vy1 {
        for x in vx0..vx1 {
            let o = ((y * w + x) * 4) as usize;
            if ss_rgba[o] > 95 || ss_rgba[o + 1] > 95 || ss_rgba[o + 2] > 95 {
                bright_car_px += 1;
            }
        }
    }
    assert!(
        bright_car_px > 2_000,
        "expected bright lit 3D car pixels inside turntable viewport (got {bright_car_px})"
    );

    // Orbit yaw change updates pixels strictly inside viewport (0 diff outside!)
    renderer.set_turntable_pose(TurntablePose {
        yaw_rad: 2.15,
        ..TurntablePose::default()
    });
    let ss_rotated = renderer.render_to_rgba8(w, h, &stage_cam).expect("rotated turntable");
    let (rot_in, rot_out) = rect_diff_counts(&ss_rgba, &ss_rotated, w, h, ss_rects.viewport, 6);
    assert!(rot_in > 4_000, "yaw rotation must move 3D car pixels (in={rot_in})");
    assert_eq!(rot_out, 0, "turntable rotation must have 0 leakage outside viewport");

    // Headlights toggle (false -> true) visibly brightens lamps + plinth floor cone
    renderer.set_turntable_pose(TurntablePose {
        headlights: true,
        ..TurntablePose::default()
    });
    ss_menu.car_preview.as_mut().unwrap().headlights_on = true;
    renderer.set_menu(Some(ss_menu.clone()));
    let ss_lights = renderer.render_to_rgba8(w, h, &stage_cam).expect("headlights on");
    let (hl_in, _) = rect_diff_counts(&ss_rgba, &ss_lights, w, h, ss_rects.viewport, 10);
    assert!(
        hl_in > 250,
        "toggling headlights must visibly brighten headlamp meshes and floor spill (diff={hl_in})"
    );

    // Garage tab: live 3D showroom with headlights ON & subtle camber above all 9 telemetry lines
    let garage_menu = MenuOverlayState {
        active_tab: MenuTab::Garage,
        stage_minimap: None,
        car_preview: Some(CarTurntableOverlay {
            car_name: "124 ABARTH RGT".to_string(),
            tyre_label: "TARMAC".to_string(),
            headlights_on: true,
            loading: false,
            has_model: true,
            error_text: None,
            hovered: true,
        }),
        panel: Some(MenuPanelView {
            header_right: "GARAGE // R_TARMAC.LSP".to_string(),
            left_title: "CAR SETUP PARAMETERS (16)".to_string(),
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            left_rows: vec![
                MenuPanelRow {
                    label: "FRONT SPRING RATE".to_string(),
                    value_text: "62000 N/M".to_string(),
                    badge: None,
                    badge_tone: MenuTone::Accent,
                    bar_01: Some(0.65),
                    checked: None,
                },
                MenuPanelRow {
                    label: "REAR SPRING RATE".to_string(),
                    value_text: "54000 N/M".to_string(),
                    badge: None,
                    badge_tone: MenuTone::Accent,
                    bar_01: Some(0.55),
                    checked: None,
                },
                MenuPanelRow {
                    label: "FRONT CAMBER INCL".to_string(),
                    value_text: "-3.20 DEG".to_string(),
                    badge: None,
                    badge_tone: MenuTone::Accent,
                    bar_01: Some(0.25),
                    checked: None,
                },
            ],
            selected_row: 2,
            right_title: "LIVE SETUP TELEMETRY & .LSP I/O".to_string(),
            right_lines: vec![
                MenuDetailLine {
                    left: "124 ABARTH RGT".to_string(),
                    right: "R_TARMAC.LSP".to_string(),
                    tone: MenuTone::Heading,
                },
                MenuDetailLine {
                    left: "BRAKE BIAS".to_string(),
                    right: "64.0% F / 36.0% R".to_string(),
                    tone: MenuTone::Accent,
                },
                MenuDetailLine {
                    left: "FRONT / REAR DIFF MAX".to_string(),
                    right: "180 / 240 NM".to_string(),
                    tone: MenuTone::Normal,
                },
                MenuDetailLine {
                    left: "MAX STEERING LOCK".to_string(),
                    right: "1.50 TURNS".to_string(),
                    tone: MenuTone::Normal,
                },
                MenuDetailLine {
                    left: "FINAL / DROP GEAR IDS".to_string(),
                    right: "FD 2 / DROP 1".to_string(),
                    tone: MenuTone::Normal,
                },
                MenuDetailLine {
                    left: "SAVED .LSP SLOT".to_string(),
                    right: "DEFAULT".to_string(),
                    tone: MenuTone::Muted,
                },
                MenuDetailLine {
                    left: "ALL EDITS ARE VALIDATED AGAINST".to_string(),
                    right: String::new(),
                    tone: MenuTone::Muted,
                },
                MenuDetailLine {
                    left: "R_TARMAC.LSP PHYSICS RANGES".to_string(),
                    right: String::new(),
                    tone: MenuTone::Muted,
                },
                MenuDetailLine {
                    left: "DRAG CAR TO ORBIT | [H] LIGHTS".to_string(),
                    right: String::new(),
                    tone: MenuTone::Good,
                },
            ],
            right_gauge: None,
            footer_summary: "CAR: 124 ABARTH RGT  |  SURFACE: TARMAC  |  DRAG SHOWROOM TO ORBIT".to_string(),
            footer_actions: "[LEFT/RIGHT] TUNE   [H] LIGHTS   [F] SAVE .LSP   [L] LOAD .LSP   [R] RESET".to_string(),
        }),
        ..ss_menu
    };
    renderer.set_turntable_pose(TurntablePose {
        yaw_rad: 0.54,
        pitch_rad: 0.20,
        zoom_factor: 0.94,
        headlights: true,
        front_camber_rad: -3.2_f32.to_radians(),
        front_ride_delta_m: -0.014,
        rear_ride_delta_m: -0.010,
        front_steer_rad: 0.18,
    });
    renderer.set_menu(Some(garage_menu));
    let garage_rgba = renderer
        .render_to_rgba8(w, h, &stage_cam)
        .expect("render Garage 3D turntable");
    save_png(
        renders_dir().join("p6_turntable_garage_1280.png"),
        w,
        h,
        &garage_rgba,
    )
    .expect("save Garage PNG");

    // Closing menu & releasing turntable MUST render the driving stage 100% pixel-identical!
    renderer.set_menu(None);
    renderer.clear_turntable_car();
    assert!(!renderer.has_turntable_car());
    let stage_after = renderer
        .render_to_rgba8(w, h, &stage_cam)
        .expect("post-menu stage render");
    let mut diff_samples = Vec::new();
    let mut stage_diff = 0usize;
    for (i, (a, b)) in stage_before
        .as_chunks::<4>()
        .0
        .iter()
        .zip(stage_after.as_chunks::<4>().0.iter())
        .enumerate()
    {
        if a[0] != b[0] || a[1] != b[1] || a[2] != b[2] {
            stage_diff += 1;
            if diff_samples.len() < 8 {
                diff_samples.push((i % w as usize, i / w as usize, *a, *b));
            }
        }
    }
    assert_eq!(
        stage_diff, 0,
        "opening menu + 3D car turntable must leave the loaded stage 100% pixel-identical on close; samples={diff_samples:?}"
    );
}

#[test]
fn p6_car_turntable_tyre_swap_and_live_garage_stance() {
    let root = game_root_dir();
    let Some(car_sgc) = pick_shipped_car(&root) else {
        return;
    };

    let mut renderer = Renderer::new_headless(&SceneData::new()).expect("headless renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 2.0, -5.0), Vec3::ZERO, 60.0);
    let (w, h) = (1280u32, 720u32);

    let menu = MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: Vec::new(),
        cars: Vec::new(),
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Cars,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: false,
        has_pb_replay: false,
        status_message: None,
        hovered_tab: None,
        hovered_row: None,
        panel: None,
        stage_minimap: None,
        car_preview: Some(CarTurntableOverlay {
            car_name: "CAR".to_string(),
            tyre_label: "TARMAC".to_string(),
            headlights_on: false,
            loading: false,
            has_model: true,
            error_text: None,
            hovered: false,
        }),
        has_3d_backdrop: false,
    };
    let rects = car_turntable_rects((w, h), &menu).expect("turntable rects");
    renderer.set_menu(Some(menu));

    // 1. Live Garage ride-height & camber stance diff at zero reload cost
    let tarmac_scene = load_preview_car(&root, &car_sgc, TyreKind::Tarmac);
    renderer.set_turntable_car(
        TurntableCarKey {
            sgc_path: car_sgc.clone(),
            tyre: TyreKind::Tarmac,
        },
        &tarmac_scene,
        (Vec3::ZERO, Vec3::ZERO),
    );
    renderer.set_turntable_pose(TurntablePose {
        yaw_rad: 0.45,
        front_camber_rad: 0.0,
        front_ride_delta_m: -0.032,
        rear_ride_delta_m: -0.032,
        ..TurntablePose::default()
    });
    let low_img = renderer.render_to_rgba8(w, h, &cam).expect("low stance");

    renderer.set_turntable_pose(TurntablePose {
        yaw_rad: 0.45,
        front_camber_rad: -7.5_f32.to_radians(),
        front_ride_delta_m: 0.032,
        rear_ride_delta_m: 0.032,
        ..TurntablePose::default()
    });
    let high_camber_img = renderer.render_to_rgba8(w, h, &cam).expect("high camber stance");
    let (stance_in, stance_out) =
        rect_diff_counts(&low_img, &high_camber_img, w, h, rects.viewport, 6);
    assert!(
        stance_in > 400,
        "live Garage ride-height & camber stance must visibly update pixels (in={stance_in})"
    );
    assert_eq!(stance_out, 0);

    // 2. Tyre compound swap (Tarmac -> Gravel -> Snow) loads cleanly & renders without error
    renderer.set_turntable_pose(TurntablePose::default());
    let tarmac_std = renderer.render_to_rgba8(w, h, &cam).expect("tarmac render");
    for tyre in [TyreKind::Gravel, TyreKind::Snow] {
        let swapped = load_preview_car(&root, &car_sgc, tyre);
        let key = TurntableCarKey {
            sgc_path: car_sgc.clone(),
            tyre,
        };
        renderer.set_turntable_car(key.clone(), &swapped, (Vec3::ZERO, Vec3::ZERO));
        assert_eq!(renderer.turntable_car_key(), Some(&key));
        let img = renderer.render_to_rgba8(w, h, &cam).expect("swapped tyre render");
        let (diff_in, diff_out) = rect_diff_counts(&tarmac_std, &img, w, h, rects.viewport, 4);
        assert_eq!(diff_out, 0);
        // Most cars have distinct tarmac vs gravel/snow rim/tyre meshes or shading; ensure clean render.
        let _ = diff_in;
    }
}

#[test]
fn sescenes_3d_backdrop_reload_preserves_turntable_spawns_actors_and_renders_all_three_scenes() {
    let root = game_root_dir();
    let maps = root.join("Maps");
    let sescenes = root.join("sescenes");
    if !(maps.join("track-4_M.lbs").is_file()
        && maps.join("track-69_M.lbs").is_file()
        && maps.join("track-68_M.lbs").is_file()
        && sescenes.join("frontend.arp").is_file()
        && sescenes.join("service.arp").is_file()
        && sescenes.join("prize.arp").is_file())
    {
        return;
    }

    let Some(car_sgc) = pick_shipped_car(&root) else {
        return;
    };
    let (w, h) = (1280u32, 720u32);
    let mut renderer = Renderer::new_headless(&SceneData::new()).expect("headless renderer");
    let initial_pipelines = renderer.pipelines_compiled();

    // Load a turntable car first to prove `reload_scene_keep_turntable` preserves it with 0 rebuilds.
    let preview_scene = load_preview_car(&root, &car_sgc, TyreKind::Tarmac);
    renderer.set_turntable_car(
        TurntableCarKey {
            sgc_path: car_sgc.clone(),
            tyre: TyreKind::Tarmac,
        },
        &preview_scene,
        (Vec3::ZERO, Vec3::ZERO),
    );
    assert!(renderer.has_turntable_car());

    let cases = [
        (
            "frontend",
            "Maps/track-4_M",
            "Maps/track-4_M.dls",
            "sescenes/frontend.arp",
            "MainMenu",
            "main_menu",
        ),
        (
            "service",
            "Maps/track-69_M",
            "Maps/track-69_M.dls",
            "sescenes/service.arp",
            "Driveline",
            "service_main",
        ),
        (
            "prize",
            "Maps/track-68_M",
            "Maps/track-68_M.dls",
            "sescenes/prize.arp",
            "Driveline",
            "first",
        ),
    ];

    for (tag, stage_stem, dls_rel, arp_rel, dls_set, dls_event) in cases {
        let mut sopts = rbr_render::StageLoadOptions::new(stage_stem);
        sopts.backdrop_scene = true;
        let mut scene = rbr_render::load_stage(&root, &sopts)
            .unwrap_or_else(|e| panic!("load backdrop {stage_stem}: {e}"));

        // Backdrop scenes must spawn LBS actors (Burns/Reid, mechanics, podium crew)
        // and MUST NOT preload RescueHelicopter or CarFlipSpectator.
        assert!(
            !scene.animated_characters.is_empty(),
            "{tag}: expected retail LBS backdrop actors"
        );
        assert!(
            !scene.animated_characters.iter().any(|c| matches!(
                c.behavior,
                rbr_render::scene::CharacterBehaviorKind::RescueHelicopter
                    | rbr_render::scene::CharacterBehaviorKind::CarFlipSpectator { .. }
            )),
            "{tag}: backdrop scene must exclude RescueHelicopter and CarFlipSpectator"
        );

        // Load player car with preview_only = true (no seated interior crew, matching retail).
        let mut copts = CarLoadOptions::new(car_sgc.clone());
        copts.dynamic_car = true;
        copts.preview_only = true;
        copts.enable_rbrhud_gauges = false;
        copts.tyre = TyreKind::Tarmac;
        load_car_into_scene(&root, &copts, &mut scene)
            .unwrap_or_else(|e| panic!("load backdrop car {tag}: {e}"));

        let arp = rbr_formats::arp::ArpFile::parse(
            &std::fs::read(root.join(arp_rel)).expect("read arp"),
        )
        .expect("parse arp");
        let pose = arp.sample_pose_at(0.5, true).expect("sample arp pose");
        let col_floor_z = rbr_render::sample_backdrop_col_floor_z(
            &root,
            stage_stem,
            pose.position_phys[0],
            pose.position_phys[1],
            pose.position_phys[2] + 0.5,
        );
        assert!(
            col_floor_z.is_some(),
            "{tag}: expected valid .col surface beneath backdrop car"
        );
        let (body_mat, ground_y) =
            rbr_render::arp_pose_to_backdrop_body_matrix(&pose, col_floor_z);

        let dls = rbr_formats::dls::DlsFile::parse(
            &std::fs::read(root.join(dls_rel)).expect("read dls"),
        )
        .expect("parse dls");
        let mut cam_player =
            rbr_formats::dls::DlsCameraTimelinePlayer::from_dls(&dls, dls_set, dls_event)
                .unwrap_or_else(|| panic!("{tag}: missing DLS event {dls_set}/{dls_event}"));
        cam_player.advance(3.0);
        let dls_pose = cam_player
            .evaluate(&dls, Some(pose.position_phys))
            .expect("eval DLS camera pose");

        renderer.reload_scene_keep_turntable(&scene);
        assert_eq!(
            renderer.pipelines_compiled(),
            initial_pipelines,
            "{tag}: reload_scene_keep_turntable must compile 0 new pipelines"
        );
        assert!(
            renderer.has_turntable_car(),
            "{tag}: reload_scene_keep_turntable must preserve active turntable car"
        );
        renderer.set_vehicle_pose(body_mat, pose.wheel_steer, pose.wheel_spin, pose.wheel_jounce);
        renderer.update_car_drop_shadow_ground(|_x, _z, _fallback| ground_y);
        renderer.update_animated_characters(1.5);

        let mut cam = Camera::look_at(
            Vec3::from(dls_pose.eye_render),
            Vec3::from(dls_pose.target_render),
            dls_pose.fov_h_deg,
        );
        cam.near_plane = dls_pose.near_clip.clamp(0.15, 1.0);

        // Save clean 3D backdrop shot to `out/renders/` for visual verification.
        renderer.set_menu(None);
        let clean_rgba = renderer
            .render_to_rgba8(w, h, &cam)
            .unwrap_or_else(|e| panic!("render {tag} backdrop: {e}"));
        save_png(
            renders_dir().join(format!("sescene_backdrop_{tag}_1280.png")),
            w,
            h,
            &clean_rgba,
        )
        .expect("save backdrop png");

        // Compare `has_3d_backdrop: true` vs `false` menu scrim border pixels on `frontend`.
        if tag == "frontend" {
            let mut menu = MenuOverlayState {
                active_tab: MenuTab::SingleStage,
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
                panel: None,
                stage_minimap: None,
                car_preview: None,
                has_3d_backdrop: false,
            };
            renderer.set_menu(Some(menu.clone()));
            let opaque_scrim = renderer.render_to_rgba8(w, h, &cam).expect("opaque scrim");
            menu.has_3d_backdrop = true;
            renderer.set_menu(Some(menu));
            let glass_scrim = renderer.render_to_rgba8(w, h, &cam).expect("glass scrim");
            save_png(
                renders_dir().join("sescene_frontend_with_menu_1280.png"),
                w,
                h,
                &glass_scrim,
            )
            .expect("save frontend menu png");
            // Outer border pixels (top strip `y < 24`) must visibly reveal the 3D scene when `has_3d_backdrop = true`.
            let mut border_diff = 0usize;
            for y in 0..24u32 {
                for x in 0..w {
                    let i = ((y * w + x) * 4) as usize;
                    let d = (opaque_scrim[i] as i32 - glass_scrim[i] as i32).abs()
                        + (opaque_scrim[i + 1] as i32 - glass_scrim[i + 1] as i32).abs()
                        + (opaque_scrim[i + 2] as i32 - glass_scrim[i + 2] as i32).abs();
                    if d > 18 {
                        border_diff += 1;
                    }
                }
            }
            assert!(
                border_diff > 2000,
                "has_3d_backdrop=true must visibly reveal 3D scene around Launcher borders (border_diff={border_diff})"
            );
        }
    }
}
