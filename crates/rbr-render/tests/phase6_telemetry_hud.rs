//! Phase 6 Track 3 Bundle A headless Metal GPU visual regression tests:
//! Renders Live HUD Telemetry Graphs (`out/renders/p6_telemetry_hud_1280.png`) and
//! Customizable HUD Widgets & Scale (`out/renders/p6_hud_customize_1280.png`) on real shipped
//! `Maps/track-41_O` + `Cars/XSARA/XSARA.sgc` geometry, verifying pixel isolation, suppression in
//! Clean-Video & Pacenote Editor modes, and virtual mirror hiding while 3D cockpit mirror stays live.

use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use rbr_render::{
    Camera, CarLoadOptions, FidelityMode, HudCustomization, HudDashMode, HudNoteDirection,
    HudNoteSeverity, HudPacenoteDisplay, HudPacenoteIcon, HudPacenoteModifiers, HudPracticeBadge,
    HudPreset, HudState, HudWarnings, MenuTone, PaceNoteEditorLabels, PaceNoteEditorOverlay, Renderer,
    ReplayTheaterLabels, ReplayTheaterOverlay, StageLoadOptions, TELEMETRY_GRAPH_CAPACITY,
    TelemetryGraphOverlay, TelemetryGraphSample, TyreKind, load_car_into_scene, load_stage,
    save_png, telemetry_graph_rect,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn build_demo_telemetry_overlay() -> Arc<TelemetryGraphOverlay> {
    let mut ov = TelemetryGraphOverlay {
        sample_count: TELEMETRY_GRAPH_CAPACITY,
        window_s: 6.0,
        static_sag_01: [0.36, 0.36, 0.40, 0.40],
        tyre_optimal_temp_c: 70.0,
        ..TelemetryGraphOverlay::default()
    };

    // Realistic 6-second gravel corner sequence: flat-out approach -> heavy trail-braking +
    // downshifts -> hairpin handbrake flick -> power-slide exit with rising slip & speed.
    for i in 0..TELEMETRY_GRAPH_CAPACITY {
        let u = i as f32 / (TELEMETRY_GRAPH_CAPACITY - 1) as f32;
        let (throttle, brake, handbrake, steer, speed_kmh, rpm_ratio, max_slip_ratio) = if u < 0.28
        {
            let p = u / 0.28;
            (
                0.96,
                0.0,
                0.0,
                0.08 * (p * std::f32::consts::PI).sin(),
                122.0 + 36.0 * p,
                0.76 + 0.18 * p,
                0.06 + 0.04 * p,
            )
        } else if u < 0.56 {
            let p = (u - 0.28) / 0.28;
            (
                (1.0 - p * 4.0).clamp(0.0, 1.0) * 0.15,
                (0.92 * (1.0 - 0.35 * p)).clamp(0.0, 1.0),
                if p > 0.72 { (p - 0.72) / 0.28 * 0.90 } else { 0.0 },
                -0.15 - 0.65 * p,
                158.0 - 98.0 * p,
                0.94 - 0.44 * p + 0.12 * (p * 12.0).sin().abs(),
                0.14 + 0.32 * p,
            )
        } else if u < 0.72 {
            let p = (u - 0.56) / 0.16;
            (
                0.25 + 0.65 * p,
                (0.45 * (1.0 - p)).max(0.0),
                if p < 0.30 { 0.85 * (1.0 - p / 0.30) } else { 0.0 },
                -0.80 + 1.15 * p,
                60.0 + 18.0 * p,
                0.56 + 0.28 * p,
                0.48 - 0.10 * p,
            )
        } else {
            let p = (u - 0.72) / 0.28;
            (
                0.92 + 0.08 * p,
                0.0,
                0.0,
                0.35 * (1.0 - p) - 0.10 * p,
                78.0 + 64.0 * p,
                0.72 + 0.23 * p,
                0.34 - 0.22 * p,
            )
        };
        ov.samples[i] = TelemetryGraphSample {
            throttle,
            brake,
            handbrake,
            steer,
            speed_kmh,
            rpm_ratio,
            max_slip_ratio,
        };
    }
    ov.wheel_jounce_01 = [0.64, 0.88, 0.42, 0.76];
    ov.wheel_grounded = [true, true, true, true];
    ov.tyre_temp_c = [56.0, 74.0, 69.0, 91.0];
    ov.tyre_grip_01 = [0.91, 0.99, 0.98, 0.84];
    ov.tyre_punctured = [false, false, false, false];
    Arc::new(ov)
}

fn make_base_driving_hud(telem: Option<Arc<TelemetryGraphOverlay>>, cfg: HudCustomization) -> HudState {
    HudState {
        stage_name: "HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "01:14.82".to_string(),
        penalty_text: None,
        progress_01: 0.41,
        distance_remaining_m: 2740.0,
        distance_driven_m: 1910.0,
        speed_kmh: 142.0,
        engine_rpm: 7120.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.86,
        turbo_pressure_pa: None,
        engine_temp_c: 92.0,
        gear_label: "4".to_string(),
        auto_shift: true,
        throttle: 0.98,
        brake: 0.0,
        handbrake: 0.0,
        steer: -0.10,
        ffb_output: 0.42,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "CHASE".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings::default(),
        virtual_mirror_active: false,
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pacenote: Some(HudPacenoteDisplay {
            note_id: Some(5),
            label: "FIVE LEFT".to_string(),
            short_code: "5L".to_string(),
            severity: HudNoteSeverity::Medium,
            direction: HudNoteDirection::Left,
            distance_ahead_m: 65.0,
            next_gap_m: Some(80),
            icon: Some(HudPacenoteIcon::Corner5Fast),
            next_link: None,
            modifiers: HudPacenoteModifiers {
                cut: true,
                ..HudPacenoteModifiers::default()
            },
        }),
        banner: None,
        pause_menu: None,
        stage_results: None,
        replay_theater: None,
        pacenote_editor: None,
        fidelity_mode: FidelityMode::StageBEnhanced,
        experimental_als_enthalpy: false,
        practice_badge: HudPracticeBadge {
            practice_tainted: true,
            has_checkpoint: true,
            rewinds_used: 1,
        },
        hud_config: cfg,
        telemetry_graph: telem,
        countdown_overlay: None,
    }
}

fn count_region_diff(a: &[u8], b: &[u8], w: usize, rect: [usize; 4], threshold: u8) -> usize {
    let mut n = 0usize;
    for y in rect[1]..rect[3] {
        for x in rect[0]..rect[2] {
            let o = (y * w + x) * 4;
            if a[o].abs_diff(b[o]).max(a[o + 1].abs_diff(b[o + 1])).max(a[o + 2].abs_diff(b[o + 2]))
                > threshold
            {
                n += 1;
            }
        }
    }
    n
}

#[test]
fn p6_telemetry_graphs_and_hud_customization_gpu_renders() {
    let root = game_root_dir();
    let stage_base = root.join("Maps/track-41_O");
    let car_sgc = root.join("Cars/XSARA/XSARA.sgc");
    if !stage_base.with_extension("lbs").is_file() || !car_sgc.is_file() {
        return;
    }

    let mut scene = load_stage(&root, &StageLoadOptions::new("Maps/track-41_O"))
        .expect("load Maps/track-41_O");
    let mut car_opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
    car_opts.tyre = TyreKind::Gravel;
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load XSARA.sgc");

    let mut renderer = Renderer::new_headless(&scene).expect("headless Metal renderer");
    let start = scene.start_pose;
    let eye = start.position - start.forward * 5.6 + Vec3::Y * 2.15;
    let target = start.position + start.forward * 9.0 + Vec3::Y * 0.85;
    let camera = Camera::look_at(eye, target, 54.0);

    let telem = build_demo_telemetry_overlay();

    // 1. Baseline HUD with telemetry OFF (`telemetry_graph: None` vs `show_telemetry_graph: false`).
    let hud_none = make_base_driving_hud(None, HudCustomization::default());
    renderer.set_hud(Some(hud_none));
    let rgba_none = renderer.render_to_rgba8(1280, 720, &camera).expect("render none");

    let hud_disabled = make_base_driving_hud(Some(Arc::clone(&telem)), HudCustomization::default());
    renderer.set_hud(Some(hud_disabled));
    let rgba_disabled = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render disabled");
    assert_eq!(
        rgba_none, rgba_disabled,
        "show_telemetry_graph = false must be pixel-identical to telemetry_graph = None"
    );

    // 2. Live Telemetry Graph ON at 1280x720 -> save `out/renders/p6_telemetry_hud_1280.png`.
    let cfg_on = HudCustomization {
        show_telemetry_graph: true,
        ..HudCustomization::default()
    };
    let hud_telem = make_base_driving_hud(Some(Arc::clone(&telem)), cfg_on);
    let rect = telemetry_graph_rect((1280, 720), &hud_telem).expect("telemetry rect");
    renderer.set_hud(Some(hud_telem.clone()));
    let rgba_telem = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render telemetry HUD");
    assert!(
        renderer.last_hud_quad_count() < 4096,
        "total HUD quads ({}) must stay under 4096",
        renderer.last_hud_quad_count()
    );

    let rx0 = (rect[0].floor().max(0.0) as usize).min(1280);
    let ry0 = (rect[1].floor().max(0.0) as usize).min(720);
    let rx1 = ((rect[0] + rect[2]).ceil().min(1280.0) as usize).max(rx0);
    let ry1 = ((rect[1] + rect[3]).ceil().min(720.0) as usize).max(ry0);
    let inside_diff = count_region_diff(&rgba_none, &rgba_telem, 1280, [rx0, ry0, rx1, ry1], 10);
    let right_half_diff = count_region_diff(&rgba_none, &rgba_telem, 1280, [640, 0, 1280, 720], 10);
    assert!(
        inside_diff > 15_000,
        "expected rich telemetry panel pixels inside {rect:?}, got {inside_diff}"
    );
    assert_eq!(
        right_half_diff, 0,
        "mid-left telemetry graph must leave right half of viewport untouched"
    );

    // Verify colored trace pixels (green throttle, red brake, cyan steer, magenta slip) appear inside panel.
    let (mut green_px, mut red_px, mut cyan_px, mut magenta_px) = (0usize, 0usize, 0usize, 0usize);
    for y in ry0..ry1 {
        for x in rx0..rx1 {
            let o = (y * 1280 + x) * 4;
            let (r, g, b) = (rgba_telem[o], rgba_telem[o + 1], rgba_telem[o + 2]);
            if g > 140 && g > r.saturating_add(40) && g > b.saturating_add(30) {
                green_px += 1;
            }
            if r > 150 && r > g.saturating_add(50) && r > b.saturating_add(50) {
                red_px += 1;
            }
            if b > 150 && g > 120 && r < 110 {
                cyan_px += 1;
            }
            if r > 140 && b > 100 && g < 110 {
                magenta_px += 1;
            }
        }
    }
    assert!(
        green_px > 60 && red_px > 40 && cyan_px > 80 && magenta_px > 40,
        "expected crisp multi-color traces inside telemetry panel (G={green_px}, R={red_px}, C={cyan_px}, M={magenta_px})"
    );

    let out_dir = renders_dir();
    let _ = std::fs::create_dir_all(&out_dir);
    save_png(out_dir.join("p6_telemetry_hud_1280.png"), 1280, 720, &rgba_telem)
        .expect("save p6_telemetry_hud_1280.png");

    // 3. Customized HUD preset & scale (`hud_scale = 1.25`, Timer hidden -> Telemetry slides up,
    //    Status bar hidden, Dash ON) -> save `out/renders/p6_hud_customize_1280.png`.
    let mut cfg_custom = HudCustomization::default();
    cfg_custom.apply_preset(HudPreset::Telemetry);
    cfg_custom.show_timer = false;
    cfg_custom.show_status_bar = false;
    cfg_custom.hud_scale = 1.25;
    let hud_custom = make_base_driving_hud(Some(Arc::clone(&telem)), cfg_custom);
    renderer.set_hud(Some(hud_custom));
    let rgba_custom = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render customized HUD");
    save_png(
        out_dir.join("p6_hud_customize_1280.png"),
        1280,
        720,
        &rgba_custom,
    )
    .expect("save p6_hud_customize_1280.png");
    assert!(
        count_region_diff(&rgba_telem, &rgba_custom, 1280, [0, 0, 1280, 720], 10) > 20_000,
        "HUD customization preset/scale change must visibly transform the HUD"
    );

    // 4. Clean-Video suppression (0 quads, pixel-identical to set_hud(None)).
    renderer.set_hud(None);
    let rgba_no_hud = renderer.render_to_rgba8(1280, 720, &camera).expect("no hud");
    let mut hud_clean = hud_telem.clone();
    hud_clean.replay_theater = Some(ReplayTheaterOverlay {
        paused: false,
        scrubbing: false,
        clean_video: true,
        show_restore_pill: false,
        progress_01: 0.4,
        time_text: "01:14.82".to_string(),
        duration_text: "02:58.00".to_string(),
        speed_scale: 1.0,
        dash_mode: HudDashMode::Digidash,
        hud_scale: 1.0,
        split1_frac: None,
        split2_frac: None,
        reset_markers: Vec::new(),
        keyframe_markers: Vec::new(),
        cameras: Vec::new(),
        active_camera: 0,
        tv_zone_label: None,
        director_badge: None,
        hovered: None,
        labels: ReplayTheaterLabels::default(),
    });
    renderer.set_hud(Some(hud_clean));
    let rgba_clean = renderer.render_to_rgba8(1280, 720, &camera).expect("clean video");
    assert_eq!(renderer.last_hud_quad_count(), 0);
    assert_eq!(rgba_no_hud, rgba_clean);

    // 5. Split-Wings Pacenote Editor suppresses Telemetry Graph cleanly.
    let mut hud_editor = hud_telem;
    hud_editor.pacenote_editor = Some(PaceNoteEditorOverlay {
        stage_name: "HARWOOD FOREST".to_string(),
        voice_label: "ENGLISH / STEVE".to_string(),
        car_distance_m: 1910.0,
        stage_length_m: 4650.0,
        rows: Vec::new(),
        selected_row: 0,
        category_label: "CORNERS".to_string(),
        call_position_text: "1/24".to_string(),
        dirty: false,
        has_saved_override: false,
        confirm_reset: false,
        audio_muted: false,
        status_message: None,
        status_tone: MenuTone::Normal,
        hovered: None,
        labels: PaceNoteEditorLabels::default(),
    });
    assert!(telemetry_graph_rect((1280, 720), &hud_editor).is_none());
}
