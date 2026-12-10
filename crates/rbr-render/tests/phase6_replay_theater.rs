//! Phase 6 Track 2 Subsystem 1 headless Metal GPU visual regression test:
//! Renders the Replay Theater bottom HUD scrub bar, Split 1/2 cyan ticks, pose-reset ticks,
//! clickable speed/camera pills, active `.dls` TV camera zone badge (`TV 4/28 DLS`), Digidash
//! coexistence, `HudDashMode::Off` + `REPLAY PAUSED` banner coexistence, and Clean-Video
//! `0`-quad vs bottom-right restore pill modes on real shipped stage + car geometry.

use std::path::PathBuf;

use glam::Vec3;
use rbr_render::{
    Camera, CarLoadOptions, HudBannerDisplay, HudBannerKind, HudDashMode, HudState, HudWarnings,
    REPLAY_SPEED_STEPS, Renderer, ReplayCameraPill, ReplayResetMarker, ReplayTheaterHit,
    ReplayTheaterLabels, ReplayTheaterOverlay, StageLoadOptions, TyreKind, load_car_into_scene,
    load_stage, replay_theater_hit_test, save_png,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn make_replay_theater_hud(
    dash_mode: HudDashMode,
    clean_video: bool,
    show_restore_pill: bool,
    paused: bool,
) -> HudState {
    let theater = ReplayTheaterOverlay {
        paused,
        scrubbing: false,
        clean_video,
        show_restore_pill,
        progress_01: 0.44,
        time_text: "01:18.42".to_string(),
        duration_text: "02:58.15".to_string(),
        speed_scale: REPLAY_SPEED_STEPS[2],
        dash_mode,
        hud_scale: 1.0,
        split1_frac: Some(0.31),
        split2_frac: Some(0.69),
        reset_markers: vec![
            ReplayResetMarker {
                frac_01: 0.21,
                is_start_respawn: false,
            },
            ReplayResetMarker {
                frac_01: 0.56,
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
        hovered: Some(ReplayTheaterHit::Camera(0)),
        labels: ReplayTheaterLabels::default(),
    };
    HudState {
        stage_name: "REPLAY: HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "01:18.42".to_string(),
        penalty_text: Some("1.0X".to_string()),
        progress_01: 0.44,
        distance_remaining_m: 3420.0,
        distance_driven_m: 2680.0,
        speed_kmh: 118.4,
        engine_rpm: 6150.0,
        redline_rpm: 7800.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.72,
        turbo_pressure_pa: None,
        engine_temp_c: 91.0,
        gear_label: "4".to_string(),
        auto_shift: true,
        throttle: 0.88,
        brake: 0.0,
        handbrake: 0.0,
        steer: -0.14,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "TV CAM".to_string(),
        input_label: "RPL".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode,
        warnings: HudWarnings::default(),
        virtual_mirror_active: false,
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pause_menu: None,
        stage_results: None,
        pacenote: None,
        banner: if paused && !clean_video {
            Some(HudBannerDisplay {
                title: "REPLAY PAUSED".to_string(),
                subtitle: "PRESS [SPACE] TO RESUME - [</>] SCRUB - [+/-] SPEED".to_string(),
                kind: HudBannerKind::Countdown,
            })
        } else {
            None
        },
        replay_theater: Some(theater),
        pacenote_editor: None,
        fidelity_mode: rbr_render::FidelityMode::AuthenticNgp75,
        experimental_als_enthalpy: false,
        practice_badge: rbr_render::HudPracticeBadge::default(),
        hud_config: rbr_render::HudCustomization::default(),
        telemetry_graph: None,
        countdown_overlay: None,
    }
}

fn count_diff_pixels(a: &[u8], b: &[u8], threshold: i32) -> usize {
    a.as_chunks::<4>()
        .0
        .iter()
        .zip(b.as_chunks::<4>().0.iter())
        .filter(|(p, q)| {
            (i32::from(p[0]) - i32::from(q[0])).abs() > threshold
                || (i32::from(p[1]) - i32::from(q[1])).abs() > threshold
                || (i32::from(p[2]) - i32::from(q[2])).abs() > threshold
        })
        .count()
}

#[test]
fn p6_replay_theater_bar_and_clean_video_gpu() {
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

    // Position a scenic 3/4 replay broadcast camera showing the car on stage with clean sky & road.
    let start = scene.start_pose;
    let right = start.forward.cross(Vec3::Y).normalize_or(Vec3::X);
    let eye = start.position + start.forward * 6.5 + right * 4.8 + Vec3::Y * 2.1;
    let target = start.position + Vec3::Y * 0.85;
    let camera = Camera::look_at(eye, target, 46.0);

    // 1. Baseline frame with NO HUD (`set_hud(None)`).
    renderer.set_hud(None);
    let no_hud_rgba = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render baseline");
    assert_eq!(renderer.last_hud_quad_count(), 0);

    // 2. Full Replay Theater bar + Digidash at 1280x720 (save PNG for visual inspection).
    let hud_theater = make_replay_theater_hud(HudDashMode::Digidash, false, false, false);
    renderer.set_hud(Some(hud_theater));
    let theater_rgba = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render theater bar");
    assert!(
        renderer.last_hud_quad_count() > 80,
        "expected rich Replay Theater + Digidash quads, got {}",
        renderer.last_hud_quad_count()
    );
    save_png(
        renders_dir().join("p6_replay_theater_1280.png"),
        1280,
        720,
        &theater_rgba,
    )
    .expect("save p6_replay_theater_1280.png");

    // Verify bottom-left Replay Theater region (`x=18..908, y=624..704`) clearly modified pixels
    // and includes crisp bright text/amber/cyan accents.
    let mut bar_diff = 0usize;
    let mut bar_bright_accent = 0usize;
    for y in 624..704usize {
        for x in 18..908usize {
            let o = (y * 1280 + x) * 4;
            let dr = (i32::from(theater_rgba[o]) - i32::from(no_hud_rgba[o])).abs();
            let dg = (i32::from(theater_rgba[o + 1]) - i32::from(no_hud_rgba[o + 1])).abs();
            let db = (i32::from(theater_rgba[o + 2]) - i32::from(no_hud_rgba[o + 2])).abs();
            if dr > 8 || dg > 8 || db > 8 {
                bar_diff += 1;
            }
            if theater_rgba[o] > 180 || theater_rgba[o + 1] > 180 || theater_rgba[o + 2] > 180 {
                bar_bright_accent += 1;
            }
        }
    }
    assert!(bar_diff > 25_000, "Replay Theater bar diff too small: {bar_diff}");
    assert!(
        bar_bright_accent > 1_200,
        "Replay Theater bar missing bright accents/text: {bar_bright_accent}"
    );

    // 3. Clean-Video mode (`clean_video = true, show_restore_pill = false`) MUST emit 0 HUD quads
    //    and match `set_hud(None)` pixel-identically!
    let clean_hidden = make_replay_theater_hud(HudDashMode::Digidash, true, false, true);
    renderer.set_hud(Some(clean_hidden));
    let clean_hidden_rgba = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render clean hidden");
    assert_eq!(
        renderer.last_hud_quad_count(),
        0,
        "Clean-Video hidden must emit 0 HUD quads"
    );
    assert_eq!(
        count_diff_pixels(&clean_hidden_rgba, &no_hud_rgba, 0),
        0,
        "Clean-Video hidden frame must be pixel-identical to set_hud(None)"
    );

    // 4. Clean-Video reveal (`show_restore_pill = true`): emits ONLY the compact bottom-right pill,
    //    leaving the top 85% and left 75% of the frame pixel-identical to `set_hud(None)`.
    let clean_revealed = make_replay_theater_hud(HudDashMode::Digidash, true, true, true);
    assert_eq!(
        replay_theater_hit_test((1280, 720), (1210.0, 692.0), clean_revealed.replay_theater.as_ref().unwrap()),
        Some(ReplayTheaterHit::ToggleCleanVideo)
    );
    renderer.set_hud(Some(clean_revealed));
    let clean_revealed_rgba = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render clean revealed");
    assert!(
        renderer.last_hud_quad_count() > 4 && renderer.last_hud_quad_count() < 40,
        "Clean-Video restore pill quad count out of range: {}",
        renderer.last_hud_quad_count()
    );
    let mut top_left_diff = 0usize;
    let mut bottom_right_diff = 0usize;
    for y in 0..720usize {
        for x in 0..1280usize {
            let o = (y * 1280 + x) * 4;
            let diff = (i32::from(clean_revealed_rgba[o]) - i32::from(no_hud_rgba[o])).abs()
                + (i32::from(clean_revealed_rgba[o + 1]) - i32::from(no_hud_rgba[o + 1])).abs()
                + (i32::from(clean_revealed_rgba[o + 2]) - i32::from(no_hud_rgba[o + 2])).abs();
            if diff > 0 {
                if x >= 1000 && y >= 640 {
                    bottom_right_diff += 1;
                } else {
                    top_left_diff += 1;
                }
            }
        }
    }
    assert_eq!(top_left_diff, 0, "Clean-Video reveal leaked outside bottom-right pill");
    assert!(
        bottom_right_diff > 500,
        "Clean-Video restore pill did not draw enough pixels ({bottom_right_diff})"
    );

    // 5. `HudDashMode::Off` + `REPLAY PAUSED` banner coexistence (`s5b_l9` contract).
    let paused_off = make_replay_theater_hud(HudDashMode::Off, false, false, true);
    renderer.set_hud(Some(paused_off));
    let _paused_rgba = renderer
        .render_to_rgba8(1280, 720, &camera)
        .expect("render paused dash-off");
    assert!(
        renderer.last_hud_quad_count() > 20,
        "Dash-Off + REPLAY PAUSED must keep banner + centered Replay Theater bar visible"
    );
}

#[test]
fn p6_replay_theater_director_markers_and_clean_video_zero_quads() {
    use rbr_render::{ReplayKeyframeMarker, SceneData};

    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let camera = Camera::look_at(Vec3::new(0.0, 2.0, -5.0), Vec3::new(0.0, 1.5, 5.0), 60.0);

    let mut hud_base = make_replay_theater_hud(HudDashMode::Digidash, false, false, false);
    if let Some(rt) = hud_base.replay_theater.as_mut() {
        rt.cameras.push(ReplayCameraPill {
            label: "DIRECTOR".to_string(),
        });
        rt.active_camera = 8;
        rt.tv_zone_label = None;
    }
    renderer.set_hud(Some(hud_base.clone()));
    let img_no_kf = renderer.render_to_rgba8(1280, 720, &camera).expect("no kf");

    let mut hud_dir = hud_base.clone();
    if let Some(rt) = hud_dir.replay_theater.as_mut() {
        rt.keyframe_markers = vec![
            ReplayKeyframeMarker { frac_01: 0.15, active: false, track_car: true },
            ReplayKeyframeMarker { frac_01: 0.44, active: true, track_car: true },
            ReplayKeyframeMarker { frac_01: 0.78, active: false, track_car: false },
        ];
        rt.director_badge = Some("DIR 3 KF | TRK | DOF 40%".to_string());
    }
    renderer.set_hud(Some(hud_dir.clone()));
    let img_with_kf = renderer.render_to_rgba8(1280, 720, &camera).expect("with kf");
    assert!(
        count_diff_pixels(&img_no_kf, &img_with_kf, 8) > 180,
        "Director diamond keyframe markers + badge must draw visibly on Replay Theater bar"
    );

    // 9 camera pills (`0..=8`) hit-test cleanly across 360p..4K.
    let rt_dir = hud_dir.replay_theater.as_ref().unwrap();
    for (w, h) in [(640u32, 360u32), (1280, 720), (1920, 1080), (3840, 2160)] {
        let mut saw_cam = false;
        for y in (h * 7 / 10..h).step_by(4) {
            for x in (0..w).step_by(8) {
                if matches!(
                    replay_theater_hit_test((w, h), (x as f32, y as f32), rt_dir),
                    Some(ReplayTheaterHit::Camera(8) | ReplayTheaterHit::CycleCamera)
                ) {
                    saw_cam = true;
                    break;
                }
            }
            if saw_cam {
                break;
            }
        }
        assert!(saw_cam, "DIRECTOR camera pill/cycle must be hit-testable at {w}x{h}");
    }

    // Clean-Video (`[U]`) MUST still emit exact 0 HUD quads even with populated Director markers & badge!
    let mut hud_clean = hud_dir;
    if let Some(rt) = hud_clean.replay_theater.as_mut() {
        rt.clean_video = true;
        rt.show_restore_pill = false;
    }
    renderer.set_hud(Some(hud_clean));
    let _ = renderer.render_to_rgba8(1280, 720, &camera).expect("clean dir");
    assert_eq!(
        renderer.last_hud_quad_count(),
        0,
        "Clean-Video must emit exact 0 HUD quads even when Director markers & badge are populated"
    );
}
