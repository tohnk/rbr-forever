//! Phase 6 Track 2 Item B headless Metal GPU visual regression test:
//! Renders the Split-Wings In-Game Pacenote Editor overlay (`out/renders/p6_pacenote_editor_1280.png`)
//! over real shipped `Maps/track-41_O` + `Cars/XSARA/XSARA.sgc` geometry with shipped `HudIconAtlas`
//! corner/hazard icons, active modifier pills, `INTO`/`ONTO`/`AND` links, Inspector controls, and
//! `* UNSAVED` state — verifying BOTH strong wing/header rendering AND pixel-identical `0`-diff
//! center 3D road corridor clearance (even when `virtual_mirror_active: true`).

use std::path::PathBuf;

use glam::Vec3;
use rbr_render::{
    Camera, CarLoadOptions, HudDashMode, HudNoteDirection, HudNoteSeverity, HudPacenoteIcon,
    HudPacenoteLink, HudPacenoteModifiers, HudState, HudWarnings, MenuTone, PaceNoteEditorHit,
    PaceNoteEditorLabels, PaceNoteEditorOverlay, PaceNoteEditorRow, Renderer, StageLoadOptions,
    TyreKind, load_car_into_scene, load_stage, save_png,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn make_editor_hud() -> HudState {
    let rows = vec![
        PaceNoteEditorRow {
            note_index: 0,
            note_id: 5,
            distance_m: 185.0,
            delta_from_car_m: -95.0,
            short_code: "L6".to_string(),
            label: "LEFT 6".to_string(),
            severity: HudNoteSeverity::Fast,
            direction: HudNoteDirection::Left,
            icon: HudPacenoteIcon::Corner6Easy,
            modifiers: HudPacenoteModifiers::default(),
            no_link: false,
            next_link: None,
            next_gap_m: Some(80),
        },
        PaceNoteEditorRow {
            note_index: 1,
            note_id: 27,
            distance_m: 265.0,
            delta_from_car_m: -15.0,
            short_code: "BRDG".to_string(),
            label: "BRIDGE NARROWS".to_string(),
            severity: HudNoteSeverity::Hazard,
            direction: HudNoteDirection::Straight,
            icon: HudPacenoteIcon::Bridge,
            modifiers: HudPacenoteModifiers {
                narrows: true,
                ..HudPacenoteModifiers::default()
            },
            no_link: false,
            next_link: Some(HudPacenoteLink::Onto),
            next_gap_m: None,
        },
        PaceNoteEditorRow {
            note_index: 2,
            note_id: 8,
            distance_m: 298.0,
            delta_from_car_m: 18.0,
            short_code: "R4".to_string(),
            label: "RIGHT 4 LONG TIGHTENS DON'T CUT".to_string(),
            severity: HudNoteSeverity::Medium,
            direction: HudNoteDirection::Right,
            icon: HudPacenoteIcon::Corner4Medium,
            modifiers: HudPacenoteModifiers {
                long: true,
                tightens: true,
                dont_cut: true,
                ..HudPacenoteModifiers::default()
            },
            no_link: false,
            next_link: Some(HudPacenoteLink::Into),
            next_gap_m: None,
        },
        PaceNoteEditorRow {
            note_index: 3,
            note_id: 0,
            distance_m: 312.0,
            delta_from_car_m: 32.0,
            short_code: "L1".to_string(),
            label: "LEFT 1 (HAIRPIN) TIGHTENS BAD".to_string(),
            severity: HudNoteSeverity::HairpinOrTight,
            direction: HudNoteDirection::Left,
            icon: HudPacenoteIcon::Hairpin,
            modifiers: HudPacenoteModifiers {
                tightens_bad: true,
                ..HudPacenoteModifiers::default()
            },
            no_link: false,
            next_link: Some(HudPacenoteLink::And),
            next_gap_m: None,
        },
        PaceNoteEditorRow {
            note_index: 4,
            note_id: 17,
            distance_m: 336.0,
            delta_from_car_m: 56.0,
            short_code: "WATR".to_string(),
            label: "WATER SPLASH MAYBE".to_string(),
            severity: HudNoteSeverity::Hazard,
            direction: HudNoteDirection::Straight,
            icon: HudPacenoteIcon::WaterSplash,
            modifiers: HudPacenoteModifiers {
                maybe: true,
                ..HudPacenoteModifiers::default()
            },
            no_link: true,
            next_link: None,
            next_gap_m: None,
        },
        PaceNoteEditorRow {
            note_index: 5,
            note_id: 102,
            distance_m: 410.0,
            delta_from_car_m: 130.0,
            short_code: "L2".to_string(),
            label: "LEFT 2 CUT".to_string(),
            severity: HudNoteSeverity::HairpinOrTight,
            direction: HudNoteDirection::Left,
            icon: HudPacenoteIcon::Corner3Tight,
            modifiers: HudPacenoteModifiers {
                cut: true,
                ..HudPacenoteModifiers::default()
            },
            no_link: false,
            next_link: None,
            next_gap_m: Some(100),
        },
        PaceNoteEditorRow {
            note_index: 6,
            note_id: 20,
            distance_m: 512.0,
            delta_from_car_m: 232.0,
            short_code: "JUMP".to_string(),
            label: "JUMP!".to_string(),
            severity: HudNoteSeverity::Hazard,
            direction: HudNoteDirection::Straight,
            icon: HudPacenoteIcon::Crest,
            modifiers: HudPacenoteModifiers::default(),
            no_link: false,
            next_link: None,
            next_gap_m: None,
        },
    ];

    let editor = PaceNoteEditorOverlay {
        stage_name: "HARWOOD FOREST".to_string(),
        voice_label: "ENGLISH / STEVE | NUMERIC".to_string(),
        car_distance_m: 280.0,
        stage_length_m: 6100.0,
        rows,
        selected_row: 2,
        category_label: "CORNERS".to_string(),
        call_position_text: "9/24".to_string(),
        dirty: true,
        has_saved_override: true,
        confirm_reset: false,
        audio_muted: false,
        status_message: Some("MODIFIED RIGHT 4 @ 298M".to_string()),
        status_tone: MenuTone::Accent,
        hovered: Some(PaceNoteEditorHit::Audition),
        labels: PaceNoteEditorLabels::default(),
    };

    HudState {
        stage_name: "HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "00:24.18".to_string(),
        penalty_text: None,
        progress_01: 0.12,
        distance_remaining_m: 5820.0,
        distance_driven_m: 280.0,
        speed_kmh: 0.0,
        engine_rpm: 1100.0,
        redline_rpm: 7800.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.0,
        turbo_pressure_pa: None,
        engine_temp_c: 88.0,
        gear_label: "N".to_string(),
        auto_shift: true,
        throttle: 0.0,
        brake: 0.0,
        handbrake: 1.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "BONNET".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings::default(),
        // Intentionally enable virtual mirror to prove editor suppresses it so center road is 0-diff!
        virtual_mirror_active: true,
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pause_menu: None,
        stage_results: None,
        pacenote: None,
        banner: None,
        replay_theater: None,
        pacenote_editor: Some(editor),
        fidelity_mode: rbr_render::FidelityMode::AuthenticNgp75,
        experimental_als_enthalpy: false,
        practice_badge: rbr_render::HudPracticeBadge::default(),
        hud_config: rbr_render::HudCustomization::default(),
        telemetry_graph: None,
        countdown_overlay: None,
    }
}

fn count_region_diff(a: &[u8], b: &[u8], w: u32, rect: [u32; 4], threshold: i32) -> usize {
    let [x0, y0, x1, y1] = rect;
    let mut diffs = 0usize;
    for y in y0..y1 {
        for x in x0..x1 {
            let idx = ((y * w + x) * 4) as usize;
            if (i32::from(a[idx]) - i32::from(b[idx])).abs() > threshold
                || (i32::from(a[idx + 1]) - i32::from(b[idx + 1])).abs() > threshold
                || (i32::from(a[idx + 2]) - i32::from(b[idx + 2])).abs() > threshold
            {
                diffs += 1;
            }
        }
    }
    diffs
}

#[test]
fn p6_pacenote_editor_split_wings_and_zero_diff_center_corridor_gpu() {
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
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load XSARA");

    let mut renderer = Renderer::new_headless(&scene).expect("create headless Metal renderer");
    let sp = scene.start_pose;
    let cam = Camera::look_at(
        sp.position + Vec3::Y * 1.45 - sp.forward * 4.5,
        sp.position + sp.forward * 24.0 + Vec3::Y * 0.8,
        54.0,
    );

    // 1. Prime dynamic 6-face env cubemap & Metal 4× MSAA pipeline state, then capture the
    //    steady-state baseline 3D render with NO HUD and NO virtual mirror.
    renderer.set_rearview_mirror(true, false);
    renderer.set_hud(None);
    let _prime = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("prime renderer");
    let baseline = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render baseline");

    // 2. Pacenote Editor render WITH virtual mirror enabled (must be suppressed while editor open!).
    renderer.set_rearview_mirror(true, true);
    renderer.set_hud(Some(make_editor_hud()));
    let editor_img = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render pacenote editor");

    let out_dir = renders_dir();
    std::fs::create_dir_all(&out_dir).expect("create out/renders");
    let out_path = out_dir.join("p6_pacenote_editor_1280.png");
    save_png(&out_path, 1280, 720, &editor_img).expect("save p6_pacenote_editor_1280.png");

    // Assert top header, left wing, and right wing all rendered strongly.
    let hdr_diff = count_region_diff(&baseline, &editor_img, 1280, [16, 16, 1264, 50], 8);
    let left_diff = count_region_diff(&baseline, &editor_img, 1280, [16, 60, 352, 704], 8);
    let right_diff = count_region_diff(&baseline, &editor_img, 1280, [908, 60, 1264, 704], 8);
    assert!(hdr_diff > 10_000, "header strip diff too small: {hdr_diff}");
    assert!(left_diff > 80_000, "left wing diff too small: {left_diff}");
    assert!(right_diff > 80_000, "right wing diff too small: {right_diff}");

    // Assert the ENTIRE center 3D road corridor (`x=360..900, y=64..700`) is pixel-identical (`0` diff)
    // to baseline `set_hud(None)` — proving zero full-screen dimming, zero driving HUD bleed,
    // and complete Virtual Mirror suppression!
    let center_diff = count_region_diff(&baseline, &editor_img, 1280, [360, 64, 900, 700], 0);
    assert_eq!(
        center_diff, 0,
        "center 3D road corridor (360..900, 64..700) must have 0 diff pixels vs baseline, got {center_diff}"
    );
}
