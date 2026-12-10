//! Phase 6 Track 1 async stage/car loading verification tests:
//! 1. Granular monotonic progress callbacks and immediate cooperative cancellation (`RenderError::Cancelled`)
//!    across classic `.lbs`, BTB/RX (`RX_CONTENT/Tracks/...`), and car `.sgc` loaders.
//! 2. Full-screen GPU `LoadingOverlayState` visual regression renders (`1280×720`, `640×360`,
//!    `2560×1440` HiDPI), verifying the 3D fast-path skip (`main_draws_submitted == 0`), animated
//!    progress bar fill growth, and `[ESC] CANCEL` pill toggle.

use std::path::PathBuf;
use std::sync::atomic::AtomicBool;

use rbr_render::{
    Camera, CarLoadOptions, LoadingOverlayState, RenderError, Renderer, RendererConfig, SceneData,
    StageLoadOptions, load_car_into_scene_with_progress, load_stage_with_progress, save_png,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn crop_avg_rgb(rgba: &[u8], w: u32, x0: u32, y0: u32, x1: u32, y1: u32) -> [f64; 3] {
    let mut sum = [0.0f64; 3];
    let mut n = 0usize;
    for y in y0..y1 {
        for x in x0..x1 {
            let o = ((y * w + x) * 4) as usize;
            sum[0] += f64::from(rgba[o]);
            sum[1] += f64::from(rgba[o + 1]);
            sum[2] += f64::from(rgba[o + 2]);
            n += 1;
        }
    }
    let inv = 1.0 / n.max(1) as f64;
    [sum[0] * inv, sum[1] * inv, sum[2] * inv]
}

#[test]
fn p6_loader_progress_callbacks_and_cooperative_cancellation() {
    let root = game_root_dir();
    if !root.join("Maps/track-41_O.lbs").is_file() {
        return;
    }

    // 1. Classic `.lbs` stage progress callbacks + cancellation.
    let opts = StageLoadOptions::new("Maps/track-41_O");
    let mut classic_events: Vec<(f32, String)> = Vec::new();
    let cancel_false = AtomicBool::new(false);
    let mut scene = load_stage_with_progress(
        &root,
        &opts,
        &mut |p, msg| classic_events.push((p, msg.to_string())),
        Some(&cancel_false),
    )
    .expect("load classic stage with progress");
    assert!(
        classic_events.len() >= 5,
        "expected granular classic stage progress callbacks, got {}",
        classic_events.len()
    );
    let mut prev = 0.0f32;
    for (p, msg) in &classic_events {
        assert!(
            p.is_finite() && *p >= prev - 1e-4 && *p <= 1.0,
            "non-monotonic classic progress: {p} after {prev}"
        );
        assert!(!msg.trim().is_empty());
        prev = *p;
    }

    let cancel_true = AtomicBool::new(true);
    let cancelled = load_stage_with_progress(&root, &opts, &mut |_, _| {}, Some(&cancel_true));
    assert!(
        matches!(cancelled, Err(RenderError::Cancelled)),
        "pre-set cancel flag must return RenderError::Cancelled for classic stage"
    );

    // 2. Car `.sgc` loader progress callbacks + cancellation.
    let cars_dir = root.join("Cars");
    if let Ok(entries) = std::fs::read_dir(&cars_dir)
        && let Some(sgc_rel) = entries.flatten().find_map(|e| {
            let dir = e.path();
            if !dir.is_dir() {
                return None;
            }
            let name = dir.file_name()?.to_str()?;
            let sgc = dir.join(format!("{name}.sgc"));
            sgc.is_file().then(|| format!("Cars/{name}/{name}.sgc"))
        })
    {
        let car_opts = CarLoadOptions::new(&sgc_rel);
        let mut car_events: Vec<(f32, String)> = Vec::new();
        load_car_into_scene_with_progress(
            &root,
            &car_opts,
            &mut scene,
            &mut |p, msg| car_events.push((p, msg.to_string())),
            Some(&cancel_false),
        )
        .expect("load car with progress");
        assert!(
            car_events.len() >= 3,
            "expected granular car progress callbacks, got {}",
            car_events.len()
        );
        let car_cancelled = load_car_into_scene_with_progress(
            &root,
            &car_opts,
            &mut SceneData::new(),
            &mut |_, _| {},
            Some(&cancel_true),
        );
        assert!(
            matches!(car_cancelled, Err(RenderError::Cancelled)),
            "pre-set cancel flag must return RenderError::Cancelled for car loader"
        );
    }

    // 3. BTB/RX stage progress callbacks + cancellation (when Bareyo is present).
    if root.join("RX_CONTENT/Tracks/Bareyo").is_dir() {
        let btb_opts = StageLoadOptions::new("RX_CONTENT/Tracks/Bareyo");
        let mut btb_events: Vec<(f32, String)> = Vec::new();
        let _btb_scene = load_stage_with_progress(
            &root,
            &btb_opts,
            &mut |p, msg| btb_events.push((p, msg.to_string())),
            Some(&cancel_false),
        )
        .expect("load BTB stage with progress");
        assert!(
            btb_events.len() >= 10,
            "expected granular BTB object progress callbacks, got {}",
            btb_events.len()
        );
        let btb_cancelled =
            load_stage_with_progress(&root, &btb_opts, &mut |_, _| {}, Some(&cancel_true));
        assert!(
            matches!(btb_cancelled, Err(RenderError::Cancelled)),
            "pre-set cancel flag must return RenderError::Cancelled for BTB stage"
        );
    }
}

#[test]
fn p6_loading_overlay_gpu_visual_regression_and_fast_path() {
    let mut scene = SceneData::new();
    let root = game_root_dir();
    if root.join("Generic").is_dir() {
        scene.game_root = Some(root);
    }
    let mut renderer = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 1,
            ..RendererConfig::default()
        },
    )
    .expect("create headless renderer");

    let cam = Camera::look_at(
        glam::Vec3::new(0.0, 2.0, 5.0),
        glam::Vec3::new(0.0, 1.5, 0.0),
        70.0,
    );
    let out_dir = renders_dir();

    // 1. Mid-load 20% vs 85% progress bar fill verification at 1280×720.
    let mut state = LoadingOverlayState {
        mode_label: "RALLY CHAMPIONSHIP".to_string(),
        stage_name: "BARUM RALLY ZLÍN — PINDULA".to_string(),
        car_name: "ŠKODA FABIA RS RALLY2".to_string(),
        condition_label: "TARMAC  |  DRY  |  9.4 KM".to_string(),
        phase_label: "LOADING STAGE TEXTURES (24/112)".to_string(),
        progress_01: 0.20,
        elapsed_s: 0.8,
        cancellable: true,
        tip_text: "PRESS [C] TO CYCLE CHASE, BONNET, BUMPER, COCKPIT & TRACKSIDE TV CAMERAS"
            .to_string(),
    };
    renderer.set_loading(Some(state.clone()));
    let img_20 = renderer.render_to_rgba8(1280, 720, &cam).expect("render 20%");
    assert_eq!(
        renderer.last_frame_stats().main_draws_submitted,
        0,
        "loading screen fast-path must skip 3D scene draws"
    );
    assert!(
        renderer.last_hud_quad_count() > 40,
        "loading overlay must emit SDF card & progress bar quads"
    );

    state.progress_01 = 0.64;
    state.elapsed_s = 1.7;
    state.phase_label = "LOADING STAGE TEXTURES (72/112)".to_string();
    renderer.set_loading(Some(state.clone()));
    let img_64 = renderer.render_to_rgba8(1280, 720, &cam).expect("render 64%");
    let _ = save_png(out_dir.join("p6_t1_loading_64pct_1280.png"), 1280, 720, &img_64);

    // At 1280×720 (`s = 1.0`), card `cx = 260, cy = 218`, bar `x = 286..994, y = 382..400`.
    // Compare midpoint `[560..720, 386..396]`: dark track at 20%, bright amber fill at 64%.
    let bar_mid_20 = crop_avg_rgb(&img_20, 1280, 560, 386, 720, 396);
    let bar_mid_64 = crop_avg_rgb(&img_64, 1280, 560, 386, 720, 396);
    assert!(
        bar_mid_64[0] > bar_mid_20[0] + 100.0 && bar_mid_64[1] > bar_mid_20[1] + 50.0,
        "progress bar midpoint must fill warm amber between 20% ({bar_mid_20:?}) and 64% ({bar_mid_64:?})"
    );

    // 2. 95% finalizing state (`cancellable = false` hides `[ESC] CANCEL` crimson pill).
    state.progress_01 = 0.95;
    state.elapsed_s = 2.4;
    state.cancellable = false;
    state.phase_label = "FINALIZING GPU SCENE & AUDIO...".to_string();
    renderer.set_loading(Some(state.clone()));
    let img_95 = renderer.render_to_rgba8(1280, 720, &cam).expect("render 95%");
    let _ = save_png(out_dir.join("p6_t1_loading_95pct_1280.png"), 1280, 720, &img_95);

    // Bottom-right cancel pill region (`880..994, 461..483`): crimson outline when cancellable,
    // dark card interior when non-cancellable.
    let cancel_on = crop_avg_rgb(&img_64, 1280, 885, 462, 992, 482);
    let cancel_off = crop_avg_rgb(&img_95, 1280, 885, 462, 992, 482);
    assert!(
        cancel_on[0] > cancel_off[0] + 20.0,
        "cancellable=true must render [ESC] CANCEL pill (on={cancel_on:?}, off={cancel_off:?})"
    );

    // 3. Small 640×360 viewport & HiDPI 2560×1440 visual regression renders.
    state.progress_01 = 0.72;
    state.cancellable = true;
    state.phase_label = "LOADING BTB OBJECTS (218/310)".to_string();
    renderer.set_loading(Some(state));
    let img_640 = renderer.render_to_rgba8(640, 360, &cam).expect("render 640x360");
    let _ = save_png(out_dir.join("p6_t1_loading_small_640.png"), 640, 360, &img_640);

    let img_2560 = renderer
        .render_to_rgba8(2560, 1440, &cam)
        .expect("render 2560x1440");
    let _ = save_png(
        out_dir.join("p6_t1_loading_hidpi_2560.png"),
        2560,
        1440,
        &img_2560,
    );
}

#[test]
fn tier2a_retail_splash_dat_loading_backdrop_uploads_and_renders() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    if !root.join("Textures/splash.dat").is_file() {
        return;
    }
    let splash = rbr_formats::splash::load_retail_loading_splash_rgba(&root, Some(41), None)
        .expect("decode Harwood Forest LOAD_23.dds splash");
    assert_eq!(splash.load_id, 23);
    assert_eq!((splash.width, splash.height), (1024, 1024));

    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::from_preset(rbr_render::CameraPreset::Chase, scene.start_pose);

    let state = LoadingOverlayState {
        mode_label: "SINGLE STAGE".to_string(),
        stage_name: "HARWOOD FOREST".to_string(),
        car_name: "SUBARU IMPREZA 03".to_string(),
        condition_label: "GRAVEL | DRY".to_string(),
        phase_label: "LOADING STAGE GEOMETRY".to_string(),
        progress_01: 0.45,
        elapsed_s: 0.8,
        cancellable: true,
        tip_text: "RETAIL SPLASH TEST".to_string(),
    };

    assert!(!renderer.has_loading_splash());
    renderer.set_loading(Some(state.clone()));
    let img_plain = renderer.render_to_rgba8(1280, 720, &cam).expect("render plain");

    renderer.set_loading_splash(Some((&splash.rgba, splash.width, splash.height)));
    assert!(renderer.has_loading_splash());
    let img_splash = renderer.render_to_rgba8(1280, 720, &cam).expect("render splash");

    // Upper center (300..980, 40..340) is dark flat background without splash, rich image with splash.
    let mut diff_px = 0usize;
    for y in 40u32..340 {
        for x in 300u32..980 {
            let o = ((y * 1280 + x) * 4) as usize;
            if img_splash[o].abs_diff(img_plain[o]) > 14
                || img_splash[o + 1].abs_diff(img_plain[o + 1]) > 14
                || img_splash[o + 2].abs_diff(img_plain[o + 2]) > 14
            {
                diff_px += 1;
            }
        }
    }
    assert!(
        diff_px > 50_000,
        "retail splash.dat texture must visibly paint the loading screen backdrop (diff_px={diff_px})"
    );

    // Clearing splash cleanly returns to the non-splash fallback.
    renderer.set_loading_splash(None);
    assert!(!renderer.has_loading_splash());
    let img_cleared = renderer.render_to_rgba8(1280, 720, &cam).expect("render cleared");
    assert_eq!(img_cleared, img_plain, "clearing splash must match plain loading overlay exactly");
}
