//! Phase 6 Track 1 Subsystem 1 verification suite:
//! 4× MSAA, `Rgba16Float` HDR render targets, Jimenez dual-filter multipass bloom,
//! GT-Filmic (Uchimura) tone mapping, and post-tonemap HUD/mirror crispness.

use std::path::PathBuf;

use glam::{Mat4, Vec3};
use rbr_formats::ini::{CarLightFlareDef, CarLightKind, TrackWeatherPreset, WeatherPresetKind};
use rbr_render::btb_loader::load_btb_stage;
use rbr_render::scene::LodClass;
use rbr_render::{
    Atmosphere, BtbShaderMode, Camera, CameraPreset, CarLoadOptions, DrawSurface, GpuVertex,
    MenuFocusPane, MenuOverlayState, MenuTab, RenderLayer, Renderer, RendererConfig, SceneData,
    StageLoadOptions, VehicleLightState, load_car_into_scene, load_stage, save_png,
};

fn game_root() -> Option<PathBuf> {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    p.is_dir().then_some(p)
}

fn out_renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn push_quad(
    scene: &mut SceneData,
    corners: [Vec3; 4],
    normal: Vec3,
    color: [f32; 4],
) -> (u32, u32) {
    let vbase = scene.vertices.len() as u32;
    let ibase = scene.indices.len() as u32;
    let uvs = [[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
    for (p, uv) in corners.iter().zip(uvs) {
        scene.vertices.push(GpuVertex {
            position: p.to_array(),
            normal: normal.to_array(),
            color,
            uv0: uv,
            uv1: uv,
            uv2: uv,
            uv3: uv,
            weights: [0.0; 2],
        });
    }
    scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    (vbase, ibase)
}

fn make_draw(vbase: u32, ibase: u32, index_count: u32) -> DrawSurface {
    DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::splat(f32::INFINITY),
        bounds_max: Vec3::splat(f32::NEG_INFINITY),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: vbase,
        first_index: ibase,
        index_count,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [1.0, 1.0, 1.0],
        alpha_cutout: false,
        alpha_ref: 0.0,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [1.0, 1.0, 1.0, 1.0],
        shininess: 32.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_rearview_mirror: false,
        is_player_car: false,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: 0,
        car_view_scope: rbr_render::CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        lamp_role: None,
        car_plastic_opacity: false,
    }
}

fn pixel_luma(rgba: &[u8], idx: usize) -> f32 {
    let o = idx * 4;
    0.2126 * f32::from(rgba[o]) + 0.7152 * f32::from(rgba[o + 1]) + 0.0722 * f32::from(rgba[o + 2])
}

fn count_diff_pixels(a: &[u8], b: &[u8], tol: u8) -> usize {
    a.as_chunks::<4>()
        .0
        .iter()
        .zip(b.as_chunks::<4>().0.iter())
        .filter(|(pa, pb)| {
            pa[0].abs_diff(pb[0]) > tol
                || pa[1].abs_diff(pb[1]) > tol
                || pa[2].abs_diff(pb[2]) > tol
        })
        .count()
}

#[test]
fn p6_msaa_4x_smooths_diagonal_edges_over_1x() {
    let mut scene = SceneData::new();
    // Dark night sky backdrop so the bright white diagonal triangle has razor-sharp contrast.
    scene.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
    scene.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
    scene.atmosphere.night_dusk_factor = 1.0;

    // Bright self-lit white diagonal triangle spanning across the viewport.
    let vbase = scene.vertices.len() as u32;
    let ibase = scene.indices.len() as u32;
    let pts = [
        Vec3::new(-1.8, -1.2, 4.0),
        Vec3::new(1.7, -0.3, 4.0),
        Vec3::new(-0.4, 1.6, 4.0),
    ];
    for p in pts {
        scene.vertices.push(GpuVertex {
            position: p.to_array(),
            normal: [0.0, 0.0, -1.0],
            color: [1.0, 1.0, 1.0, 1.0],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [0.5, 0.5],
            uv3: [0.5, 0.5],
            weights: [0.0; 2],
        });
    }
    scene.indices.extend_from_slice(&[0, 1, 2]);
    let mut d = make_draw(vbase, ibase, 3);
    d.layer = RenderLayer::Cutout; // CullMode::None so winding never culls
    d.emissive_boost = 0.9; // self-lit bright white below bloom threshold
    scene.draws.push(d);

    let cam = Camera::look_at(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 4.0), 60.0);

    let mut r1 = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 1,
            bloom_enabled: false,
            ..RendererConfig::default()
        },
    )
    .expect("1x renderer");
    let mut r4 = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 4,
            bloom_enabled: false,
            ..RendererConfig::default()
        },
    )
    .expect("4x renderer");

    assert_eq!(r1.msaa_samples(), 1);
    if r4.msaa_samples() < 4 {
        // Adapter doesn't support 4x MSAA on Rgba16Float+Depth32Float; graceful fallback verified.
        return;
    }

    let img1 = r1.render_to_rgba8(128, 128, &cam).expect("render 1x");
    let img4 = r4.render_to_rgba8(128, 128, &cam).expect("render 4x");

    let mid_1 = (0..128 * 128)
        .filter(|&i| {
            let l = pixel_luma(&img1, i);
            l > 20.0 && l < 210.0
        })
        .count();
    let mid_4 = (0..128 * 128)
        .filter(|&i| {
            let l = pixel_luma(&img4, i);
            l > 20.0 && l < 210.0
        })
        .count();

    assert!(
        mid_4 >= 60 && mid_4 > mid_1 * 3,
        "4x MSAA must produce smooth anti-aliased intermediate pixels along diagonal triangle edges (mid_1={mid_1}, mid_4={mid_4})"
    );
}

#[test]
fn p6_hdr_headroom_and_night_brake_flare_bloom_halo() {
    let cam = Camera::look_at(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 5.0), 50.0);

    // 1. Prove Rgba16Float HDR headroom: emissive 3.5 maps significantly brighter than 1.2 under
    //    GT-Filmic tone mapping (whereas an 8-bit UNORM target clamps both identically at 1.0).
    let render_emissive = |boost: f32| -> f32 {
        let mut scene = SceneData::new();
        scene.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
        scene.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
        scene.atmosphere.night_dusk_factor = 1.0;
        let (vb, ib) = push_quad(
            &mut scene,
            [
                Vec3::new(-1.0, -1.0, 5.0),
                Vec3::new(1.0, -1.0, 5.0),
                Vec3::new(1.0, 1.0, 5.0),
                Vec3::new(-1.0, 1.0, 5.0),
            ],
            Vec3::NEG_Z,
            [1.0, 1.0, 1.0, 1.0],
        );
        let mut d = make_draw(vb, ib, 6);
        d.layer = RenderLayer::Cutout;
        d.emissive_boost = boost;
        scene.draws.push(d);
        let mut r = Renderer::new_headless_with_config(
            &scene,
            RendererConfig {
                msaa_samples: 4,
                bloom_enabled: false,
                ..RendererConfig::default()
            },
        )
        .expect("hdr renderer");
        let rgba = r.render_to_rgba8(64, 64, &cam).expect("render emissive");
        pixel_luma(&rgba, 32 * 64 + 32)
    };
    let luma_1_2 = render_emissive(1.2);
    let luma_3_5 = render_emissive(3.5);
    assert!(
        luma_3_5 > luma_1_2 + 8.0,
        "HDR pipeline must preserve headroom above 1.0 (luma_1_2={luma_1_2:.1}, luma_3_5={luma_3_5:.1})"
    );

    // 2. Night red brake flare produces a soft crimson bloom halo strictly outside the flare quad.
    let mut flare_scene = SceneData::new();
    flare_scene.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
    flare_scene.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
    flare_scene.atmosphere.night_dusk_factor = 1.0;
    flare_scene.car_light_flares.push(CarLightFlareDef {
        id: 0,
        kind: CarLightKind::Brake,
        pos: [0.0, 0.0, 5.0],
        normal: [0.0, 0.0, -1.0],
        size: 0.24,
        color_rgb: [1.0, 0.12, 0.04],
        car_part: "e_light_brake".to_string(),
    });
    flare_scene.car_initial_body_matrix = Mat4::IDENTITY;

    let mut r = Renderer::new_headless_with_config(
        &flare_scene,
        RendererConfig {
            msaa_samples: 4,
            bloom_enabled: false,
            ..RendererConfig::default()
        },
    )
    .expect("flare renderer");
    r.set_vehicle_lights(VehicleLightState {
        headlights: false,
        brake: true,
        reverse: false,
    });
    r.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let w = 256u32;
    let h = 256u32;
    let off = r.render_to_rgba8(w, h, &cam).expect("bloom off");
    r.set_bloom_enabled(true);
    let on = r.render_to_rgba8(w, h, &cam).expect("bloom on");

    // Sample annular ring strictly outside the flare billboard disc (~13 px radius -> 16..34 px).
    let cx = (w / 2) as f32;
    let cy = (h / 2) as f32;
    let mut sum_r_off = 0.0f64;
    let mut sum_b_off = 0.0f64;
    let mut sum_r_on = 0.0f64;
    let mut sum_b_on = 0.0f64;
    let mut ring_n = 0usize;
    for y in 0..h {
        for x in 0..w {
            let dx = x as f32 - cx;
            let dy = y as f32 - cy;
            let dist = (dx * dx + dy * dy).sqrt();
            if (16.0..=34.0).contains(&dist) {
                let o = ((y * w + x) * 4) as usize;
                sum_r_off += f64::from(off[o]);
                sum_b_off += f64::from(off[o + 2]);
                sum_r_on += f64::from(on[o]);
                sum_b_on += f64::from(on[o + 2]);
                ring_n += 1;
            }
        }
    }
    let delta_r = (sum_r_on - sum_r_off) / ring_n as f64;
    let delta_b = (sum_b_on - sum_b_off) / ring_n as f64;
    assert!(
        delta_r > 10.0 && delta_r > delta_b * 4.0,
        "Night red brake flare must cast crimson bloom halo outside billboard radius (delta_r={delta_r:.2}, delta_b={delta_b:.2})"
    );
}

#[test]
fn p6_day_snow_zero_bloom_and_tiny_target_guard() {
    let mut scene = SceneData::new();
    scene.atmosphere = Atmosphere::default();
    scene.atmosphere.night_dusk_factor = 0.0;
    scene.atmosphere.overcast_factor = 0.85; // overcast snow day
    let (vb, ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-4.0, -4.0, 3.0),
            Vec3::new(4.0, -4.0, 3.0),
            Vec3::new(4.0, 4.0, 3.0),
            Vec3::new(-4.0, 4.0, 3.0),
        ],
        Vec3::NEG_Z,
        [0.92, 0.94, 0.96, 1.0],
    );
    let mut d = make_draw(vb, ib, 6);
    d.layer = RenderLayer::Cutout;
    scene.draws.push(d);

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0), 60.0);
    let mut r = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 4,
            bloom_enabled: false,
            ..RendererConfig::default()
        },
    )
    .expect("snow renderer");
    let off = r.render_to_rgba8(128, 128, &cam).expect("day snow bloom off");
    r.set_bloom_enabled(true);
    let on = r.render_to_rgba8(128, 128, &cam).expect("day snow bloom on");

    let diff = count_diff_pixels(&off, &on, 2);
    assert_eq!(
        diff, 0,
        "Bright daytime snow (<= 1.0 linear) must produce zero bloom blow-out (diff_px={diff})"
    );

    // Tiny target guard: 2x2 and 3x3 viewports must skip bloom pyramid cleanly without panic/error.
    assert_eq!(r.render_to_rgba8(2, 2, &cam).expect("2x2").len(), 2 * 2 * 4);
    assert_eq!(r.render_to_rgba8(3, 3, &cam).expect("3x3").len(), 3 * 3 * 4);
    assert_eq!(r.render_to_rgba8(1, 1, &cam).expect("1x1").len(), 4);
}

#[test]
fn p6_hud_stays_crisp_post_tonemap_unaffected_by_hdr_bloom() {
    let mut scene = SceneData::new();
    scene.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
    scene.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
    scene.atmosphere.night_dusk_factor = 0.94;
    scene.car_light_flares.push(CarLightFlareDef {
        id: 0,
        kind: CarLightKind::Headlight,
        pos: [0.0, 0.0, 4.0],
        normal: [0.0, 0.0, -1.0],
        size: 0.45,
        color_rgb: [1.0, 0.95, 0.8],
        car_part: "e_light_front_lf".to_string(),
    });
    scene.car_initial_body_matrix = Mat4::IDENTITY;

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 55.0);
    let mut r = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 4,
            bloom_enabled: true,
            ..RendererConfig::default()
        },
    )
    .expect("hud isolation renderer");
    r.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    r.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);

    let menu = MenuOverlayState {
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
        status_message: Some("POST-TONEMAP HUD TEST".to_string()),
        hovered_tab: None,
        hovered_row: None,
        panel: None,
        stage_minimap: None,
        car_preview: None,
    };
    r.set_menu(Some(menu));

    let rgba_bloom = r.render_to_rgba8(640, 360, &cam).expect("hud with bloom");
    r.set_bloom_enabled(false);
    let rgba_no_bloom = r.render_to_rgba8(640, 360, &cam).expect("hud no bloom");

    // Verify bright white glyphs remain crisp on the menu header/footer and identical under bloom
    // across the opaque center panel region (post-tonemap HUD is never blurred by HDR bloom).
    let mut crisp_white_px = 0usize;
    for y in 10..60 {
        for x in 20..300 {
            let o = ((y * 640 + x) * 4) as usize;
            if rgba_bloom[o] >= 220 && rgba_bloom[o + 1] >= 220 && rgba_bloom[o + 2] >= 220 {
                crisp_white_px += 1;
            }
        }
    }
    assert!(
        crisp_white_px > 50,
        "Post-tonemap HUD text must stay crisp bright white (crisp_white_px={crisp_white_px})"
    );
    // In the bottom footer bar (opaque menu backdrop), bloom must not bleed onto text pixels.
    let mut footer_diffs = 0usize;
    for y in 335..355 {
        for x in 20..620 {
            let o = ((y * 640 + x) * 4) as usize;
            if rgba_bloom[o].abs_diff(rgba_no_bloom[o]) > 4
                || rgba_bloom[o + 1].abs_diff(rgba_no_bloom[o + 1]) > 4
                || rgba_bloom[o + 2].abs_diff(rgba_no_bloom[o + 2]) > 4
            {
                footer_diffs += 1;
            }
        }
    }
    assert_eq!(
        footer_diffs, 0,
        "Opaque post-tonemap HUD footer must not be shifted by HDR bloom (footer_diffs={footer_diffs})"
    );
}

#[test]
fn p6_real_stage_day_wet_night_btb_renders() {
    let Some(root) = game_root() else {
        return;
    };
    let out_dir = out_renders_dir();

    // 1. Classic daytime snow stage (`Maps/track-10_O`, Arctic snow) — verify clean sky/snow exposure.
    if root.join("Maps/track-10_O.lbs").is_file() {
        let mut opts = StageLoadOptions::new("Maps/track-10_O");
        opts.condition = "dry".to_string();
        let mut scene = load_stage(&root, &opts).expect("load track-10_O snow");
        let mut copts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
        copts.tyre = rbr_render::TyreKind::Snow;
        let _ = load_car_into_scene(&root, &copts, &mut scene);
        let mut r = Renderer::new_headless(&scene).expect("track-10_O renderer");
        let cam = Camera::from_preset(CameraPreset::Chase, scene.start_pose);
        let rgba = r.render_to_rgba8(1280, 720, &cam).expect("render track-10_O");
        let _ = save_png(out_dir.join("p6_t1_day_snow.png"), 1280, 720, &rgba);
        let bright = (0..1280 * 720).filter(|&i| pixel_luma(&rgba, i) > 150.0).count();
        assert!(bright > 50_000, "Day snow stage should remain crisp & well-lit (bright={bright})");
    }

    // 2. Classic Loch Ard (`Maps/track-41_O`) — wet daylight AND night headlights+brakes (bloom off vs on).
    if root.join("Maps/track-41_O.lbs").is_file() {
        let mut opts = StageLoadOptions::new("Maps/track-41_O");
        opts.condition = "wet".to_string();
        let mut scene = load_stage(&root, &opts).expect("load track-41_O wet");
        let copts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
        let _ = load_car_into_scene(&root, &copts, &mut scene);
        let mut r = Renderer::new_headless(&scene).expect("track-41_O renderer");
        r.set_weather_preset(&TrackWeatherPreset::default_for(
            WeatherPresetKind::HeavyRain,
            1.0,
        ));
        r.set_vehicle_lights(VehicleLightState {
            headlights: true,
            brake: true,
            reverse: false,
        });
        let cam = Camera::from_preset(CameraPreset::Chase, scene.start_pose);
        let wet_rgba = r.render_to_rgba8(1280, 720, &cam).expect("render track-41_O wet");
        let _ = save_png(out_dir.join("p6_t1_wet_day.png"), 1280, 720, &wet_rgba);

        // Switch to night with headlights + brake lamps active and compare bloom off vs on.
        r.set_night_dusk(0.94);
        r.set_bloom_enabled(false);
        let night_off = r.render_to_rgba8(1280, 720, &cam).expect("render night bloom off");
        let _ = save_png(out_dir.join("p6_t1_night_nobloom.png"), 1280, 720, &night_off);
        r.set_bloom_enabled(true);
        let night_on = r.render_to_rgba8(1280, 720, &cam).expect("render night bloom on");
        let _ = save_png(out_dir.join("p6_t1_night_bloom.png"), 1280, 720, &night_on);

        let bloom_diffs = count_diff_pixels(&night_off, &night_on, 4);
        assert!(
            bloom_diffs > 1_000,
            "Night headlights + brake lamps must produce visible bloom glow (bloom_diffs={bloom_diffs})"
        );
    }

    // 3. BTB stage (`RX_CONTENT/Tracks/Bareyo`) with 4x MSAA + GT-Filmic + Bloom.
    let bareyo = root.join("RX_CONTENT/Tracks/Bareyo");
    if bareyo.join("driveline.ini").is_file() {
        let mut scene = load_btb_stage(&bareyo).expect("load Bareyo BTB");
        let copts = CarLoadOptions::new("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc");
        let _ = load_car_into_scene(&root, &copts, &mut scene);
        let mut r = Renderer::new_headless(&scene).expect("Bareyo renderer");
        let cam = Camera::from_preset(CameraPreset::Chase, scene.start_pose);
        let btb_rgba = r.render_to_rgba8(1280, 720, &cam).expect("render Bareyo BTB");
        let _ = save_png(out_dir.join("p6_t1_btb_bareyo.png"), 1280, 720, &btb_rgba);
        let non_black = (0..1280 * 720).filter(|&i| pixel_luma(&btb_rgba, i) > 8.0).count();
        assert!(non_black > 400_000, "BTB Bareyo must render cleanly (non_black={non_black})");
    }
}

#[test]
fn p6_director_dof_zero_delta_off_depth_selective_blur_on_and_reload_reset() {
    use rbr_render::DepthOfFieldParams;

    // Build a synthetic scene with a high-contrast 8×8 checkerboard texture on TWO planes:
    // - Left half at `z = 6.0 m` (in-focus foreground plane)
    // - Right half at `z = 40.0 m` (out-of-focus background plane)
    let mut scene = SceneData::new();
    let tex_w = 64u32;
    let mut checker = vec![0u8; (tex_w * tex_w * 4) as usize];
    for y in 0..tex_w {
        for x in 0..tex_w {
            let on = ((x / 4) + (y / 4)) % 2 == 0;
            let c = if on { 245u8 } else { 15u8 };
            let o = ((y * tex_w + x) * 4) as usize;
            checker[o..o + 4].copy_from_slice(&[c, c, c, 255]);
        }
    }
    let tex_idx = scene.push_texture(rbr_render::scene::TextureAsset::Rgba8 {
        name: "dof_checker".to_string(),
        width: tex_w,
        height: tex_w,
        data: checker,
    });

    let mut push_plane = |x0: f32, x1: f32, y0: f32, y1: f32, z: f32, uv_rep: f32| {
        let vb = scene.vertices.len() as u32;
        scene.vertices.extend_from_slice(&[
            GpuVertex { position: [x0, y0, z], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [0.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            GpuVertex { position: [x1, y0, z], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [uv_rep, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            GpuVertex { position: [x1, y1, z], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [uv_rep, uv_rep], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            GpuVertex { position: [x0, y1, z], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [0.0, uv_rep], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
        ]);
        let ib = scene.indices.len() as u32;
        // LH Y-up front-facing CW winding when viewed from origin toward `+Z`.
        scene.indices.extend_from_slice(&[0, 2, 1, 0, 3, 2]);
        let mut draw = make_draw(vb, ib, 6);
        draw.tex0 = tex_idx;
        draw.bounds_center = Vec3::new((x0 + x1) * 0.5, (y0 + y1) * 0.5, z);
        draw.bounds_min = Vec3::new(x0, y0, z - 0.1);
        draw.bounds_max = Vec3::new(x1, y1, z + 0.1);
        scene.draws.push(draw);
    };
    // Left half foreground at z = 6 m (`x ∈ [-4.5, -0.3]`), right half background at z = 40 m (`x ∈ [2.0, 32.0]`).
    push_plane(-4.5, -0.3, -2.6, 2.6, 6.0, 2.5);
    push_plane(2.0, 32.0, -18.0, 18.0, 40.0, 2.5);

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), 60.0);
    let region_edge_energy = |rgba: &[u8], w: u32, x0: u32, x1: u32, y0: u32, y1: u32| -> f64 {
        let mut sum = 0.0f64;
        let mut n = 0usize;
        for y in y0..y1 {
            for x in x0..x1 {
                let a = pixel_luma(rgba, (y * w + x) as usize) as f64;
                let b = pixel_luma(rgba, (y * w + x + 1) as usize) as f64;
                sum += (a - b).abs();
                n += 1;
            }
        }
        sum / n.max(1) as f64
    };

    for msaa in [1u32, 4u32] {
        let cfg = RendererConfig {
            msaa_samples: msaa,
            bloom_enabled: false,
            ..RendererConfig::default()
        };
        let mut r = Renderer::new_headless_with_config(&scene, cfg).expect("renderer");
        let base_pipes = r.pipelines_compiled();

        // 1. DOF OFF: bit-identical baseline & tiny target safety (`1×1`, `2×2`, `3×3`).
        let base = r.render_to_rgba8(320, 180, &cam).expect("dof off base");
        r.set_depth_of_field(DepthOfFieldParams {
            focus_dist_m: 6.0,
            strength: 0.0,
        });
        let off2 = r.render_to_rgba8(320, 180, &cam).expect("dof off explicit");
        assert_eq!(count_diff_pixels(&base, &off2, 0), 0, "DOF strength=0 must be bit-identical");

        // 2. DOF ON focused at 6.0 m: foreground stays sharp while z=40 m background blurs markedly.
        r.set_depth_of_field(DepthOfFieldParams {
            focus_dist_m: 6.0,
            strength: 0.85,
        });
        let dof_on = r.render_to_rgba8(320, 180, &cam).expect("dof on");
        let fg_base = region_edge_energy(&base, 320, 35, 130, 40, 140);
        let fg_dof = region_edge_energy(&dof_on, 320, 35, 130, 40, 140);
        let bg_base = region_edge_energy(&base, 320, 190, 285, 40, 140);
        let bg_dof = region_edge_energy(&dof_on, 320, 190, 285, 40, 140);
        assert!(
            fg_base > 10.0 && bg_base > 10.0,
            "msaa={msaa}: baseline checker planes must have strong contrast (fg={fg_base:.1}, bg={bg_base:.1})"
        );
        assert!(
            bg_dof < bg_base * 0.65,
            "msaa={msaa}: out-of-focus background edge energy must drop markedly (bg_base={bg_base:.2} -> bg_dof={bg_dof:.2})"
        );
        assert!(
            fg_dof > fg_base * 0.70,
            "msaa={msaa}: in-focus foreground plane must stay sharp (fg_base={fg_base:.2} -> fg_dof={fg_dof:.2})"
        );

        // Tiny target guard with DOF active must never panic or fail validation.
        for (tw, th) in [(1, 1), (2, 2), (3, 3)] {
            let tiny = r.render_to_rgba8(tw, th, &cam).expect("tiny dof target");
            assert_eq!(tiny.len(), (tw * th * 4) as usize);
        }

        // 3. Post-tonemap overlay (menu) stays unaffected when DOF is requested.
        let menu = MenuOverlayState {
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
            status_message: Some("HUD STAYS CRISP".to_string()),
            hovered_tab: None,
            hovered_row: None,
            panel: None,
            stage_minimap: None,
            car_preview: None,
        };
        r.set_menu(Some(menu));
        let menu_dof = r.render_to_rgba8(320, 180, &cam).expect("menu with dof");
        r.set_depth_of_field(DepthOfFieldParams::default());
        let menu_off = r.render_to_rgba8(320, 180, &cam).expect("menu without dof");
        assert_eq!(
            count_diff_pixels(&menu_dof, &menu_off, 0),
            0,
            "msaa={msaa}: overlay_active must suppress DOF cleanly"
        );
        r.set_menu(None);

        // 4. `reload_scene` resets `dof_params` to OFF and compiles `0` extra pipelines.
        r.set_depth_of_field(DepthOfFieldParams {
            focus_dist_m: 6.0,
            strength: 0.9,
        });
        r.reload_scene(&scene);
        assert_eq!(r.pipelines_compiled(), base_pipes, "reload_scene must compile 0 extra pipelines");
        assert!(!r.depth_of_field().is_active(), "reload_scene must reset DOF to OFF");
        let after_reload = r.render_to_rgba8(320, 180, &cam).expect("after reload");
        assert_eq!(
            count_diff_pixels(&base, &after_reload, 0),
            0,
            "msaa={msaa}: reloaded frame must match DOF-off baseline"
        );
    }
}
