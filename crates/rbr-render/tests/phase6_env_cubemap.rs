//! Phase 6 Cockpit & Replay Polish (Slice 4) verification suite:
//! Dynamic time-sliced `128 × 128` LDR 6-face × 5-mip car environment cubemap
//! (`HedgeHog3D.dll!0x10047c70..0x1006a2a0`): orientation/handedness across all 6 faces,
//! roughness-mapped mipmap smoothness, mud/scrape/glass Fresnel interaction, quantized
//! weather/night/teleport re-priming, `reload_scene` 0-pipeline / 0-diff parity, and NaN safety.

use std::path::PathBuf;

use glam::{Mat4, Vec3};
use rbr_formats::ini::{TrackWeatherPreset, WeatherPresetKind};
use rbr_render::scene::{CAR_WEAR_FLAG_MUD, CAR_WEAR_FLAG_SCRAPE, LodClass, TextureAsset};
use rbr_render::{
    BtbShaderMode, Camera, CarLoadOptions, CarViewScope, DrawSurface, GpuVertex, RenderLayer,
    Renderer, RendererConfig, SceneData, TyreKind, load_car_into_scene,
};

fn game_root() -> Option<PathBuf> {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    p.is_dir().then_some(p)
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
        layer: RenderLayer::Cutout,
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
        car_view_scope: CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
    }
}

fn push_emissive_wall(scene: &mut SceneData, corners: [Vec3; 4], color: [f32; 3], tex0: usize) {
    let (vbase, ibase) = push_quad(scene, corners, Vec3::Y, [color[0], color[1], color[2], 1.0]);
    let mut d = make_draw(vbase, ibase, 6);
    d.tex0 = tex0;
    d.lit = false;
    d.emissive_boost = 2.0;
    scene.draws.push(d);
}

fn avg_center_rgb(rgba: &[u8], w: u32, h: u32, half_box: u32) -> [f32; 3] {
    let cx = w / 2;
    let cy = h / 2;
    let mut sum = [0.0f64; 3];
    let mut count = 0u64;
    for y in cy.saturating_sub(half_box)..=(cy + half_box).min(h - 1) {
        for x in cx.saturating_sub(half_box)..=(cx + half_box).min(w - 1) {
            let idx = ((y * w + x) * 4) as usize;
            sum[0] += f64::from(rgba[idx]);
            sum[1] += f64::from(rgba[idx + 1]);
            sum[2] += f64::from(rgba[idx + 2]);
            count += 1;
        }
    }
    let inv = 1.0 / count.max(1) as f64;
    [
        (sum[0] * inv) as f32,
        (sum[1] * inv) as f32,
        (sum[2] * inv) as f32,
    ]
}

fn push_reflective_box(scene: &mut SceneData, center: Vec3, half: f32, shininess: f32) {
    let faces: [([Vec3; 4], Vec3); 6] = [
        // +X
        (
            [
                center + Vec3::new(half, -half, -half),
                center + Vec3::new(half, half, -half),
                center + Vec3::new(half, half, half),
                center + Vec3::new(half, -half, half),
            ],
            Vec3::X,
        ),
        // -X
        (
            [
                center + Vec3::new(-half, -half, half),
                center + Vec3::new(-half, half, half),
                center + Vec3::new(-half, half, -half),
                center + Vec3::new(-half, -half, -half),
            ],
            Vec3::NEG_X,
        ),
        // +Y
        (
            [
                center + Vec3::new(-half, half, -half),
                center + Vec3::new(-half, half, half),
                center + Vec3::new(half, half, half),
                center + Vec3::new(half, half, -half),
            ],
            Vec3::Y,
        ),
        // -Y
        (
            [
                center + Vec3::new(-half, -half, half),
                center + Vec3::new(-half, -half, -half),
                center + Vec3::new(half, -half, -half),
                center + Vec3::new(half, -half, half),
            ],
            Vec3::NEG_Y,
        ),
        // +Z
        (
            [
                center + Vec3::new(-half, -half, half),
                center + Vec3::new(half, -half, half),
                center + Vec3::new(half, half, half),
                center + Vec3::new(-half, half, half),
            ],
            Vec3::Z,
        ),
        // -Z
        (
            [
                center + Vec3::new(half, -half, -half),
                center + Vec3::new(-half, -half, -half),
                center + Vec3::new(-half, half, -half),
                center + Vec3::new(half, half, -half),
            ],
            Vec3::NEG_Z,
        ),
    ];
    for (corners, n) in faces {
        let (vbase, ibase) = push_quad(scene, corners, n, [1.0; 4]);
        let mut d = make_draw(vbase, ibase, 6);
        d.lit = true;
        d.base_color = [0.005, 0.005, 0.005, 1.0];
        d.shininess = shininess;
        d.transform_slot = 1;
        d.is_player_car = true;
        scene.draws.push(d);
    }
}

#[test]
fn p6_env_cubemap_orientation_and_handedness_synthetic() {
    let mut scene = SceneData::new();
    scene.car_is_dynamic = true;
    scene.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    scene.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    scene.atmosphere.sun_intensity = 0.0;
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 1000.0;

    let probe = Vec3::new(0.0, 0.95, 0.0);
    let dist = 20.0;
    let span = 22.0;

    // 6 distinct colored landmarks around the probe:
    // +X = Red, -X = Green, +Y = Blue, -Y = Yellow, +Z = Cyan, -Z = Magenta
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(dist, -span, -span),
            probe + Vec3::new(dist, span, -span),
            probe + Vec3::new(dist, span, span),
            probe + Vec3::new(dist, -span, span),
        ],
        [1.0, 0.0, 0.0],
        0,
    );
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-dist, -span, span),
            probe + Vec3::new(-dist, span, span),
            probe + Vec3::new(-dist, span, -span),
            probe + Vec3::new(-dist, -span, -span),
        ],
        [0.0, 1.0, 0.0],
        0,
    );
    // Split +Y ceiling in Z so we also prove +Y `up = -Z` (`tc = +rz`) handedness with zero flip:
    // +Y center band = Blue; +Y far +Z strip (`z > 10`) = White; +Y far -Z strip (`z < -10`) = Red.
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-span, dist, -span),
            probe + Vec3::new(-span, dist, span),
            probe + Vec3::new(span, dist, span),
            probe + Vec3::new(span, dist, -span),
        ],
        [0.0, 0.0, 1.0],
        0,
    );
    // +Y/+Z quadrant strip (`z ∈ [9, 22]`) = Pure Green override to test +Y `tc` sign
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-span, dist - 0.1, 9.0),
            probe + Vec3::new(-span, dist - 0.1, span),
            probe + Vec3::new(span, dist - 0.1, span),
            probe + Vec3::new(span, dist - 0.1, 9.0),
        ],
        [0.0, 1.0, 0.0],
        0,
    );
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-span, -dist, span),
            probe + Vec3::new(-span, -dist, -span),
            probe + Vec3::new(span, -dist, -span),
            probe + Vec3::new(span, -dist, span),
        ],
        [1.0, 1.0, 0.0],
        0,
    );
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-span, -span, dist),
            probe + Vec3::new(span, -span, dist),
            probe + Vec3::new(span, span, dist),
            probe + Vec3::new(-span, span, dist),
        ],
        [0.0, 1.0, 1.0],
        0,
    );
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(span, -span, -dist),
            probe + Vec3::new(-span, -span, -dist),
            probe + Vec3::new(-span, span, -dist),
            probe + Vec3::new(span, span, -dist),
        ],
        [1.0, 0.0, 1.0],
        0,
    );

    push_reflective_box(&mut scene, probe, 0.65, 104.0);

    let cfg = RendererConfig {
        msaa_samples: 1,
        ..RendererConfig::default()
    };
    let mut renderer = Renderer::new_headless_with_config(&scene, cfg).expect("renderer");
    renderer.set_shadows_enabled(false);
    renderer.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);

    let w = 96;
    let h = 96;

    // 1. Face-center reflections on all 6 faces (+X, -X, +Y, -Y, +Z, -Z):
    let cases: [(&str, Vec3, Vec3, Vec3, [bool; 3]); 6] = [
        (
            "+X (Red)",
            probe + Vec3::new(2.2, 0.0, 0.0),
            probe + Vec3::new(0.65, 0.0, 0.0),
            Vec3::Y,
            [true, false, false],
        ),
        (
            "-X (Green)",
            probe + Vec3::new(-2.2, 0.0, 0.0),
            probe + Vec3::new(-0.65, 0.0, 0.0),
            Vec3::Y,
            [false, true, false],
        ),
        (
            "+Y (Blue)",
            probe + Vec3::new(0.0, 2.2, 0.05),
            probe + Vec3::new(0.0, 0.65, 0.0),
            Vec3::Z,
            [false, false, true],
        ),
        (
            "-Y (Yellow)",
            probe + Vec3::new(0.0, -2.2, 0.05),
            probe + Vec3::new(0.0, -0.65, 0.0),
            Vec3::Z,
            [true, true, false],
        ),
        (
            "+Z (Cyan)",
            probe + Vec3::new(0.0, 0.0, 2.2),
            probe + Vec3::new(0.0, 0.0, 0.65),
            Vec3::Y,
            [false, true, true],
        ),
        (
            "-Z (Magenta)",
            probe + Vec3::new(0.0, 0.0, -2.2),
            probe + Vec3::new(0.0, 0.0, -0.65),
            Vec3::Y,
            [true, false, true],
        ),
    ];

    for (idx, (label, eye, target, up, want_hi)) in cases.iter().enumerate() {
        let cam = Camera::look_at_with_up(*eye, *target, *up, 42.0);
        let rgba = renderer.render_to_rgba8(w, h, &cam).expect("render face");
        let stats = renderer.last_frame_stats();
        if idx == 0 {
            assert_eq!(
                stats.env_cube_faces_updated, 6,
                "first frame must prime all 6 cubemap faces"
            );
        } else {
            assert_eq!(
                stats.env_cube_faces_updated, 1,
                "steady frames must amortize to 1 cubemap face/frame"
            );
        }
        let rgb = avg_center_rgb(&rgba, w, h, 4);
        for c in 0..3 {
            if want_hi[c] {
                // On a faithful 8-bit LDR cubemap (clamped at 1.0), head-on glass Fresnel
                // (`f0 = 0.055`) yields `sRGB(0.055) ≈ 67` vs dark channels `< 22` (>30:1 ratio).
                assert!(
                    rgb[c] > 55.0,
                    "{label}: expected bright channel {c} (>55), got rgb={rgb:?}"
                );
            } else {
                assert!(
                    rgb[c] < 22.0,
                    "{label}: expected dark channel {c} (<22), got rgb={rgb:?}"
                );
            }
        }
    }

    // 2. Grazing cross-face handedness check on +X face:
    // Eye at (+1.65, 0.95, -2.0) looking at (+0.65, 0.95, 0.0) reflects toward (+1, 0, +2) -> +Z (Cyan)!
    let cam_to_pos_z = Camera::look_at(
        probe + Vec3::new(1.65, 0.0, -2.0),
        probe + Vec3::new(0.65, 0.0, 0.0),
        36.0,
    );
    let rgba_pos_z = renderer.render_to_rgba8(w, h, &cam_to_pos_z).expect("grazing +Z");
    let rgb_pos_z = avg_center_rgb(&rgba_pos_z, w, h, 3);
    assert!(
        rgb_pos_z[1] > 65.0 && rgb_pos_z[2] > 65.0 && rgb_pos_z[0] < 35.0,
        "grazing +X reflection toward +Z must sample Cyan (+Z), got {rgb_pos_z:?}"
    );

    // 3. +Y face `up = -Z` (`tc = +rz`) handedness check:
    // Eye at (0, 0.95 + 1.85, -0.95) looking at top face center (0, 0.95 + 0.65, 0) gives
    // v = normalize(0, 1.2, -0.95) -> refl = normalize(0, 1.2, +0.95), hitting +Y at z = +20 * (0.95/1.2) = +15.8 -> Green strip!
    let cam_top_pos_z = Camera::look_at(
        probe + Vec3::new(0.0, 1.85, -0.95),
        probe + Vec3::new(0.0, 0.65, 0.0),
        34.0,
    );
    let rgba_top = renderer.render_to_rgba8(w, h, &cam_top_pos_z).expect("top +Z strip");
    let rgb_top = avg_center_rgb(&rgba_top, w, h, 3);
    assert!(
        rgb_top[1] > 55.0 && rgb_top[1] > rgb_top[2] + 35.0,
        "+Y face +Z strip reflection must be Green (verifying +Y up=-Z handedness), got {rgb_top:?}"
    );
}

fn build_curved_patch_scene(shininess: f32) -> SceneData {
    let mut scene = SceneData::new();
    scene.car_is_dynamic = true;
    scene.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    scene.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    scene.atmosphere.sun_intensity = 0.0;
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 1000.0;

    // 64×64 high-frequency 16×16 checkerboard texture (4px cells -> sharp in mip 0, smoothly blurred in mip 1..4).
    let mut checker = vec![0u8; 64 * 64 * 4];
    for y in 0..64 {
        for x in 0..64 {
            let white = ((x / 4) + (y / 4)) % 2 == 0;
            let v = if white { 255u8 } else { 0u8 };
            let i = (y * 64 + x) * 4;
            checker[i] = v;
            checker[i + 1] = v;
            checker[i + 2] = v;
            checker[i + 3] = 255;
        }
    }
    let checker_tex = scene.textures.len();
    scene.textures.push(TextureAsset::Rgba8 {
        name: "checker_env".to_string(),
        width: 64,
        height: 64,
        data: checker,
    });

    let probe = Vec3::new(0.0, 0.95, 0.0);
    // Wall at +Z spanning full 90° frustum.
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-16.0, -16.0, 14.0),
            probe + Vec3::new(16.0, -16.0, 14.0),
            probe + Vec3::new(16.0, 16.0, 14.0),
            probe + Vec3::new(-16.0, 16.0, 14.0),
        ],
        [1.0, 1.0, 1.0],
        checker_tex,
    );

    // Gently curved reflective panel centered at `probe` whose outward normal sweeps ±18° around +Z.
    let grid = 16usize;
    let vbase = scene.vertices.len() as u32;
    let ibase = scene.indices.len() as u32;
    for iy in 0..=grid {
        let ty = iy as f32 / grid as f32 * 2.0 - 1.0;
        for ix in 0..=grid {
            let tx = ix as f32 / grid as f32 * 2.0 - 1.0;
            let pos = probe + Vec3::new(tx * 0.85, ty * 0.85, 0.0);
            let n = Vec3::new(tx * 0.32, ty * 0.32, 1.0).normalize();
            scene.vertices.push(GpuVertex {
                position: pos.to_array(),
                normal: n.to_array(),
                color: [1.0; 4],
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
                uv2: [0.5, 0.5],
                uv3: [0.5, 0.5],
                weights: [0.0; 2],
            });
        }
    }
    let stride = (grid + 1) as u32;
    for iy in 0..grid as u32 {
        for ix in 0..grid as u32 {
            let i00 = iy * stride + ix;
            let i10 = i00 + 1;
            let i01 = i00 + stride;
            let i11 = i01 + 1;
            scene.indices.extend_from_slice(&[i00, i10, i11, i00, i11, i01]);
        }
    }
    let mut d = make_draw(vbase, ibase, (grid * grid * 6) as u32);
    d.lit = true;
    d.base_color = [0.005, 0.005, 0.005, 1.0];
    d.shininess = shininess;
    d.transform_slot = 1;
    d.is_player_car = true;
    scene.draws.push(d);
    scene
}

fn luma_stddev_center(rgba: &[u8], w: u32, h: u32, half_box: u32) -> f64 {
    let cx = w / 2;
    let cy = h / 2;
    let mut vals = Vec::new();
    for y in cy.saturating_sub(half_box)..=(cy + half_box).min(h - 1) {
        for x in cx.saturating_sub(half_box)..=(cx + half_box).min(w - 1) {
            let idx = ((y * w + x) * 4) as usize;
            let l = 0.299 * f64::from(rgba[idx])
                + 0.587 * f64::from(rgba[idx + 1])
                + 0.114 * f64::from(rgba[idx + 2]);
            vals.push(l);
        }
    }
    let mean = vals.iter().sum::<f64>() / vals.len().max(1) as f64;
    let var = vals.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / vals.len().max(1) as f64;
    var.sqrt()
}

#[test]
fn p6_env_cubemap_mipmap_roughness_smoothness() {
    let probe = Vec3::new(0.0, 0.95, 0.0);
    let cam = Camera::look_at(probe + Vec3::new(0.0, 0.0, 2.2), probe, 42.0);
    let cfg = RendererConfig {
        msaa_samples: 1,
        ..RendererConfig::default()
    };

    let measure = |shininess: f32| -> f64 {
        let scene = build_curved_patch_scene(shininess);
        let mut r = Renderer::new_headless_with_config(&scene, cfg).expect("renderer");
        r.set_shadows_enabled(false);
        r.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
        let rgba = r.render_to_rgba8(160, 160, &cam).expect("render patch");
        luma_stddev_center(&rgba, 160, 160, 42)
    };

    let std_glass = measure(104.0);
    let std_paint = measure(68.0);
    let std_matte = measure(18.0);
    assert!(
        std_glass > std_paint + 3.0 && std_paint > std_matte + 1.5,
        "roughness-mapped cubemap mip variance must decrease strictly with roughness: glass(104)={std_glass:.2}, paint(68)={std_paint:.2}, matte(18)={std_matte:.2}"
    );
}

#[test]
fn p6_env_cubemap_mud_scrape_glass_and_weather_night_reprime() {
    // 1. Mud damping, matte scrape suppression, and CarGlass grazing Fresnel opacity boost.
    let mut scene = SceneData::new();
    scene.car_is_dynamic = true;
    scene.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    scene.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    scene.atmosphere.sun_intensity = 0.0;
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 1000.0;

    let probe = Vec3::new(0.0, 0.95, 0.0);
    // Bright pure-blue emissive wall at +Z so clearcoat reflections stand out strongly against dark paint/mud.
    push_emissive_wall(
        &mut scene,
        [
            probe + Vec3::new(-20.0, -20.0, 16.0),
            probe + Vec3::new(20.0, -20.0, 16.0),
            probe + Vec3::new(20.0, 20.0, 16.0),
            probe + Vec3::new(-20.0, 20.0, 16.0),
        ],
        [0.0, 0.25, 1.0],
        0,
    );

    // Full-alpha mud mask texture (tex1) and matte gray scrape texture (tex2).
    let mud_tex = scene.textures.len();
    scene.textures.push(TextureAsset::Rgba8 {
        name: "mud_mask".to_string(),
        width: 1,
        height: 1,
        data: vec![255, 255, 255, 255],
    });
    let scrape_tex = scene.textures.len();
    scene.textures.push(TextureAsset::Rgba8 {
        name: "scrape_primer".to_string(),
        width: 1,
        height: 1,
        data: vec![64, 64, 64, 255],
    });

    // Left painted panel (no scrape, uv3.x = 0.0), right scraped panel (uv3.x = 1.0).
    let make_panel = |scene: &mut SceneData, x_min: f32, x_max: f32, scrape_u: f32| {
        let vbase = scene.vertices.len() as u32;
        let ibase = scene.indices.len() as u32;
        let corners = [
            probe + Vec3::new(x_min, -0.7, 0.0),
            probe + Vec3::new(x_max, -0.7, 0.0),
            probe + Vec3::new(x_max, 0.7, 0.0),
            probe + Vec3::new(x_min, 0.7, 0.0),
        ];
        for p in corners {
            scene.vertices.push(GpuVertex {
                position: p.to_array(),
                normal: Vec3::Z.to_array(),
                color: [1.0; 4],
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
                uv2: [0.5, 0.5],
                uv3: [scrape_u, 0.0],
                weights: [0.0; 2],
            });
        }
        scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
        let mut d = make_draw(vbase, ibase, 6);
        d.lit = true;
        d.base_color = [0.01, 0.01, 0.01, 1.0];
        d.shininess = 68.0;
        d.tex1 = Some(mud_tex);
        d.tex2 = Some(scrape_tex);
        d.car_wear_flags = CAR_WEAR_FLAG_MUD | CAR_WEAR_FLAG_SCRAPE;
        d.transform_slot = 1;
        d.is_player_car = true;
        scene.draws.push(d);
    };
    make_panel(&mut scene, -0.9, -0.05, 0.0);
    make_panel(&mut scene, 0.05, 0.9, 1.0);

    let cfg = RendererConfig {
        msaa_samples: 1,
        ..RendererConfig::default()
    };
    let mut r = Renderer::new_headless_with_config(&scene, cfg).expect("wear renderer");
    r.set_shadows_enabled(false);
    r.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let cam = Camera::look_at(probe + Vec3::new(0.0, 0.0, 2.4), probe, 45.0);

    r.set_car_wear(0.0, [0.05, 0.04, 0.02], [0.0; 4]);
    let clean = r.render_to_rgba8(128, 128, &cam).expect("clean");
    // Camera at +Z looking -Z in LH space has +X on screen-left (x=38) and -X on screen-right (x=90).
    let clean_unscraped = clean[((64 * 128 + 90) * 4 + 2) as usize]; // -X unscraped painted panel
    let clean_scraped = clean[((64 * 128 + 38) * 4 + 2) as usize]; // +X scraped bare-primer panel

    r.set_car_wear(0.9, [0.05, 0.04, 0.02], [0.0; 4]);
    let muddy = r.render_to_rgba8(128, 128, &cam).expect("muddy");
    let muddy_unscraped = muddy[((64 * 128 + 90) * 4 + 2) as usize];

    assert!(
        clean_unscraped > muddy_unscraped + 20,
        "mud_amount=0.9 must strongly damp bright cubemap clearcoat reflection (clean_b={clean_unscraped}, muddy_b={muddy_unscraped})"
    );
    assert!(
        clean_unscraped > clean_scraped + 20,
        "per-vertex scrape must suppress cubemap reflection on bare primer (clean_b={clean_unscraped}, scraped_b={clean_scraped})"
    );

    // 2. Transparent glass (`shininess = 104`, `alpha = 0.25`) grazing Fresnel reflection & opacity boost.
    let mut glass_scene = SceneData::new();
    glass_scene.car_is_dynamic = true;
    glass_scene.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    glass_scene.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    glass_scene.atmosphere.sun_intensity = 0.0;
    glass_scene.atmosphere.fog_start = 500.0;
    glass_scene.atmosphere.fog_end = 1000.0;
    // Bright red backdrop behind the glass (`-Z`) AND bright blue reflective environment in front (`+Z`, `+X`, `-X`).
    push_emissive_wall(
        &mut glass_scene,
        [
            probe + Vec3::new(-20.0, -20.0, -6.0),
            probe + Vec3::new(20.0, -20.0, -6.0),
            probe + Vec3::new(20.0, 20.0, -6.0),
            probe + Vec3::new(-20.0, 20.0, -6.0),
        ],
        [0.9, 0.0, 0.0],
        0,
    );
    push_emissive_wall(
        &mut glass_scene,
        [
            probe + Vec3::new(-24.0, -20.0, 14.0),
            probe + Vec3::new(24.0, -20.0, 14.0),
            probe + Vec3::new(24.0, 20.0, 14.0),
            probe + Vec3::new(-24.0, 20.0, 14.0),
        ],
        [0.0, 0.3, 1.0],
        0,
    );
    push_emissive_wall(
        &mut glass_scene,
        [
            probe + Vec3::new(14.0, -20.0, -24.0),
            probe + Vec3::new(14.0, 20.0, -24.0),
            probe + Vec3::new(14.0, 20.0, 24.0),
            probe + Vec3::new(14.0, -20.0, 24.0),
        ],
        [0.0, 0.3, 1.0],
        0,
    );
    let (gv, gi) = push_quad(
        &mut glass_scene,
        [
            probe + Vec3::new(-1.2, -1.2, 0.0),
            probe + Vec3::new(1.2, -1.2, 0.0),
            probe + Vec3::new(1.2, 1.2, 0.0),
            probe + Vec3::new(-1.2, 1.2, 0.0),
        ],
        Vec3::Z,
        [1.0; 4],
    );
    let mut gd = make_draw(gv, gi, 6);
    gd.layer = RenderLayer::Transparent;
    gd.lit = true;
    gd.base_color = [0.02, 0.02, 0.02, 0.25];
    gd.shininess = 104.0;
    gd.transform_slot = 1;
    gd.is_player_car = true;
    glass_scene.draws.push(gd);

    let mut gr = Renderer::new_headless_with_config(&glass_scene, cfg).expect("glass renderer");
    gr.set_shadows_enabled(false);
    gr.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let head_on = gr
        .render_to_rgba8(
            96,
            96,
            &Camera::look_at(probe + Vec3::new(0.0, 0.0, 2.2), probe, 40.0),
        )
        .expect("glass head on");
    let grazing = gr
        .render_to_rgba8(
            96,
            96,
            &Camera::look_at(probe + Vec3::new(-2.0, 0.0, 0.45), probe, 40.0),
        )
        .expect("glass grazing");
    let rgb_head = avg_center_rgb(&head_on, 96, 96, 3);
    let rgb_graz = avg_center_rgb(&grazing, 96, 96, 3);
    assert!(
        rgb_graz[2] > rgb_head[2] + 35.0 && rgb_graz[0] < rgb_head[0] - 20.0,
        "CarGlass grazing Fresnel must both brighten blue cubemap reflection and boost opacity against red backdrop: head={rgb_head:?}, grazing={rgb_graz:?}"
    );

    // 3. Scheduler invariants: quantized night/weather toggle re-primes 6 faces ONCE,
    // repeated identical `set_night_dusk` stays at 1 face/frame, and >12 m teleport re-primes 6 faces.
    let mut sched_r = Renderer::new_headless_with_config(&scene, cfg).expect("sched renderer");
    sched_r.set_shadows_enabled(false);
    sched_r.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("prime");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 6);

    // Repeated identical `set_night_dusk(0.0)` must NOT falsely trigger a 6-face re-prime.
    sched_r.set_night_dusk(0.0);
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("steady 1");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 1);

    // Transition to night -> immediate 6-face re-prime, then 1 face/frame on repeated night calls.
    sched_r.set_night_dusk(0.95);
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("night prime");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 6);
    sched_r.set_night_dusk(0.95);
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("night steady");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 1);

    // Weather preset transition -> immediate 6-face re-prime, then 1 face/frame.
    sched_r.set_weather_preset(&TrackWeatherPreset::default_for(
        WeatherPresetKind::Overcast,
        0.0,
    ));
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("weather prime");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 6);
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("weather steady");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 1);

    // +50 m teleport -> immediate 6-face re-prime, then 1 face/frame.
    sched_r.set_vehicle_pose(
        Mat4::from_translation(Vec3::new(50.0, 0.0, 0.0)),
        [0.0; 4],
        [0.0; 4],
        [0.0; 4],
    );
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("teleport prime");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 6);
    let _ = sched_r.render_to_rgba8(64, 64, &cam).expect("teleport steady");
    assert_eq!(sched_r.last_frame_stats().env_cube_faces_updated, 1);
}

#[test]
fn p6_env_cubemap_reload_zero_rebuild_bit_exact_and_nan_safety() {
    // 1. Reload parity + 0 pipeline rebuilds (using shipped XSARA when present, else synthetic box).
    let mut scene = SceneData::new();
    let cam = if let Some(root) = game_root().filter(|r| r.join("Cars/XSARA/XSARA.sgc").is_file()) {
        let mut opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
        opts.tyre = TyreKind::Gravel;
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut scene).expect("load XSARA");
        Camera::look_at(Vec3::new(2.2, 1.5, -3.9), Vec3::new(0.0, 0.75, 0.0), 46.0)
    } else {
        scene.car_is_dynamic = true;
        push_reflective_box(&mut scene, Vec3::new(0.0, 0.95, 0.0), 0.75, 68.0);
        Camera::look_at(Vec3::new(2.2, 1.5, -3.2), Vec3::new(0.0, 0.95, 0.0), 46.0)
    };

    let mut r = Renderer::new_headless_with_config(&scene, RendererConfig::default())
        .expect("msaa4 renderer");
    let base_pipes = r.pipelines_compiled();
    let first = r.render_to_rgba8(192, 128, &cam).expect("first");
    assert_eq!(r.last_frame_stats().env_cube_faces_updated, 6);

    // Advance round-robin state, teleport, switch night, then reload_scene.
    for _ in 0..3 {
        let _ = r.render_to_rgba8(192, 128, &cam).expect("advance");
        assert_eq!(r.last_frame_stats().env_cube_faces_updated, 1);
    }
    r.set_night_dusk(0.85);
    r.set_vehicle_pose(
        Mat4::from_translation(Vec3::new(40.0, 0.0, 0.0)),
        [0.0; 4],
        [0.0; 4],
        [0.0; 4],
    );
    let _ = r.render_to_rgba8(192, 128, &cam).expect("mutated");

    r.reload_scene(&scene);
    assert_eq!(
        r.pipelines_compiled(),
        base_pipes,
        "reload_scene must compile 0 extra pipelines"
    );
    assert_eq!(r.pipelines_reused(), base_pipes);
    let reloaded = r.render_to_rgba8(192, 128, &cam).expect("reloaded");
    assert_eq!(
        r.last_frame_stats().env_cube_faces_updated,
        6,
        "reload_scene must re-prime all 6 cubemap faces"
    );
    assert_eq!(
        first, reloaded,
        "reload_scene must produce bit-exact 0-diff cubemap parity vs fresh Renderer"
    );

    // 2. Zero-normal, interpolated opposing-normal, and grazing/antisolar NaN safety stress.
    let mut stress = SceneData::new();
    stress.car_is_dynamic = true;
    let probe = Vec3::new(0.0, 0.95, 0.0);
    // Degenerate zero-normal quad + opposing-normal quad whose center interpolates to (0, 0, 0)!
    let vbase = stress.vertices.len() as u32;
    let ibase = stress.indices.len() as u32;
    let corners = [
        probe + Vec3::new(-1.0, -1.0, 0.0),
        probe + Vec3::new(1.0, -1.0, 0.0),
        probe + Vec3::new(1.0, 1.0, 0.0),
        probe + Vec3::new(-1.0, 1.0, 0.0),
    ];
    let bad_normals = [
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, 0.0],
    ];
    for (p, n) in corners.iter().zip(bad_normals) {
        stress.vertices.push(GpuVertex {
            position: p.to_array(),
            normal: n,
            color: [1.0; 4],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [0.5, 0.5],
            uv3: [0.0, 0.0],
            weights: [0.0; 2],
        });
    }
    stress.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    let mut d = make_draw(vbase, ibase, 6);
    d.lit = true;
    d.shininess = 104.0;
    d.base_color = [0.6, 0.6, 0.6, 1.0];
    d.transform_slot = 1;
    d.is_player_car = true;
    stress.draws.push(d);

    let mut sr = Renderer::new_headless_with_config(&stress, RendererConfig::default())
        .expect("stress renderer");
    sr.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let grazing_cam = Camera::look_at(probe + Vec3::new(0.0, 0.001, 2.0), probe, 45.0);
    let out = sr
        .render_to_rgba8(128, 128, &grazing_cam)
        .expect("nan stress render");
    let lit_pixels = out
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|px| px[0] > 5 || px[1] > 5 || px[2] > 5)
        .count();
    assert!(
        lit_pixels > 10_000,
        "degenerate zero/opposing normals must render finite non-black pixels via safe normalize guard (lit={lit_pixels})"
    );
}
