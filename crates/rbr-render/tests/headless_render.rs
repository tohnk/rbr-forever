//! Headless GPU integration test verifying real RBR stage + car loading and rasterization.

use std::collections::HashSet;
use std::path::PathBuf;

use glam::Vec3;
use rbr_render::scene::{LodClass, TextureAsset};
use rbr_render::{
    BtbShaderMode, Camera, CameraPreset, CarLoadOptions, DrawSurface, EffectSurfaceKind, GpuVertex,
    RenderLayer, Renderer, SceneData, StageLoadOptions, TyreKind, WheelEffectInput,
    load_car_into_scene, load_stage,
};

fn game_root() -> Option<PathBuf> {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir
        .parent()?
        .parent()?
        .join("out")
        .join("rbr_game");
    root.is_dir().then_some(root)
}

#[test]
fn headless_renders_vanilla_stage_and_car_with_non_trivial_pixels() {
    let Some(root) = game_root() else {
        return;
    };

    let mut scene = load_stage(&root, &StageLoadOptions::new("Maps/track-10_O"))
        .expect("load vanilla track-10_O");
    assert_eq!(scene.stage_textures_resolved, scene.stage_textures_total);
    assert!(scene.stage_textures_total >= 40);

    let mut car_opts = CarLoadOptions::new("Cars/xsara/xsara.sgc");
    car_opts.tyre = TyreKind::Snow;
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load xsara car");
    assert_eq!(scene.car_textures_resolved, scene.car_textures_total);
    assert!(scene.car_textures_total >= 15);

    let mut renderer = Renderer::new_headless(&scene).expect("create headless wgpu renderer");
    let cam = Camera::from_preset(CameraPreset::Start, scene.start_pose);
    let rgba = renderer
        .render_to_rgba8(320, 180, &cam)
        .expect("render offscreen frame");
    assert_eq!(rgba.len(), 320 * 180 * 4);

    // Ensure the rendered frame is neither blank nor flat sky: verify strong luminance & RGB diversity.
    let mut distinct_quantized: HashSet<[u8; 3]> = HashSet::new();
    let mut non_zero_pixels = 0usize;
    for px in rgba.as_chunks::<4>().0 {
        if px[0] > 0 || px[1] > 0 || px[2] > 0 {
            non_zero_pixels += 1;
        }
        distinct_quantized.insert([px[0] >> 3, px[1] >> 3, px[2] >> 3]);
    }
    assert!(
        non_zero_pixels > (320 * 180) / 2,
        "frame mostly black: {non_zero_pixels} non-zero pixels"
    );
    assert!(
        distinct_quantized.len() > 80,
        "frame too uniform (only {} quantized colors — geometry likely missing)",
        distinct_quantized.len()
    );
}

#[test]
fn shaders_ini_resolves_c2_s1600_and_all_rsf_cars_textures() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. Citroen C2 S1600 omits embedded .dds material chunks from C2s1600.sgc and defines
    //    its livery exclusively in C2s1600_shaders.ini + [TSDefault].
    let mut scene = load_stage(&root, &StageLoadOptions::new("Maps/127-Loch Ard/track-127_N"))
        .expect("load Loch Ard");
    let mut c2_opts = CarLoadOptions::new("Cars/CITROEN_C2_s1600/C2s1600.sgc");
    c2_opts.tyre = TyreKind::Gravel;
    load_car_into_scene(&root, &c2_opts, &mut scene).expect("load C2s1600 car");
    assert_eq!(
        scene.car_textures_resolved, scene.car_textures_total,
        "C2s1600 must resolve 100% of its shaders.ini textures"
    );
    assert!(
        scene.car_textures_total >= 15,
        "expected >= 15 C2s1600 car material textures, got {}",
        scene.car_textures_total
    );

    let mut renderer = Renderer::new_headless(&scene).expect("create headless wgpu renderer");
    let cam = Camera::from_preset(CameraPreset::Car, scene.start_pose);
    let rgba = renderer
        .render_to_rgba8(320, 180, &cam)
        .expect("render C2s1600 hero frame");
    // Verify red/yellow livery pixels are actually rendered on screen (not untextured grey).
    let saturated_pixels = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|px| {
            let max_c = px[0].max(px[1]).max(px[2]);
            let min_c = px[0].min(px[1]).min(px[2]);
            px[0] > 120 && max_c.saturating_sub(min_c) > 60
        })
        .count();
    assert!(
        saturated_pixels > 500,
        "C2s1600 hero render lacks red/yellow livery saturation (only {saturated_pixels} saturated pixels)"
    );

    // 2. Verify every RSF car under Cars/*/*.sgc resolves exterior textures cleanly via
    //    .sgc + <car>_shaders.ini without error.
    let cars_dir = root.join("Cars");
    let mut car_count = 0usize;
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(&cars_dir)
        .expect("read Cars/")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .collect();
    dirs.sort();
    for dir in dirs {
        let Ok(rd) = std::fs::read_dir(&dir) else {
            continue;
        };
        for entry in rd.flatten() {
            let p = entry.path();
            if p.extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("sgc"))
            {
                let rel = p.strip_prefix(&root).unwrap().to_string_lossy().into_owned();
                let mut car_scene = rbr_render::SceneData::new();
                let mut opts = CarLoadOptions::new(&rel);
                opts.tyre = TyreKind::Gravel;
                load_car_into_scene(&root, &opts, &mut car_scene)
                    .unwrap_or_else(|e| panic!("failed to load {rel}: {e}"));
                let textured_draws = car_scene.draws.iter().filter(|d| d.tex0 != 0).count();
                assert!(
                    car_scene.car_textures_resolved >= 4 && textured_draws >= 5,
                    "{rel}: expected >= 4 resolved car textures and >= 5 textured draws, got {}/{} textures, {} textured draws",
                    car_scene.car_textures_resolved,
                    car_scene.car_textures_total,
                    textured_draws
                );
                car_count += 1;
            }
        }
    }
    assert!(car_count >= 100, "expected >= 100 RSF cars checked, got {car_count}");
}

fn push_cw_horizontal_quad(
    scene: &mut SceneData,
    half_x: f32,
    half_z: f32,
    y: f32,
    color: [f32; 4],
) -> (u32, u32) {
    let v_off = scene.vertices.len() as u32;
    let i_off = scene.indices.len() as u32;
    let corners = [
        ([-half_x, y, -half_z], [0.0, 0.0]),
        ([-half_x, y, half_z], [0.0, 1.0]),
        ([half_x, y, half_z], [1.0, 1.0]),
        ([half_x, y, -half_z], [1.0, 0.0]),
    ];
    for (pos, uv) in corners {
        scene.vertices.push(GpuVertex {
            position: pos,
            normal: [0.0, 1.0, 0.0],
            color,
            uv0: uv,
            uv1: uv,
            uv2: uv,
            uv3: uv,
            weights: [0.0; 2],
        });
    }
    scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    (v_off, i_off)
}

fn mean_center_rgb(rgba: &[u8], width: u32, height: u32, half_box: u32) -> [f32; 3] {
    let cx = width / 2;
    let cy = height / 2;
    let mut sum = [0.0f64; 3];
    let mut n = 0u32;
    for y in (cy - half_box)..=(cy + half_box) {
        for x in (cx - half_box)..=(cx + half_box) {
            let idx = ((y * width + x) * 4) as usize;
            sum[0] += f64::from(rgba[idx]);
            sum[1] += f64::from(rgba[idx + 1]);
            sum[2] += f64::from(rgba[idx + 2]);
            n += 1;
        }
    }
    let inv = 1.0 / f64::from(n.max(1));
    [
        (sum[0] * inv) as f32,
        (sum[1] * inv) as f32,
        (sum[2] * inv) as f32,
    ]
}

#[test]
fn directional_shadow_map_darkens_occluded_ground_pixels() {
    use rbr_render::{CarShadowFace, CarShadowVolumeMesh};

    let mut scene = SceneData::new();
    // Sun nearly straight overhead so an elevated car shadow volume casts its shadow squarely on (0, 0, 0).
    scene.atmosphere.sun_to_dir = Vec3::new(0.0, 0.99, 0.14).normalize();
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 2000.0;

    let (g_v, g_i) = push_cw_horizontal_quad(&mut scene, 12.0, 12.0, 0.0, [1.0, 1.0, 1.0, 1.0]);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::splat(f32::INFINITY),
        bounds_max: Vec3::splat(f32::NEG_INFINITY),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: g_v,
        first_index: g_i,
        index_count: 6,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [0.5, 0.5, 0.5],
        alpha_cutout: false,
        alpha_ref: 0.5,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [0.85, 0.85, 0.85, 1.0],
        shininess: 8.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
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
        ..DrawSurface::default()
    });

    // Overhead car occluder quad outside camera view (above eye at y = 5.5) + matching retail
    // `(17, 0)` `CHH_ShadowGeometry` volume casting a stencil shadow onto origin.
    let (o_v, o_i) = push_cw_horizontal_quad(&mut scene, 3.0, 3.0, 5.5, [1.0, 1.0, 1.0, 1.0]);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(0.0, 5.5, 0.0),
        bounds_min: Vec3::splat(f32::INFINITY),
        bounds_max: Vec3::splat(f32::NEG_INFINITY),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: o_v,
        first_index: o_i,
        index_count: 6,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [0.5, 0.5, 0.5],
        alpha_cutout: false,
        alpha_ref: 0.5,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [0.2, 0.2, 0.2, 1.0],
        shininess: 8.0,
        transform_slot: 1,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_player_car: true,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: 0,
        car_view_scope: rbr_render::CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
    });
    scene.car_shadow_volumes.push(CarShadowVolumeMesh {
        name: "s_e_body".to_string(),
        transform_slot: 1,
        vertices: vec![
            [-3.0, 5.5, -3.0],
            [-3.0, 5.5, 3.0],
            [3.0, 5.5, 3.0],
            [3.0, 5.5, -3.0],
        ],
        faces: vec![
            CarShadowFace { vertices: [0, 1, 2], normal: [0.0, 1.0, 0.0] },
            CarShadowFace { vertices: [0, 2, 3], normal: [0.0, 1.0, 0.0] },
        ],
    });

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 2.4, -6.5), Vec3::new(0.0, 0.0, 0.0), 55.0);

    renderer.set_shadows_enabled(false);
    let unshadowed = renderer.render_to_rgba8(160, 120, &cam).expect("render unshadowed");
    renderer.set_shadows_enabled(true);
    let shadowed = renderer.render_to_rgba8(160, 120, &cam).expect("render shadowed");
    assert_eq!(
        renderer.last_frame_stats().shadow_draws_submitted,
        3,
        "retail stencil shadow emits 2 volume passes + 1 shadow quad"
    );

    let rgb_off = mean_center_rgb(&unshadowed, 160, 120, 8);
    let rgb_on = mean_center_rgb(&shadowed, 160, 120, 8);
    let lum_off = (rgb_off[0] + rgb_off[1] + rgb_off[2]) / 3.0;
    let lum_on = (rgb_on[0] + rgb_on[1] + rgb_on[2]) / 3.0;
    assert!(
        lum_off > 190.0 && lum_on < lum_off * 0.80,
        "stencil shadow volume failed to darken occluded ground: off={lum_off:.1}, on={lum_on:.1}"
    );
}

#[test]
fn btb_secondary_shaders_produce_distinct_bump_specular_and_multiply_add_output() {
    let render_variant = |mode: BtbShaderMode,
                          tex2_rgba: Option<[u8; 4]>,
                          tex3_rgba: Option<[u8; 4]>,
                          spec_color: [f32; 3],
                          shininess: f32|
     -> [f32; 3] {
        let mut scene = SceneData::new();
        // Sun opposite the camera in Z and tilted toward +X so tilted normals & Blinn-Phong
        // specular half-vector strongly discriminate Bump, Specular, and BumpSpecular.
        scene.atmosphere.sun_to_dir = Vec3::new(0.65, 0.55, 0.52).normalize();
        scene.atmosphere.ambient_color = [0.30, 0.30, 0.30];
        scene.atmosphere.diffuse_color = [1.0, 1.0, 1.0];
        scene.atmosphere.car_ambient_scale = 1.0;
        scene.atmosphere.car_diffuse_scale = 1.0;
        scene.atmosphere.fog_start = 500.0;
        scene.atmosphere.fog_end = 2000.0;

        let base_tex = scene.push_texture(TextureAsset::solid_rgba("grey_diffuse", [165, 165, 165, 255]));
        let tex2 = tex2_rgba.map(|rgba| {
            if matches!(mode, BtbShaderMode::Bump | BtbShaderMode::BumpSpecular) {
                scene.push_linear_texture(TextureAsset::solid_rgba("aux2", rgba))
            } else {
                scene.push_texture(TextureAsset::solid_rgba("aux2", rgba))
            }
        });
        let tex3 = tex3_rgba.map(|rgba| scene.push_texture(TextureAsset::solid_rgba("aux3", rgba)));

        let (v_off, i_off) = push_cw_horizontal_quad(&mut scene, 6.0, 6.0, 0.0, [1.0, 1.0, 1.0, 1.0]);
        scene.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            bounds_center: Vec3::ZERO,
            bounds_min: Vec3::splat(f32::INFINITY),
            bounds_max: Vec3::splat(f32::NEG_INFINITY),
            min_draw_dist: 0.0,
        max_draw_dist: 0.0,
            vertex_offset: v_off,
            first_index: i_off,
            index_count: 6,
            tex0: base_tex,
            tex1: None,
            tex2,
            tex3,
            has_second_tex: false,
            vert_lerp_blend: false,
            btb_shader_mode: mode,
            specular_color: spec_color,
            alpha_cutout: false,
            alpha_ref: 0.5,
            lit: false,
            is_sky: false,
            emissive_boost: 0.0,
            base_color: [1.0, 1.0, 1.0, 1.0],
            shininess,
            transform_slot: 0,
            light_switch: None,
            detachable_panel: None,
            crew_role: None,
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
        ..DrawSurface::default()
        });

        let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
        renderer.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::new(0.0, 5.2, -5.0), Vec3::ZERO, 50.0);
        let rgba = renderer.render_to_rgba8(128, 128, &cam).expect("render btb variant");
        mean_center_rgb(&rgba, 128, 128, 10)
    };

    // 1. BTB_DiffuseBump: normal tilted toward sun (+X) > flat normal > normal tilted away (-X).
    let bump_flat = render_variant(
        BtbShaderMode::Bump,
        Some([128, 128, 255, 255]),
        None,
        [0.5, 0.5, 0.5],
        8.0,
    );
    let bump_toward_sun = render_variant(
        BtbShaderMode::Bump,
        Some([250, 128, 140, 255]),
        None,
        [0.5, 0.5, 0.5],
        8.0,
    );
    let bump_away_sun = render_variant(
        BtbShaderMode::Bump,
        Some([5, 128, 140, 255]),
        None,
        [0.5, 0.5, 0.5],
        8.0,
    );
    let lum = |rgb: [f32; 3]| (rgb[0] + rgb[1] + rgb[2]) / 3.0;
    assert!(
        lum(bump_toward_sun) > lum(bump_flat) + 8.0 && lum(bump_flat) > lum(bump_away_sun) + 12.0,
        "BTB_DiffuseBump normal perturbation ordering failed: toward={:.1} flat={:.1} away={:.1}",
        lum(bump_toward_sun),
        lum(bump_flat),
        lum(bump_away_sun)
    );

    // 2. BTB_DiffuseSpecular: adds bright Blinn-Phong highlight over flat diffuse.
    let spec = render_variant(
        BtbShaderMode::Specular,
        None,
        Some([255, 255, 255, 255]),
        [1.0, 1.0, 1.0],
        10.0,
    );
    assert!(
        lum(spec) > lum(bump_flat) + 18.0,
        "BTB_DiffuseSpecular should brighten over flat lit surface: spec={:.1} vs flat={:.1}",
        lum(spec),
        lum(bump_flat)
    );

    // 3. BTB_DiffuseBumpSpecular: combines tilted normal modulation + specular map.
    let bump_spec = render_variant(
        BtbShaderMode::BumpSpecular,
        Some([250, 128, 140, 255]),
        Some([255, 255, 255, 255]),
        [1.0, 1.0, 1.0],
        10.0,
    );
    assert!(
        (lum(bump_spec) - lum(bump_toward_sun)).abs() > 10.0,
        "BTB_DiffuseBumpSpecular ({:.1}) should differ from pure Bump ({:.1})",
        lum(bump_spec),
        lum(bump_toward_sun)
    );

    // 4. BTB_DiffuseMultiplyAdd: darkens grey by multiplierTexture and injects blue additiveTexture.
    let std_grey = render_variant(BtbShaderMode::Standard, None, None, [0.5, 0.5, 0.5], 8.0);
    let mult_add = render_variant(
        BtbShaderMode::MultiplyAdd,
        Some([128, 128, 128, 255]),
        Some([0, 0, 200, 255]),
        [0.5, 0.5, 0.5],
        8.0,
    );
    assert!(
        (std_grey[0] - std_grey[2]).abs() < 4.0
            && mult_add[0] < std_grey[0] - 40.0
            && mult_add[2] > mult_add[0] + 80.0,
        "BTB_DiffuseMultiplyAdd color equation failed: std={std_grey:?}, mult_add={mult_add:?}"
    );
}

#[test]
fn dynamic_skidmarks_and_particles_render_visibly_on_gpu() {
    let mut scene = SceneData::new();
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 2000.0;
    let (g_v, g_i) = push_cw_horizontal_quad(&mut scene, 18.0, 24.0, 0.0, [1.0, 1.0, 1.0, 1.0]);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::splat(f32::INFINITY),
        bounds_max: Vec3::splat(f32::NEG_INFINITY),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: g_v,
        first_index: g_i,
        index_count: 6,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [0.5, 0.5, 0.5],
        alpha_cutout: false,
        alpha_ref: 0.5,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [0.68, 0.68, 0.68, 1.0],
        shininess: 8.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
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
        ..DrawSurface::default()
    });

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_shadows_enabled(false);
    let cam = Camera::look_at(Vec3::new(0.0, 3.2, -4.0), Vec3::new(0.0, 0.4, 5.5), 60.0);

    // Simulate 45 frames of hard gravel sliding across the visible ground plane.
    for step in 0..45 {
        let z = 0.5 + step as f32 * 0.22;
        let wheel_l = WheelEffectInput {
            grounded: true,
            contact_pos: Vec3::new(-0.75, 0.0, z),
            contact_normal: Vec3::Y,
            spray_origin: Vec3::new(-0.75, 0.22, z),
            velocity: Vec3::new(1.5, 0.0, 13.0),
            slip_ratio: 0.55,
            slip_angle: 0.26,
            normal_load: 4200.0,
            tyre_width: 0.23,
            surface: EffectSurfaceKind::Gravel,
            water_depth_m: 0.0,
            ..Default::default()
        };
        let wheel_r = WheelEffectInput {
            contact_pos: Vec3::new(0.75, 0.0, z),
            spray_origin: Vec3::new(0.75, 0.22, z),
            ..wheel_l
        };
        renderer.update_effects(&[wheel_l, wheel_r, wheel_l, wheel_r], 1.0 / 60.0);
    }

    let (skids, particles) = renderer.effect_counts();
    assert!(
        skids >= 20 && particles >= 30,
        "expected active skidmarks & gravel dust particles, got skids={skids} particles={particles}"
    );
    let with_fx = renderer.render_to_rgba8(240, 160, &cam).expect("render with effects");

    renderer.clear_effects();
    assert_eq!(renderer.effect_counts(), (0, 0));
    let clear_fx = renderer.render_to_rgba8(240, 160, &cam).expect("render cleared");

    let changed_pixels = with_fx
        .as_chunks::<4>()
        .0
        .iter()
        .zip(clear_fx.as_chunks::<4>().0.iter())
        .filter(|(a, b)| {
            a[0].abs_diff(b[0])
                .max(a[1].abs_diff(b[1]))
                .max(a[2].abs_diff(b[2]))
                > 10
        })
        .count();
    assert!(
        changed_pixels > 500,
        "skidmarks + gravel particles should visibly modify > 500 pixels on GPU, got {changed_pixels}"
    );
}

fn count_diff_pixels(a: &[u8], b: &[u8], threshold: u8) -> usize {
    a.as_chunks::<4>()
        .0
        .iter()
        .zip(b.as_chunks::<4>().0.iter())
        .filter(|(p, q)| {
            p[0].abs_diff(q[0])
                .max(p[1].abs_diff(q[1]))
                .max(p[2].abs_diff(q[2]))
                > threshold
        })
        .count()
}

#[test]
fn live_rally_world_lights_steering_deform_props_and_sga_characters_render_on_gpu() {
    use glam::Mat4;
    use rbr_render::{
        DetachedPanelPose, DynamicPropRenderItem, VehicleLightState,
        load_animated_character_into_scene,
    };

    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let accent_sgc = game_root.join("Cars/ACCENT/ACCENT.sgc");
    let marshal_sgs = game_root.join("SGS/ar_marshal_00.sgs");
    let countdown_sga = game_root.join("SGA/anim_countdown.sga");
    if !accent_sgc.exists() || !marshal_sgs.exists() || !countdown_sga.exists() {
        return;
    }

    // Load real ACCENT car (dynamic + deformable + steering wheel + lights) plus real
    // `ar_marshal_00.sgs` animated by `anim_countdown.sga` standing beside the car.
    let mut scene = SceneData::new();
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 2000.0;
    let mut car_opts = CarLoadOptions::new("Cars/ACCENT/ACCENT.sgc");
    car_opts.dynamic_car = true;
    load_car_into_scene(&game_root, &car_opts, &mut scene).expect("load ACCENT.sgc");

    let marshal_world = Mat4::from_translation(Vec3::new(3.2, 0.0, 0.0));
    load_animated_character_into_scene(
        &game_root,
        "SGS/ar_marshal_00.sgs",
        Some("SGA/anim_countdown.sga"),
        marshal_world,
        0.0,
        &mut scene,
    )
    .expect("load animated marshal");

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_shadows_enabled(false);
    let body_mat = scene.car_initial_body_matrix;
    renderer.set_vehicle_pose(body_mat, [0.0; 4], [0.0; 4], [0.0; 4]);

    let (deform_cnt, char_cnt, _, _) = renderer.live_world_stats();
    assert!(deform_cnt >= 4, "expected >=4 deformable ACCENT meshes, got {deform_cnt}");
    assert_eq!(renderer.crew_character_count(), 2, "expected 2 interior crew members");
    assert_eq!(char_cnt, 3, "expected 2 interior crew + 1 animated marshal");

    // 1. Live car body vertex deformation (`HedgeHog3D.dll!0x10003b80`) + front bumper detachment:
    // Car forward in world is +Z (because car_initial_body_matrix maps car -Z -> +Z).
    let front_cam = Camera::look_at(Vec3::new(1.8, 1.15, 4.6), Vec3::new(0.0, 0.65, 1.3), 50.0);
    let intact_front = renderer
        .render_to_rgba8(240, 160, &front_cam)
        .expect("render intact front");

    let mut zones = [0.0f32; 64];
    for z in [1, 5, 6, 7, 8, 9, 10] {
        zones[z] = 1.0;
    }
    let max_disp = renderer.update_car_deformation(&zones, 1);
    assert!(
        max_disp > 0.15,
        "expected ACCENT front crumple > 0.15 m, got {max_disp:.4} m"
    );
    let crumpled_front = renderer
        .render_to_rgba8(240, 160, &front_cam)
        .expect("render crumpled front");
    let deform_px = count_diff_pixels(&intact_front, &crumpled_front, 12);
    assert!(
        deform_px > 120,
        "car body vertex deformation should visibly change >120 pixels, got {deform_px}"
    );

    // Detach front bumper and launch a tumbling wooden fence post into the frame.
    let mut panels = [DetachedPanelPose::default(); 7];
    panels[0] = DetachedPanelPose {
        detached: true,
        world_matrix: Some(
            Mat4::from_translation(Vec3::new(0.8, 1.1, 3.0)) * Mat4::from_rotation_x(0.75),
        ),
        local_offset: None,
    };
    renderer.set_detached_panels(panels);
    renderer.update_dynamic_props(&[DynamicPropRenderItem {
        model_matrix: Mat4::from_translation(Vec3::new(-0.9, 1.0, 2.8))
            * Mat4::from_rotation_z(0.55),
        half_extents: Vec3::new(0.12, 0.55, 0.12),
        color_rgb: [0.85, 0.35, 0.15],
    }]);
    let detached_front = renderer
        .render_to_rgba8(240, 160, &front_cam)
        .expect("render detached bumper + tumbling prop");
    let detach_px = count_diff_pixels(&crumpled_front, &detached_front, 12);
    assert!(
        detach_px > 300,
        "detached front bumper + tumbling fence post should visibly change >300 pixels, got {detach_px}"
    );

    // 2. Authentic brake + reverse lights (`SwitchBox` `_lit` + additive flares):
    let rear_cam = Camera::look_at(Vec3::new(0.0, 1.1, -4.5), Vec3::new(0.0, 0.75, -1.0), 50.0);
    renderer.set_vehicle_lights(VehicleLightState::default());
    let rear_off = renderer
        .render_to_rgba8(240, 160, &rear_cam)
        .expect("render rear lights off");
    renderer.set_vehicle_lights(VehicleLightState {
        brake: true,
        reverse: true,
        headlights: true,
    });
    let rear_on = renderer
        .render_to_rgba8(240, 160, &rear_cam)
        .expect("render rear lights on");
    let lights_px = count_diff_pixels(&rear_off, &rear_on, 15);
    assert!(
        lights_px > 100,
        "brake + reverse + tail lights should visibly illuminate >100 pixels, got {lights_px}"
    );

    // 3. Cockpit steering wheel rotation (`±270°` around hub Z-axis; hide driver in cockpit per HedgeHog3D!0x10066260):
    renderer.set_hide_driver_in_cockpit(true);
    let cockpit_cam = Camera::look_at(
        body_mat.transform_point3(Vec3::new(0.36, 0.85, -0.75)),
        body_mat.transform_point3(Vec3::new(0.36, 0.65, -1.55)),
        55.0,
    );
    renderer.set_steering_wheel_angle(0.0);
    let wheel_0 = renderer
        .render_to_rgba8(200, 160, &cockpit_cam)
        .expect("render wheel centered");
    renderer.set_steering_wheel_angle(2.4);
    let wheel_turned = renderer
        .render_to_rgba8(200, 160, &cockpit_cam)
        .expect("render wheel turned");
    renderer.set_hide_driver_in_cockpit(false);
    let wheel_px = count_diff_pixels(&wheel_0, &wheel_turned, 12);
    assert!(
        wheel_px > 80,
        "rotating steering wheel should visibly change >80 cockpit pixels, got {wheel_px}"
    );

    // 4. `.sgs` + `.sga` skinned marshal animation (`ar_marshal_00.sgs` + `anim_countdown.sga`):
    let marshal_cam = Camera::look_at(Vec3::new(3.2, 1.15, -3.2), Vec3::new(3.2, 0.95, 0.0), 50.0);
    renderer.update_animated_characters(0.0);
    let char_t0 = renderer
        .render_to_rgba8(200, 160, &marshal_cam)
        .expect("render marshal t=0");
    renderer.update_animated_characters(4.0);
    let char_t4 = renderer
        .render_to_rgba8(200, 160, &marshal_cam)
        .expect("render marshal t=4");
    let char_px = count_diff_pixels(&char_t0, &char_t4, 12);
    assert!(
        char_px > 120,
        "skinned marshal countdown animation should visibly move >120 pixels between t=0s and t=4s, got {char_px}"
    );
}

#[test]
fn weather_presets_wet_specular_precipitation_and_wipers_render_on_gpu() {
    use rbr_formats::ini::{WeatherPresetKind, load_track_weather_preset};
    use rbr_render::save_png;

    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let stage_stem = "Maps/127-Loch Ard/track-127_N";
    let accent_sgc = game_root.join("Cars/ACCENT/ACCENT.sgc");
    if !game_root.join(format!("{stage_stem}.lbs")).exists() || !accent_sgc.exists() {
        return;
    }

    let mut stage_opts = StageLoadOptions::new(stage_stem);
    stage_opts.condition = "wet".to_string();
    let mut scene = load_stage(&game_root, &stage_opts).expect("load Loch Ard");
    let mut car_opts = CarLoadOptions::new("Cars/ACCENT/ACCENT.sgc");
    car_opts.dynamic_car = true;
    load_car_into_scene(&game_root, &car_opts, &mut scene).expect("load ACCENT.sgc");
    assert!(
        scene.car_wiper_left_node.is_some() && scene.car_wiper_right_node.is_some(),
        "expected left and right animated wiper nodes on ACCENT.sgc"
    );

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    assert!(renderer.has_wipers());
    let body_mat = scene.car_initial_body_matrix;
    renderer.set_vehicle_pose(body_mat, [0.0; 4], [0.0; 4], [0.0; 4]);
    renderer.set_vehicle_lights(rbr_render::VehicleLightState {
        brake: false,
        reverse: false,
        headlights: true,
    });

    let chase_cam = Camera::from_preset(CameraPreset::Chase, scene.start_pose);

    // 1. Clear vs HeavyFog (`TrackSettings127.ini` dense fog visibility):
    let clear_preset = load_track_weather_preset(&game_root, stage_stem, WeatherPresetKind::Clear, 0.0);
    let fog_preset = load_track_weather_preset(&game_root, stage_stem, WeatherPresetKind::HeavyFog, 0.4);
    let rain_preset = load_track_weather_preset(&game_root, stage_stem, WeatherPresetKind::HeavyRain, 1.0);
    let snow_preset = load_track_weather_preset(&game_root, stage_stem, WeatherPresetKind::HeavySnow, 0.35);

    renderer.set_weather_preset(&clear_preset);
    let rgba_clear = renderer.render_to_rgba8(480, 270, &chase_cam).expect("render clear");
    assert_eq!(renderer.active_precip_count(), 0);

    renderer.set_weather_preset(&fog_preset);
    let rgba_fog = renderer.render_to_rgba8(480, 270, &chase_cam).expect("render heavy fog");
    let fog_diff = count_diff_pixels(&rgba_clear, &rgba_fog, 14);
    assert!(
        fog_diff > 4_000,
        "HeavyFog preset should visibly transform >4000 pixels vs Clear, got {fog_diff}"
    );

    // 2. HeavyRain: wet-road puddle Fresnel sheen + falling 3D rain streaks:
    renderer.set_weather_preset(&rain_preset);
    renderer.update_precipitation(0.35, Vec3::new(0.0, 0.0, 14.0));
    let rgba_rain = renderer.render_to_rgba8(480, 270, &chase_cam).expect("render heavy rain");
    let rain_precip = renderer.active_precip_count();
    let rain_diff = count_diff_pixels(&rgba_clear, &rgba_rain, 14);
    assert!(
        rain_precip > 150,
        "HeavyRain should submit >150 visible 3D rain streaks, got {rain_precip}"
    );
    assert!(
        rain_diff > 6_000,
        "HeavyRain (wet road + overcast + rain streaks) should change >6000 pixels, got {rain_diff}"
    );

    // 3. HeavySnow: swirling 3D snowflakes:
    renderer.set_weather_preset(&snow_preset);
    renderer.update_precipitation(0.75, Vec3::ZERO);
    let rgba_snow = renderer.render_to_rgba8(480, 270, &chase_cam).expect("render heavy snow");
    let snow_precip = renderer.active_precip_count();
    let snow_diff = count_diff_pixels(&rgba_clear, &rgba_snow, 14);
    assert!(
        snow_precip > 150,
        "HeavySnow should submit >150 visible 3D snowflakes, got {snow_precip}"
    );
    assert!(
        snow_diff > 6_000,
        "HeavySnow should change >6000 pixels vs Clear, got {snow_diff}"
    );

    // 4. Windshield wipers sweep visibly across windscreen from parked (0.0) to mid-sweep (0.95 rad):
    renderer.set_weather_preset(&rain_preset);
    // Front-quarter windshield inspection camera looking right at the windscreen wipers!
    let wiper_cam = Camera::look_at(
        body_mat.transform_point3(Vec3::new(0.25, 1.38, -3.15)),
        body_mat.transform_point3(Vec3::new(0.0, 0.95, -1.65)),
        48.0,
    );
    renderer.set_wiper_angle(0.0);
    let wipers_0 = renderer.render_to_rgba8(480, 270, &wiper_cam).expect("render wipers parked");
    renderer.set_wiper_angle(0.95);
    let wipers_mid = renderer.render_to_rgba8(480, 270, &wiper_cam).expect("render wipers swept");
    let wiper_diff = count_diff_pixels(&wipers_0, &wipers_mid, 14);
    assert!(
        wiper_diff > 180,
        "sweeping windshield wipers should visibly move >180 windscreen pixels, got {wiper_diff}"
    );

    // Also render cockpit driver view with wipers mid-sweep in heavy rain + save visual inspection PNGs under out/renders/.
    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders");
    let _ = std::fs::create_dir_all(&out_dir);
    let _ = save_png(out_dir.join("p3p3_loch_ard_heavyrain.png"), 480, 270, &rgba_rain);
    let _ = save_png(out_dir.join("p3p3_loch_ard_heavysnow.png"), 480, 270, &rgba_snow);
    let _ = save_png(out_dir.join("p3p3_loch_ard_heavyfog.png"), 480, 270, &rgba_fog);
    let _ = save_png(out_dir.join("p3p3_loch_ard_wipers_swept.png"), 480, 270, &wipers_mid);

    let cockpit_cam = Camera::look_at(
        body_mat.transform_point3(Vec3::new(0.32, 1.04, -0.82)),
        body_mat.transform_point3(Vec3::new(0.25, 0.98, -4.5)),
        60.0,
    );
    let rgba_cockpit = renderer
        .render_to_rgba8(480, 270, &cockpit_cam)
        .expect("render cockpit rain wipers");
    let _ = save_png(
        out_dir.join("p3p3_loch_ard_cockpit_rain_wipers.png"),
        480,
        270,
        &rgba_cockpit,
    );

    eprintln!(
        "  [P3P3 GPU]: fog_diff={fog_diff}px | rain_diff={rain_diff}px (precip={rain_precip}) | snow_diff={snow_diff}px (precip={snow_precip}) | wiper_diff={wiper_diff}px"
    );
}

fn push_cw_quad_at(
    scene: &mut SceneData,
    cx: f32,
    y: f32,
    cz: f32,
    half_x: f32,
    half_z: f32,
) -> (u32, u32) {
    let v_off = scene.vertices.len() as u32;
    let i_off = scene.indices.len() as u32;
    let n = [0.0, 1.0, 0.0];
    let c = [1.0, 1.0, 1.0, 1.0];
    scene.vertices.extend_from_slice(&[
        GpuVertex { position: [cx - half_x, y, cz - half_z], normal: n, color: c, uv0: [0.0, 0.0], uv1: [0.0, 0.0], uv2: [0.0, 0.0], uv3: [0.0, 0.0], weights: [0.0; 2] },
        GpuVertex { position: [cx - half_x, y, cz + half_z], normal: n, color: c, uv0: [0.0, 1.0], uv1: [0.0, 1.0], uv2: [0.0, 1.0], uv3: [0.0, 1.0], weights: [0.0; 2] },
        GpuVertex { position: [cx + half_x, y, cz + half_z], normal: n, color: c, uv0: [1.0, 1.0], uv1: [1.0, 1.0], uv2: [1.0, 1.0], uv3: [1.0, 1.0], weights: [0.0; 2] },
        GpuVertex { position: [cx + half_x, y, cz - half_z], normal: n, color: c, uv0: [1.0, 0.0], uv1: [1.0, 0.0], uv2: [1.0, 0.0], uv3: [1.0, 0.0], weights: [0.0; 2] },
    ]);
    scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    (v_off, i_off)
}

#[test]
fn car_directional_shadow_casts_near_shadow_and_leaves_world_uncast() {
    use rbr_render::{CarShadowFace, CarShadowVolumeMesh};

    let mut scene = SceneData::new();
    scene.atmosphere.sun_to_dir = Vec3::new(0.0, 0.99, 0.12).normalize();
    scene.atmosphere.fog_start = 800.0;
    scene.atmosphere.fog_end = 4000.0;

    // Long flat ground strip from z = -10 to z = 120 m.
    let (g_v, g_i) = push_cw_quad_at(&mut scene, 0.0, 0.0, 55.0, 25.0, 65.0);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(0.0, 0.0, 55.0),
        vertex_offset: g_v,
        first_index: g_i,
        index_count: 6,
        tex0: 0,
        specular_color: [0.2, 0.2, 0.2],
        alpha_ref: 0.5,
        base_color: [0.85, 0.85, 0.85, 1.0],
        shininess: 8.0,
        ..DrawSurface::default()
    });

    // Near player-car occluder (`is_player_car: true`, z = 8 m) with retail `(17, 0)` stencil
    // volume MUST cast a shadow; static world occluder (`is_player_car: false`, z = 20 m) MUST NOT
    // double-shadow baked stages.
    for (cz, half_w, y, is_player_car) in [(8.0, 4.0, 14.0, true), (20.0, 4.0, 14.0, false)] {
        let (ov, oi) = push_cw_quad_at(&mut scene, 0.0, y, cz, half_w, half_w);
        scene.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            bounds_center: Vec3::new(0.0, y, cz),
            vertex_offset: ov,
            first_index: oi,
            index_count: 6,
            tex0: 0,
            specular_color: [0.2, 0.2, 0.2],
            alpha_ref: 0.5,
            base_color: [0.5, 0.5, 0.5, 1.0],
            shininess: 8.0,
            transform_slot: u32::from(is_player_car),
            is_player_car,
            ..DrawSurface::default()
        });
        if is_player_car {
            scene.car_shadow_volumes.push(CarShadowVolumeMesh {
                name: "s_e_body".to_string(),
                transform_slot: 1,
                vertices: vec![
                    [-half_w, y, cz - half_w],
                    [-half_w, y, cz + half_w],
                    [half_w, y, cz + half_w],
                    [half_w, y, cz - half_w],
                ],
                faces: vec![
                    CarShadowFace { vertices: [0, 1, 2], normal: [0.0, 1.0, 0.0] },
                    CarShadowFace { vertices: [0, 2, 3], normal: [0.0, 1.0, 0.0] },
                ],
            });
        }
    }

    let mut renderer = Renderer::new_headless(&scene).expect("init car shadow test renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 11.0, -12.0), Vec3::new(0.0, 0.0, 36.0), 68.0);
    let w = 320u32;
    let h = 240u32;

    renderer.set_shadows_enabled(false);
    let unshadowed = renderer.render_to_rgba8(w, h, &cam).expect("render unshadowed");
    renderer.set_shadows_enabled(true);
    let shadowed = renderer.render_to_rgba8(w, h, &cam).expect("render car stencil shadow");
    let stats = renderer.last_frame_stats();

    let vp = cam.view_projection(w as f32 / h as f32);
    let sample_at = |buf: &[u8], z_ground: f32| -> f32 {
        let ndc = vp.project_point3(Vec3::new(0.0, 0.0, z_ground));
        assert!(ndc.x.abs() < 0.9 && ndc.y.abs() < 0.9, "projected outside view: {ndc}");
        let px = (((ndc.x * 0.5 + 0.5) * w as f32) as u32).clamp(2, w - 3);
        let py = (((0.5 - ndc.y * 0.5) * h as f32) as u32).clamp(2, h - 3);
        let mut sum = 0.0;
        for dy in -1i32..=1 {
            for dx in -1i32..=1 {
                let i = (((py as i32 + dy) as u32 * w + (px as i32 + dx) as u32) * 4) as usize;
                sum += 0.299 * f32::from(buf[i])
                    + 0.587 * f32::from(buf[i + 1])
                    + 0.114 * f32::from(buf[i + 2]);
            }
        }
        sum / 9.0
    };

    let l_car_off = sample_at(&unshadowed, 6.5);
    let l_car_on = sample_at(&shadowed, 6.5);
    assert!(
        l_car_on + 12.0 < l_car_off,
        "player car shadow volume (z=6.5m) should darken ground under car shadow: off={l_car_off:.1}, on={l_car_on:.1}"
    );

    let l_world_off = sample_at(&unshadowed, 18.5);
    let l_world_on = sample_at(&shadowed, 18.5);
    assert!(
        (l_world_off - l_world_on).abs() < 2.0,
        "static world occluder (z=18.5m) must NOT cast dynamic shadow: off={l_world_off:.1}, on={l_world_on:.1}"
    );

    assert_eq!(
        stats.shadow_draws_submitted, 3,
        "player car stencil shadow submits 2 volume passes + 1 shadow quad"
    );
}

#[test]
fn heavy_btb_frustum_and_lod_culling_reduces_draws_with_zero_visual_loss() {
    let Some(root) = game_root() else {
        return;
    };
    let mut scene = load_stage(&root, &StageLoadOptions::new("RX_CONTENT/Tracks/Bareyo"))
        .expect("load Bareyo BTB stage");
    let mut car_opts = CarLoadOptions::new("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc");
    car_opts.dynamic_car = true;
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load car onto Bareyo");

    let mut renderer = Renderer::new_headless(&scene).expect("init Bareyo renderer");
    let cam = Camera::from_preset(CameraPreset::Overview, scene.start_pose);

    // 1. Render with ALL culling OFF (baseline without frustum or retail BTB LODIn/LODOut)
    renderer.set_culling_enabled(false);
    let rgba_unc = renderer.render_to_rgba8(640, 360, &cam).expect("render Bareyo unculled");
    let stats_unc = renderer.last_frame_stats();

    // 2. Render with retail BTB LOD culling ON but 6-plane frustum culling OFF
    renderer.set_frustum_culling_enabled(false);
    renderer.set_lod_culling_enabled(true);
    let rgba_lod_only = renderer
        .render_to_rgba8(640, 360, &cam)
        .expect("render Bareyo lod-only");

    // 3. Render with BOTH 6-plane frustum + retail BTB LOD culling ON
    renderer.set_culling_enabled(true);
    let rgba_culled = renderer.render_to_rgba8(640, 360, &cam).expect("render Bareyo culled");
    let stats_culled = renderer.last_frame_stats();

    // Verify massive draw reduction (>45% of static draws culled on Bareyo!)
    let culled_total = stats_culled.main_draws_culled_frustum + stats_culled.main_draws_culled_lod;
    let culled_pct = (culled_total as f64 / stats_culled.total_draws.max(1) as f64) * 100.0;
    assert!(
        culled_pct > 45.0,
        "expected >45% draw reduction on Bareyo, got {culled_pct:.1}% (total={}, submitted={}, frustum={}, lod={})",
        stats_culled.total_draws,
        stats_culled.main_draws_submitted,
        stats_culled.main_draws_culled_frustum,
        stats_culled.main_draws_culled_lod
    );
    assert!(
        stats_culled.main_tris_submitted < stats_unc.main_tris_submitted,
        "culled triangles ({}) must be strictly less than unculled ({})",
        stats_culled.main_tris_submitted,
        stats_unc.main_tris_submitted
    );

    // 6-plane frustum culling alone must never drop visible geometry (<0.1%, allowing only
    // isolated overlapping foliage alpha-fringe pixels where tighter in-frustum `main_vis_*`
    // bounds refine painter's-algorithm transparent sort order).
    let frustum_diff_px = count_diff_pixels(&rgba_lod_only, &rgba_culled, 16);
    let frustum_diff_pct = (frustum_diff_px as f64 / (640.0 * 360.0)) * 100.0;
    assert!(
        frustum_diff_pct < 0.1,
        "6-plane frustum culling dropped visible pixels on Bareyo: {frustum_diff_px} px ({frustum_diff_pct:.3}%)"
    );

    // Retail BTB `LODOut` culling (`rbr_rx.dll!0x100168a6`) intentionally hides objects beyond
    // their authored `LODOut` distance (including Bareyo's `LODOut=22..250 m` roadside walls and
    // foliage visible un-fogged from the elevated Overview camera once track-local no-op
    // `FX/scattering.h` is honored), so total frustum+LOD delta stays small (<1.5%).
    let diff_px = count_diff_pixels(&rgba_unc, &rgba_culled, 16);
    let diff_pct = (diff_px as f64 / (640.0 * 360.0)) * 100.0;
    assert!(
        diff_pct < 1.5,
        "frustum/LOD culling caused unexpected visual delta: {diff_px} px ({diff_pct:.3}%)"
    );

    // Save visual verification renders for Bareyo + Loch Ard CSM overview
    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders");
    let _ = std::fs::create_dir_all(&out_dir);
    let _ = rbr_render::save_png(out_dir.join("p3p5_bareyo_csm_culled.png"), 640, 360, &rgba_culled);

    let mut loch_scene = load_stage(&root, &StageLoadOptions::new("Maps/127-Loch Ard/track-127_N"))
        .expect("load Loch Ard");
    load_car_into_scene(&root, &car_opts, &mut loch_scene).expect("load car onto Loch Ard");
    let mut loch_renderer = Renderer::new_headless(&loch_scene).expect("init Loch Ard renderer");
    let loch_cam = Camera::from_preset(CameraPreset::Start, loch_scene.start_pose);
    let rgba_loch = loch_renderer
        .render_to_rgba8(640, 360, &loch_cam)
        .expect("render Loch Ard CSM");
    let loch_stats = loch_renderer.last_frame_stats();
    let _ = rbr_render::save_png(out_dir.join("p3p5_lochard_csm_overview.png"), 640, 360, &rgba_loch);

    eprintln!(
        "  [P3P5 Bareyo]: draws {}/{} ({:.1}% culled: {} frustum, {} lod) | tris {} -> {} | car_shadow_draws={} | diff_px={} ({:.3}%)",
        stats_culled.main_draws_submitted,
        stats_culled.total_draws,
        culled_pct,
        stats_culled.main_draws_culled_frustum,
        stats_culled.main_draws_culled_lod,
        stats_unc.main_tris_submitted,
        stats_culled.main_tris_submitted,
        stats_culled.shadow_draws_submitted,
        diff_px,
        diff_pct,
    );
    eprintln!(
        "  [P3P5 Loch Ard]: draws {}/{} (frustum={}, lod={}) | car_shadow_draws={}",
        loch_stats.main_draws_submitted,
        loch_stats.total_draws,
        loch_stats.main_draws_culled_frustum,
        loch_stats.main_draws_culled_lod,
        loch_stats.shadow_draws_submitted,
    );
}

#[test]
fn p4p1_headlights_night_reflections_windscreen_and_particle_atlas_render_on_gpu() {
    use rbr_formats::ini::{WeatherPresetKind, load_track_weather_preset};
    use rbr_render::{EffectSurfaceKind, VehicleLightState, WheelEffectInput, WindscreenOverlayInput};

    let Some(root) = game_root() else {
        return;
    };
    let stage_spec = "Maps/127-Loch Ard/track-127_N";
    let mut scene = load_stage(&root, &StageLoadOptions::new(stage_spec)).expect("load Loch Ard");
    let mut car_opts = CarLoadOptions::new("Cars/ACCENT/ACCENT.sgc");
    car_opts.dynamic_car = true;
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load ACCENT.sgc onto Loch Ard");

    let mut renderer = Renderer::new_headless(&scene).expect("init P4P1 renderer");
    assert_eq!(
        renderer.shipped_sprite_textures_loaded(),
        34,
        "expected all 14 particles.dat + 20 WS_*.dds windscreen/lens/background sprite textures loaded"
    );

    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders");
    let _ = std::fs::create_dir_all(&out_dir);
    let w = 640u32;
    let h = 360u32;

    let body_mat = scene.car_initial_body_matrix;
    let car_pos = body_mat.w_axis.truncate();
    let car_fwd = (-body_mat.z_axis.truncate()).normalize_or(Vec3::Z);
    let car_right = Vec3::Y.cross(car_fwd).normalize_or(Vec3::X);

    // Helper: mean luminance in a normalized `[x0..x1, y0..y1]` crop.
    let region_luma = |rgba: &[u8], x0: f32, x1: f32, y0: f32, y1: f32| -> f32 {
        let sx = (x0 * w as f32) as u32;
        let ex = (x1 * w as f32) as u32;
        let sy = (y0 * h as f32) as u32;
        let ey = (y1 * h as f32) as u32;
        let mut sum = 0.0f64;
        let mut cnt = 0u64;
        for py in sy..ey {
            for px in sx..ex {
                let i = ((py * w + px) * 4) as usize;
                sum += 0.299 * f64::from(rgba[i])
                    + 0.587 * f64::from(rgba[i + 1])
                    + 0.114 * f64::from(rgba[i + 2]);
                cnt += 1;
            }
        }
        (sum / cnt.max(1) as f64) as f32
    };

    // ---- Part A: Night Headlight Spotlight Cones & Wet-Road Specular Reflections ----
    let rain_preset = load_track_weather_preset(&root, stage_spec, WeatherPresetKind::HeavyRain, 0.9);
    renderer.set_weather_preset(&rain_preset);
    renderer.set_night_dusk(0.94);

    let chase_cam = Camera::look_at(
        car_pos - car_fwd * 6.2 + Vec3::Y * 2.1,
        car_pos + car_fwd * 14.0 + Vec3::Y * 0.7,
        66.0,
    );
    renderer.set_vehicle_lights(VehicleLightState {
        brake: false,
        reverse: false,
        headlights: false,
    });
    let night_off = renderer
        .render_to_rgba8(w, h, &chase_cam)
        .expect("render night headlights off");

    renderer.set_vehicle_lights(VehicleLightState {
        brake: false,
        reverse: false,
        headlights: true,
    });
    let night_on = renderer
        .render_to_rgba8(w, h, &chase_cam)
        .expect("render night headlights on");
    let _ = rbr_render::save_png(out_dir.join("p4p1_lochard_night_headlights.png"), w, h, &night_on);

    let road_off = region_luma(&night_off, 0.25, 0.75, 0.45, 0.78);
    let road_on = region_luma(&night_on, 0.25, 0.75, 0.45, 0.78);
    let beam_diff_px = count_diff_pixels(&night_off, &night_on, 10);
    assert!(
        road_on > road_off * 1.75 && beam_diff_px > 18_000,
        "headlights must brightly illuminate the wet night road ahead: luma off={road_off:.1}, on={road_on:.1}, diff_px={beam_diff_px}"
    );

    // Damaging the left headlamp must visibly dim the left half of the forward spotlight beam.
    renderer.set_headlight_damage(1.0, 0.0);
    let night_left_dmg = renderer
        .render_to_rgba8(w, h, &chase_cam)
        .expect("render damaged left headlamp");
    let left_intact = region_luma(&night_on, 0.15, 0.48, 0.48, 0.76);
    let left_damaged = region_luma(&night_left_dmg, 0.15, 0.48, 0.48, 0.76);
    assert!(
        left_damaged + 2.5 < left_intact,
        "damaged left headlamp must reduce left road illumination: intact={left_intact:.1}, damaged={left_damaged:.1}"
    );
    renderer.set_headlight_damage(0.0, 0.0);

    // ---- Part B: 2D Cockpit Windscreen Raindrops, Wiper-Clear Arc & Cracked WS_Broken.dds ----
    renderer.set_night_dusk(0.0);
    let cockpit_cam = if let Some(def) = scene.car_ini.as_ref().and_then(|c| c.internal) {
        let shift = Vec3::Y * scene.car_ground_offset_y;
        let eye = body_mat.transform_point3(Vec3::from(def.pos) + shift);
        let tgt = body_mat.transform_point3(Vec3::from(def.target) + shift);
        Camera::look_at(eye, tgt, def.widescreen_fov_x_deg(w as f32 / h as f32))
    } else {
        Camera::look_at(
            car_pos + Vec3::Y * 1.15 - car_right * 0.30,
            car_pos + car_fwd * 20.0 + Vec3::Y * 0.75,
            72.0,
        )
    };

    renderer.update_windscreen(
        0.016,
        WindscreenOverlayInput {
            visible: false,
            ..WindscreenOverlayInput::default()
        },
    );
    let cockpit_dry = renderer
        .render_to_rgba8(w, h, &cockpit_cam)
        .expect("render dry cockpit");

    // Accumulate heavy raindrops over 1.6s with parked wipers (`0.0 rad`).
    for _ in 0..32 {
        renderer.update_windscreen(
            0.05,
            WindscreenOverlayInput {
                visible: true,
                precip_intensity: 0.95,
                is_snow: false,
                speed_mps: 16.0,
                water_depth_m: 0.0,
                wiper_angle_rad: 0.0,
                wipers_active: false,
                crack_damage: 0.0,
            },
        );
    }
    let drops_before_wipe = renderer.windscreen_drop_count();
    assert!(
        drops_before_wipe >= 35,
        "expected >=35 accumulated windscreen raindrops, got {drops_before_wipe}"
    );
    let cockpit_rain = renderer
        .render_to_rgba8(w, h, &cockpit_cam)
        .expect("render rained cockpit");
    let rain_diff_px = count_diff_pixels(&cockpit_dry, &cockpit_rain, 10);
    assert!(
        rain_diff_px > 2_000,
        "2D windscreen raindrops should visibly affect cockpit frame (diff_px={rain_diff_px})"
    );

    // Sweep twin wipers across glass (`0.0 -> 1.10 rad`) to verify blade-arc clearing + smear trail.
    for step in 1..=12 {
        let ang = (step as f32 / 12.0) * 1.10;
        renderer.set_wiper_angle(ang);
        renderer.update_windscreen(
            0.03,
            WindscreenOverlayInput {
                visible: true,
                precip_intensity: 0.0,
                is_snow: false,
                speed_mps: 16.0,
                water_depth_m: 0.0,
                wiper_angle_rad: ang,
                wipers_active: true,
                crack_damage: 0.0,
            },
        );
    }
    let wiped = renderer.windscreen_wiped_total();
    assert!(
        wiped >= 10,
        "sweeping wipers must clear droplets inside blade arc (wiped={wiped}, remaining={})",
        renderer.windscreen_drop_count()
    );
    let cockpit_wiped = renderer
        .render_to_rgba8(w, h, &cockpit_cam)
        .expect("render wiped cockpit");
    let wipe_diff_px = count_diff_pixels(&cockpit_rain, &cockpit_wiped, 10);
    assert!(
        wipe_diff_px > 1_000,
        "wiper sweep must visibly clear drops and draw fading trail (diff_px={wipe_diff_px})"
    );

    // Add heavy windshield fracture (`Textures/WS_Broken.dds`) over wet cockpit glass.
    renderer.update_windscreen(
        0.016,
        WindscreenOverlayInput {
            visible: true,
            precip_intensity: 0.85,
            is_snow: false,
            speed_mps: 18.0,
            water_depth_m: 0.0,
            wiper_angle_rad: 0.55,
            wipers_active: true,
            crack_damage: 0.85,
        },
    );
    let cockpit_cracked = renderer
        .render_to_rgba8(w, h, &cockpit_cam)
        .expect("render cracked cockpit");
    let _ = rbr_render::save_png(out_dir.join("p4p1_cockpit_rain_cracked.png"), w, h, &cockpit_cracked);
    let crack_diff_px = count_diff_pixels(&cockpit_wiped, &cockpit_cracked, 12);
    assert!(
        crack_diff_px > 20_000,
        "WS_Broken.dds crack overlay must visibly fracture the cockpit windscreen (diff_px={crack_diff_px})"
    );

    // ---- Part C: Daylight Car Clearcoat Reflections + Authentic particles.dat Dust & Skidmarks ----
    renderer.clear_windscreen();
    renderer.update_windscreen(0.016, WindscreenOverlayInput::default());
    let clear_preset = load_track_weather_preset(&root, stage_spec, WeatherPresetKind::Clear, 0.0);
    renderer.set_weather_preset(&clear_preset);
    renderer.set_night_dusk(0.0);
    renderer.set_vehicle_lights(VehicleLightState::default());
    renderer.set_wiper_angle(0.0);

    // Emit gravel skidmarks + billowing `particles.dat` (`br1_smoke_a.dds` / `skidmarks.dds`) plumes.
    for step in 0..18 {
        let back = (18 - step) as f32 * 0.45;
        let base_p = car_pos - car_fwd * back;
        let wheels = [
            car_right * -0.78 + car_fwd * 1.25,
            car_right * 0.78 + car_fwd * 1.25,
            car_right * -0.78 - car_fwd * 1.25,
            car_right * 0.78 - car_fwd * 1.25,
        ]
        .map(|off| WheelEffectInput {
            grounded: true,
            contact_pos: base_p + off,
            contact_normal: Vec3::Y,
            spray_origin: base_p + off + Vec3::Y * 0.22,
            velocity: car_fwd * 18.0,
            slip_ratio: 0.35,
            slip_angle: 0.22,
            normal_load: 3500.0,
            tyre_width: 0.22,
            surface: EffectSurfaceKind::Gravel,
            water_depth_m: 0.0,
            ..Default::default()
        });
        renderer.update_effects(&wheels, 0.04);
    }
    let (skids, parts) = renderer.effect_counts();
    assert!(skids >= 20 && parts >= 25, "expected active skidmarks ({skids}) and particles ({parts})");

    let hero_cam = Camera::look_at(
        car_pos + car_fwd * 4.2 + car_right * 3.1 + Vec3::Y * 1.35,
        car_pos - car_fwd * 1.2 + Vec3::Y * 0.65,
        56.0,
    );
    let daylight_hero = renderer
        .render_to_rgba8(w, h, &hero_cam)
        .expect("render daylight clearcoat + particles");
    let _ = rbr_render::save_png(
        out_dir.join("p4p1_daylight_clearcoat_particles.png"),
        w,
        h,
        &daylight_hero,
    );

    eprintln!(
        "  [P4P1 GPU]: sprites=11/11 | night road luma {road_off:.1}->{road_on:.1} (diff={beam_diff_px}px, left_dmg={left_intact:.1}->{left_damaged:.1}) | windscreen drops={drops_before_wipe} wiped={wiped} (rain_diff={rain_diff_px}px, wipe_diff={wipe_diff_px}px, crack_diff={crack_diff_px}px) | fx=({skids} skids, {parts} particles)"
    );
}

#[test]
fn p4p2_cockpit_digidash_mirror_startclock_crew_and_dls_world() {
    let Some(root) = game_root() else {
        return;
    };
    use rbr_formats::digidash::{load_digidash_layout, load_minidash_layout};
    use rbr_render::{
        DriverAnimInput, HudDashMode, HudNoteDirection, HudNoteSeverity, HudPacenoteDisplay,
        HudState, HudWarnings, StartClockDisplayState, spawn_stage_start_marshals,
    };
    use std::sync::Arc;

    let stage_spec = "Maps/track-10_O";
    let mut scene = load_stage(&root, &StageLoadOptions::new(stage_spec)).expect("load track-10_O");
    assert!(
        scene.start_clock_matrix.is_some(),
        "track-10_O must resolve START_CLOCK InteractiveObject matrix"
    );
    assert!(
        scene.stage_animated_placements.len() >= 100,
        "track-10_O must decode >=100 LBS (2, 0x0e) animated placements, got {}",
        scene.stage_animated_placements.len()
    );

    let mut car_opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
    car_opts.dynamic_car = true;
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load XSARA + interior crew");

    let start_y = scene.start_pose.position.y;
    let trackside_spawned = spawn_stage_start_marshals(&root, &mut scene, |_x, _z, y| {
        if y.is_finite() { y } else { start_y }
    });
    assert!(
        trackside_spawned >= 15,
        "expected >=15 stage-authored trackside characters from LBS (2,0x0e) + Scripts.rbz, got {trackside_spawned}"
    );

    let mut renderer = Renderer::new_headless(&scene).expect("init P4P2 renderer");
    assert!(renderer.has_start_clock(), "renderer must bind START_CLOCK");
    assert!(
        renderer.start_clock_shipped_dds_loaded(),
        "renderer must load shipped Textures/start_clock_digits.dds"
    );
    assert_eq!(
        renderer.crew_character_count(),
        2,
        "expected both interior Driver (Richard) and CoDriver (Robert)"
    );

    let body_mat = scene.car_initial_body_matrix;
    renderer.set_vehicle_pose(body_mat, [0.0; 4], [0.0; 4], [0.0; 4]);
    renderer.set_steering_wheel_angle(0.0);
    renderer.set_driver_anim_input(DriverAnimInput {
        steer_wheel_angle_rad: 0.0,
        gear_shift_timer_s: 0.0,
        handbrake_01: 0.0,
        shake_accel_local: [0.0; 3],
    });
    renderer.update_animated_characters(1.2);
    assert!(
        renderer.triggered_character_count() >= 1,
        "nearby trackside reactive characters should trigger from car proximity"
    );

    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders");
    let _ = std::fs::create_dir_all(&out_dir);
    let (w, h) = (960u32, 540u32);
    let aspect = w as f32 / h as f32;

    // 1. 3D Stage-Start Countdown Clock: RED countdown (00:05:00) vs GREEN GO! (00:01:42)
    let clock_mat = scene.start_clock_matrix.expect("start clock matrix");
    let clock_pos = clock_mat.w_axis.truncate();
    let clock_front = glam::Mat3::from_mat4(clock_mat)
        .mul_vec3(Vec3::NEG_Z)
        .normalize_or(Vec3::NEG_Z);
    let clock_cam = Camera::look_at(
        clock_pos + clock_front * 2.35 + Vec3::Y * 0.25,
        clock_pos + Vec3::Y * 0.16,
        46.0,
    );
    renderer.set_hud(None);
    renderer.set_start_clock_state(StartClockDisplayState::from_seconds(5.0, false));
    let clock_red = renderer
        .render_to_rgba8(w, h, &clock_cam)
        .expect("render start clock red");
    let _ = rbr_render::save_png(out_dir.join("p4p2_start_clock_countdown.png"), w, h, &clock_red);

    renderer.set_start_clock_state(StartClockDisplayState::from_seconds(1.42, true));
    let clock_green = renderer
        .render_to_rgba8(w, h, &clock_cam)
        .expect("render start clock green");
    let _ = rbr_render::save_png(out_dir.join("p4p2_start_clock_go.png"), w, h, &clock_green);
    let clock_diff_px = count_diff_pixels(&clock_red, &clock_green, 18);
    assert!(
        clock_diff_px > 2_500,
        "3D START_CLOCK digits & red/green launch light must visibly change on GO! (diff={clock_diff_px}px)"
    );

    // 2. Driver-Eye Cockpit Camera: Authentic WRC Digidash + Minidash + Driver Hide
    let digi = Arc::new(load_digidash_layout(&root, 1280));
    let mini = Arc::new(load_minidash_layout(&root, 1280));
    let shift = Vec3::Y * scene.car_ground_offset_y;
    let cockpit_cam = if let Some(def) = scene.car_ini.as_ref().and_then(|c| c.internal) {
        let eye = body_mat.transform_point3(Vec3::from(def.pos) + shift);
        let tgt = body_mat.transform_point3(Vec3::from(def.target) + shift);
        Camera::look_at(eye, tgt, def.widescreen_fov_x_deg(aspect))
    } else {
        let pos = scene.start_pose.position;
        let fwd = scene.start_pose.forward.normalize_or(Vec3::Z);
        Camera::look_at(pos + Vec3::Y * 1.12, pos + fwd * 25.0 + Vec3::Y * 0.9, 72.0)
    };

    let make_hud = |mode: HudDashMode| HudState {
        stage_name: "KAIHUAVAARA".to_string(),
        surface_name: "SNOW".to_string(),
        race_time_text: "00:14.82".to_string(),
        penalty_text: None,
        progress_01: 0.18,
        distance_remaining_m: 4120.0,
        distance_driven_m: 910.0,
        speed_kmh: 118.0,
        speed_mps: None,
        engine_rpm: 6750.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.84,
        turbo_pressure_pa: None,
        engine_temp_c: 94.0,
        gear_label: "4".to_string(),
        auto_shift: false,
        throttle: 0.92,
        brake: 0.0,
        handbrake: 0.0,
        steer: 0.28,
        ffb_output: 0.42,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "COCKPIT".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: mode,
        warnings: HudWarnings {
            coolant: rbr_render::HudLampState::Warn,
            oil_pressure: rbr_render::HudLampState::Critical,
            ..HudWarnings::default()
        },
        digidash_layout: Some(Arc::clone(&digi)),
        minidash_layout: Some(Arc::clone(&mini)),
        mechanical_alert: None,
        pause_menu: None,
        stage_results: None,
        pacenote: Some(HudPacenoteDisplay {
            short_code: "L4".to_string(),
            label: "FOUR LEFT LONG".to_string(),
            distance_ahead_m: 65.0,
            next_gap_m: Some(120),
            severity: HudNoteSeverity::Medium,
            direction: HudNoteDirection::Left,
            ..HudPacenoteDisplay::default()
        }),
        banner: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
    };

    renderer.set_hide_driver_in_cockpit(true);
    renderer.set_hud(Some(make_hud(HudDashMode::Digidash)));
    let cockpit_digi = renderer
        .render_to_rgba8(w, h, &cockpit_cam)
        .expect("render cockpit digidash");
    let _ = rbr_render::save_png(out_dir.join("p4p2_cockpit_digidash.png"), w, h, &cockpit_digi);

    renderer.set_hud(Some(make_hud(HudDashMode::Minidash)));
    let cockpit_mini = renderer
        .render_to_rgba8(w, h, &cockpit_cam)
        .expect("render cockpit minidash");
    let _ = rbr_render::save_png(out_dir.join("p4p2_cockpit_minidash.png"), w, h, &cockpit_mini);
    let mode_diff_px = count_diff_pixels(&cockpit_digi, &cockpit_mini, 14);
    assert!(
        mode_diff_px > 5_000,
        "switching Digidash -> Minidash must visibly change frame (diff={mode_diff_px}px)"
    );

    // 3. Exterior 3/4 View showing Interior Driver & Co-Driver Crew + Start Clock + Trackside Marshals
    renderer.set_hide_driver_in_cockpit(false);
    renderer.set_hud(None);
    let car_pos = scene.start_pose.position;
    let car_fwd = Vec3::new(scene.start_pose.forward.x, 0.0, scene.start_pose.forward.z)
        .normalize_or(Vec3::Z);
    let car_right = Vec3::Y.cross(car_fwd).normalize_or(Vec3::X);
    let crew_cam = Camera::look_at(
        car_pos + car_fwd * 2.9 + car_right * 2.2 + Vec3::Y * 1.45,
        car_pos + car_fwd * 0.2 + Vec3::Y * 0.85,
        52.0,
    );
    let crew_normal = renderer
        .render_to_rgba8(w, h, &crew_cam)
        .expect("render exterior crew normal");
    let _ = rbr_render::save_png(
        out_dir.join("p4p2_exterior_crew_and_marshals.png"),
        w,
        h,
        &crew_normal,
    );

    // Shift gear (`LM_Driver.ini` frames 15..25) and verify interior driver visibly animates!
    renderer.set_driver_anim_input(DriverAnimInput {
        steer_wheel_angle_rad: -0.6,
        gear_shift_timer_s: 0.25,
        handbrake_01: 0.0,
        shake_accel_local: [0.0; 3],
    });
    renderer.update_animated_characters(1.5);
    let crew_shift = renderer
        .render_to_rgba8(w, h, &crew_cam)
        .expect("render exterior crew gearshift");
    let crew_anim_diff = count_diff_pixels(&crew_normal, &crew_shift, 10);
    assert!(
        crew_anim_diff > 50,
        "LM_Driver.ini gearshift + steering animation must visibly move interior crew (diff={crew_anim_diff}px)"
    );

    eprintln!(
        "  [P4P2 GPU]: start_clock_diff={clock_diff_px}px (shipped_dds=true) | digi_vs_mini_diff={mode_diff_px}px | crew=2 (anim_diff={crew_anim_diff}px) | trackside_spawned={trackside_spawned} triggered={}",
        renderer.triggered_character_count(),
    );
}

#[test]
fn p4p4_pause_menu_post_stage_results_and_mouse_hit_testing_gpu() {
    use rbr_render::{
        HudDashMode, HudState, HudWarnings, MenuCarItem, MenuFocusPane, MenuHit, MenuOverlayState,
        MenuStageItem, MenuTab, MenuTone, PauseMenuOverlay, PostStageResultsOverlay,
        menu_hit_test, pause_menu_hit_test,
    };

    let (w, h) = (1280u32, 720u32);
    // 1. Verify exact mouse hit-testing on top 6 tabs, stage rows, car rows, footer, and pause modal!
    let menu_state = MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: vec![
            MenuStageItem {
                name: "HARWOOD FOREST".to_string(),
                surface: "GRAVEL".to_string(),
                length_text: "6.0 KM".to_string(),
                is_btb: false,
                pb_text: None,
            },
            MenuStageItem {
                name: "BAREYO".to_string(),
                surface: "TARMAC".to_string(),
                length_text: "9.2 KM".to_string(),
                is_btb: true,
                pb_text: Some("PB 04:12.00".to_string()),
            },
        ],
        cars: vec![MenuCarItem {
            name: "124 ABARTH RGT".to_string(),
            tag: "NGP7".to_string(),
        }],
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Stages,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: true,
        has_pb_replay: false,
        status_message: None,
        hovered_tab: Some(MenuTab::Controls),
        hovered_row: Some((MenuFocusPane::Stages, 1)),
        panel: None,
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };
    // Tab 5 (`Controls`, index 4 of 6) sits around x = 860, y = 85 in 1280x720.
    assert_eq!(menu_hit_test((w, h), (860.0, 85.0), &menu_state), MenuHit::Tab(MenuTab::Controls));
    // Stage row 1 (`BAREYO`) sits around x = 220, y = 188.
    assert_eq!(menu_hit_test((w, h), (220.0, 188.0), &menu_state), MenuHit::StageRow(1));
    // Car row 0 sits in right column around x = 820, y = 158.
    assert_eq!(menu_hit_test((w, h), (820.0, 158.0), &menu_state), MenuHit::CarRow(0));
    // Pause modal row 0 (`RESUME STAGE`) sits centered around x = 640, y = 278.
    assert_eq!(pause_menu_hit_test((w, h), (640.0, 278.0), 6), Some(0));
    assert_eq!(pause_menu_hit_test((w, h), (640.0, 318.0), 6), Some(1));
    assert_eq!(pause_menu_hit_test((w, h), (10.0, 10.0), 6), None);

    // 2. Render Pause Menu modal and Post-Stage Results overlay on real Metal GPU and verify pixel diffs!
    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 2.0, -5.0), Vec3::ZERO, 60.0);

    let base_hud = HudState {
        stage_name: "HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "02:34.18".to_string(),
        penalty_text: None,
        progress_01: 1.0,
        distance_remaining_m: 0.0,
        distance_driven_m: 6012.0,
        speed_kmh: 0.0,
        speed_mps: None,
        engine_rpm: 1100.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.0,
        turbo_pressure_pa: None,
        engine_temp_c: 92.0,
        gear_label: "N".to_string(),
        auto_shift: true,
        throttle: 0.0,
        brake: 0.0,
        handbrake: 0.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "CHASE".to_string(),
        input_label: "KB".to_string(),
        audio_label: "LIVE".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pacenote: None,
        banner: None,
        pause_menu: None,
        stage_results: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
    };

    renderer.set_hud(Some(base_hud.clone()));
    let frame_clean = renderer.render_to_rgba8(640, 360, &cam).expect("render clean hud");

    let mut pause_hud = base_hud.clone();
    pause_hud.pause_menu = Some(PauseMenuOverlay {
        stage_name: "HARWOOD FOREST".to_string(),
        subtitle: "124 ABARTH RGT | TIME 02:34.18 | DMG 8%".to_string(),
        items: vec![
            "RESUME STAGE".to_string(),
            "RESTART STAGE".to_string(),
            "CALL FOR HELP (+10S)".to_string(),
            "CONTROLS & KEYBINDINGS".to_string(),
            "STAGE & CAR LAUNCHER".to_string(),
            "RETIRE / EXIT".to_string(),
        ],
        selected: 0,
        hovered: Some(1),
        center_menu_4_3: false,
        retail_style: false,
        options_panel: None,
    });
    renderer.set_hud(Some(pause_hud));
    let frame_pause = renderer.render_to_rgba8(640, 360, &cam).expect("render pause modal");

    let mut results_hud = base_hud;
    results_hud.stage_results = Some(PostStageResultsOverlay {
        title: "STAGE COMPLETE // CHAMPIONSHIP".to_string(),
        stage_name: "HARWOOD FOREST".to_string(),
        mode_badges: Vec::new(),
        raw_time: "02:34.18".to_string(),
        penalties: "+10.0S".to_string(),
        total_time: "02:44.18".to_string(),
        split1: "00:51.02".to_string(),
        split2: "01:44.90".to_string(),
        max_speed: "154 KM/H".to_string(),
        standings_title: "OVERALL RALLY STANDINGS".to_string(),
        standings_rows: vec![
            (" 1. MULLIGATAWNY".to_string(), "02:44.18".to_string(), MenuTone::Heading),
            (" 2. R. BURNS".to_string(), "02:47.05".to_string(), MenuTone::Normal),
            (" 3. A. RIVAL".to_string(), "DNF".to_string(), MenuTone::Danger),
        ],
        bulletins: vec![
            "BULL_ACCIDENT: A. RIVAL RETIRED AFTER OFF IN MIDDLE SECTION".to_string(),
        ],
        footer_hint: "[ENTER] CONTINUE TO MENU   [R] RESTART STAGE".to_string(),
        center_menu_4_3: false,
        retail_style: false,
    });
    renderer.set_hud(Some(results_hud));
    let frame_results = renderer.render_to_rgba8(640, 360, &cam).expect("render stage results");

    let pause_diff = count_diff_pixels(&frame_clean, &frame_pause, 10);
    let results_diff = count_diff_pixels(&frame_clean, &frame_results, 10);
    let pause_vs_results = count_diff_pixels(&frame_pause, &frame_results, 10);
    assert!(
        pause_diff > 20_000,
        "PauseMenuOverlay must render prominently over stage HUD (diff={pause_diff}px)"
    );
    assert!(
        results_diff > 20_000,
        "PostStageResultsOverlay must render prominently over stage HUD (diff={results_diff}px)"
    );
    assert!(
        pause_vs_results > 5_000,
        "PauseMenuOverlay and PostStageResultsOverlay must be visually distinct (diff={pause_vs_results}px)"
    );
}

#[test]
fn batch2_rh4_clearing_hud_behind_menu_renders_footer_cleanly_at_1080p() {
    use rbr_render::{
        HudBannerDisplay, HudBannerKind, HudDashMode, HudNoteDirection, HudNoteSeverity,
        HudPacenoteDisplay, HudState, HudWarnings, MenuDetailLine, MenuFocusPane, MenuOverlayState,
        MenuPanelRow, MenuPanelView, MenuTab, MenuTone, PostStageResultsOverlay,
    };

    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("init headless renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 2.0, -5.0), Vec3::ZERO, 60.0);

    let left_rows: Vec<MenuPanelRow> = (0..15)
        .map(|i| MenuPanelRow {
            label: format!("SS{:02} HARWOOD FOREST LONG STAGE DESCRIPTION LINE", i + 1),
            value_text: format!("GRAVEL | 6.1 KM | PB 03:{:02}.45", 10 + i),
            badge: Some("DRY".to_string()),
            badge_tone: MenuTone::Accent,
            bar_01: Some(0.5),
            checked: Some(i % 2 == 0),
        })
        .collect();
    let right_lines: Vec<MenuDetailLine> = (0..12)
        .map(|i| MenuDetailLine {
            left: format!("SPEC ROW {:02}", i + 1),
            right: format!("DETAILED METADATA VALUE {:02}", i + 1),
            tone: MenuTone::Normal,
        })
        .collect();
    let menu = MenuOverlayState {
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
        status_message: Some("LOAD FAILED: TEST STATUS FOOTER VISIBILITY".to_string()),
        hovered_tab: None,
        hovered_row: None,
        panel: Some(MenuPanelView {
            header_right: "PROFILE: MULLIGATAWNY | CHAMPIONSHIP".to_string(),
            left_title: "SELECT RALLY STAGE (15 VISIBLE)".to_string(),
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            left_rows,
            selected_row: 3,
            right_title: "STAGE & VEHICLE SUMMARY".to_string(),
            right_lines,
            right_gauge: Some(("SERVICE CLOCK".to_string(), 0.75, MenuTone::Good)),
            footer_summary: "RALLY 1 // 6 STAGES // CHAMPIONSHIP STANDINGS ACTIVE".to_string(),
            footer_actions: "[ENTER] LAUNCH STAGE   [TAB] RESUME   [ESC] CLOSE".to_string(),
        }),
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };

    let heavy_results_hud = HudState {
        stage_name: "HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "02:44.18".to_string(),
        penalty_text: Some("+10S PEN".to_string()),
        progress_01: 1.0,
        distance_remaining_m: 0.0,
        distance_driven_m: 6100.0,
        speed_kmh: 0.0,
        speed_mps: None,
        engine_rpm: 1200.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.0,
        turbo_pressure_pa: None,
        engine_temp_c: 94.0,
        gear_label: "N".to_string(),
        auto_shift: true,
        throttle: 0.0,
        brake: 0.0,
        handbrake: 1.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: true,
        call_for_help_penalty_s: 20.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "CHASE".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: Some("PUNCTURE [LF] - STOP & CHANGE TYRE".to_string()),
        pacenote: Some(HudPacenoteDisplay {
            short_code: "3L".to_string(),
            label: "THREE LEFT TIGHTENS DON'T CUT".to_string(),
            distance_ahead_m: 80.0,
            next_gap_m: Some(50),
            severity: HudNoteSeverity::Medium,
            direction: HudNoteDirection::Left,
            ..HudPacenoteDisplay::default()
        }),
        banner: Some(HudBannerDisplay {
            title: "STAGE FINISH".to_string(),
            subtitle: "NEW PERSONAL BEST RECORDED".to_string(),
            kind: HudBannerKind::Finish,
        }),
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
        pause_menu: None,
        stage_results: Some(PostStageResultsOverlay {
            title: "STAGE COMPLETE // CHAMPIONSHIP".to_string(),
            stage_name: "HARWOOD FOREST".to_string(),
            mode_badges: Vec::new(),
            raw_time: "02:34.18".to_string(),
            penalties: "+10.0S".to_string(),
            total_time: "02:44.18".to_string(),
            split1: "00:51.02".to_string(),
            split2: "01:44.90".to_string(),
            max_speed: "154 KM/H".to_string(),
            standings_title: "OVERALL RALLY STANDINGS".to_string(),
            standings_rows: (0..8)
                .map(|i| {
                    (
                        format!("{:2}. DRIVER NAME {:02}", i + 1, i + 1),
                        format!("02:{:02}.18", 44 + i),
                        MenuTone::Normal,
                    )
                })
                .collect(),
            bulletins: vec![
                "BULL_ACCIDENT: RIVAL RETIRED IN SECTOR TWO".to_string(),
                "SERVICE PARK AVAILABLE NEXT LEG".to_string(),
            ],
            footer_hint: "[ENTER] CONTINUE TO MENU   [R] RESTART STAGE".to_string(),
            center_menu_4_3: false,
            retail_style: false,
        }),
    };

    renderer.set_hud(None);
    renderer.set_menu(Some(menu.clone()));
    let frame_clean_menu = renderer
        .render_to_rgba8(1920, 1080, &cam)
        .expect("render clean 1080p menu");

    // Simulate stale HUD left behind menu, then clearing HUD via `set_hud(None)`.
    renderer.set_hud(Some(heavy_results_hud));
    renderer.set_menu(Some(menu.clone()));
    let frame_stale_hud = renderer
        .render_to_rgba8(1920, 1080, &cam)
        .expect("render menu with stale hud");
    assert_eq!(
        count_diff_pixels(&frame_clean_menu, &frame_stale_hud, 0),
        0,
        "active Launcher Menu must suppress stale HUD & stage_results pixel-for-pixel even before set_hud(None)"
    );

    renderer.set_hud(None);
    renderer.set_menu(Some(menu));
    let frame_after_clear = renderer
        .render_to_rgba8(1920, 1080, &cam)
        .expect("render 1080p menu after set_hud(None)");

    assert_eq!(
        count_diff_pixels(&frame_clean_menu, &frame_after_clear, 0),
        0,
        "clearing HUD behind Launcher Menu must match clean menu render pixel-for-pixel at 1080p"
    );
    // Confirm the bottom footer/status strip actually rendered bright text glyphs.
    let footer_bright_px = (960..1080)
        .flat_map(|y| (0..1920).map(move |x| (x, y)))
        .filter(|&(x, y)| {
            let idx = (y * 1920 + x) * 4;
            let r = frame_after_clear[idx];
            let g = frame_after_clear[idx + 1];
            let b = frame_after_clear[idx + 2];
            r > 150 || g > 150 || b > 150
        })
        .count();
    assert!(
        footer_bright_px > 400,
        "menu footer/status glyphs must render cleanly at 1080p without overflowing MAX_HUD_QUADS (bright_px={footer_bright_px})"
    );
}

#[test]
fn batch2_rh5_clear_effects_resets_triggered_characters_and_break_skid_anchors_stops_jump_bridge() {
    use rbr_render::{EffectSurfaceKind, WheelEffectInput, spawn_stage_start_marshals};

    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Maps/track-10_O.lbs").is_file() {
        return;
    }

    let mut scene =
        load_stage(&root, &StageLoadOptions::new("Maps/track-10_O")).expect("load track-10_O");
    let mut car_opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
    car_opts.dynamic_car = true;
    load_car_into_scene(&root, &car_opts, &mut scene).expect("load XSARA");
    let start_y = scene.start_pose.position.y;
    let spawned = spawn_stage_start_marshals(&root, &mut scene, |_x, _z, y| {
        if y.is_finite() { y } else { start_y }
    });
    assert!(spawned >= 1);

    let mut renderer = Renderer::new_headless(&scene).expect("init renderer");
    renderer.set_vehicle_pose(scene.car_initial_body_matrix, [0.0; 4], [0.0; 4], [0.0; 4]);
    renderer.update_animated_characters(5.0);
    assert!(
        renderer.triggered_character_count() >= 1,
        "nearby trackside character should trigger at t=5.0"
    );

    renderer.clear_effects();
    assert_eq!(
        renderer.triggered_character_count(),
        0,
        "clear_effects() must reset triggered_elapsed_s on all animated characters"
    );
    // After restart (`t = 0.1 < 5.0`), character must re-trigger cleanly instead of stalling.
    renderer.update_animated_characters(0.1);
    assert!(
        renderer.triggered_character_count() >= 1,
        "character must re-trigger at t=0.1 after clear_effects()"
    );
    renderer.reset_triggered_characters();
    assert_eq!(renderer.triggered_character_count(), 0);

    // Skidmark anchor break across a 2.5 m grounded teleport (CFH/spectator recovery).
    let make_wheels = |z: f32| -> [WheelEffectInput; 4] {
        std::array::from_fn(|i| {
            let x = if i % 2 == 0 { -0.8 } else { 0.8 };
            WheelEffectInput {
                grounded: true,
                contact_pos: Vec3::new(x, 0.0, z),
                contact_normal: Vec3::Y,
                spray_origin: Vec3::new(x, 0.2, z),
                velocity: Vec3::new(0.0, 0.0, 22.0),
                slip_ratio: 0.75,
                slip_angle: 0.25,
                normal_load: 4200.0,
                tyre_width: 0.22,
                surface: EffectSurfaceKind::Tarmac,
                water_depth_m: 0.0,
                ..Default::default()
            }
        })
    };

    renderer.update_effects(&make_wheels(0.0), 1.0 / 60.0);
    renderer.update_effects(&make_wheels(1.0), 1.0 / 60.0);
    renderer.update_effects(&make_wheels(2.0), 1.0 / 60.0);
    let (skids_before_jump, _) = renderer.effect_counts();
    assert!(
        skids_before_jump >= 4,
        "expected skidmark quads before jump, got {skids_before_jump}"
    );

    renderer.break_skid_anchors();
    // Teleport 2.5 m (<= 4.0 m max ribbon threshold): must re-anchor without bridging across air.
    renderer.update_effects(&make_wheels(4.5), 1.0 / 60.0);
    let (skids_at_landing, _) = renderer.effect_counts();
    assert_eq!(
        skids_at_landing, skids_before_jump,
        "break_skid_anchors() must prevent bridging a 2.5 m grounded jump"
    );

    // Subsequent continuous roll from the new anchor resumes normal skid emission.
    renderer.update_effects(&make_wheels(5.5), 1.0 / 60.0);
    let (skids_after_roll, _) = renderer.effect_counts();
    assert!(
        skids_after_roll > skids_at_landing,
        "normal skidmarks must resume after re-anchoring (before={skids_at_landing}, after={skids_after_roll})"
    );
}

#[test]
fn fast_s5r1_render_fixes_headlight_flares_menu_hud_suppression_and_dynamic_quads() {
    use std::sync::Arc;

    use rbr_formats::digidash::MinidashLayout;
    use rbr_formats::ini::{CarLightFlareDef, CarLightKind};
    use rbr_render::{
        HudDashMode, HudState, HudWarnings, MenuDetailLine, MenuFocusPane, MenuOverlayState,
        MenuPanelRow, MenuPanelView, MenuTab, MenuTone, VehicleLightState,
    };

    // 1. Headlight flares attenuate and extinguish cleanly per side under `set_headlight_damage`.
    let mut scene = SceneData::new();
    scene.car_light_flares = vec![
        CarLightFlareDef {
            id: 0,
            kind: CarLightKind::Headlight,
            pos: [0.65, 0.65, -2.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 0.96, 0.86],
            size: 0.35,
            car_part: "light_lf".to_string(),
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        },
        CarLightFlareDef {
            id: 1,
            kind: CarLightKind::Headlight,
            pos: [-0.65, 0.65, -2.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 0.96, 0.86],
            size: 0.35,
            car_part: "light_rf".to_string(),
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        },
    ];
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_night_dusk(1.0);
    renderer.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    let front_cam = Camera::look_at(Vec3::new(0.0, 0.75, -5.5), Vec3::new(0.0, 0.65, -2.0), 50.0);

    renderer.set_headlight_damage(0.0, 0.0);
    let intact_rgba = renderer.render_to_rgba8(320, 180, &front_cam).expect("intact flares");
    let intact_flares = renderer.last_flare_quad_count();
    assert_eq!(intact_flares, 2, "both intact headlight flares must emit");

    renderer.set_headlight_damage(1.0, 0.0);
    let left_smashed_rgba = renderer
        .render_to_rgba8(320, 180, &front_cam)
        .expect("left smashed flare");
    let left_smashed_flares = renderer.last_flare_quad_count();
    assert_eq!(
        left_smashed_flares, 1,
        "smashing left headlamp must drop active flare count from 2 to 1"
    );
    assert!(
        count_diff_pixels(&intact_rgba, &left_smashed_rgba, 15) > 20,
        "smashing left headlamp must visibly remove the left headlight flare corona"
    );

    renderer.set_headlight_damage(1.0, 1.0);
    let _both_smashed = renderer
        .render_to_rgba8(320, 180, &front_cam)
        .expect("both smashed flares");
    assert_eq!(
        renderer.last_flare_quad_count(),
        0,
        "smashing both headlamps must extinguish all headlight flares"
    );
    renderer.set_headlight_damage(0.0, 0.0);

    // 3. `HudRenderer` suppresses `hud` automatically when `menu.is_some()`, even without `set_hud(None)`.
    let minidash_hud = HudState {
        stage_name: "HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "01:12.34".to_string(),
        penalty_text: Some("+10S".to_string()),
        progress_01: 0.45,
        distance_remaining_m: 3200.0,
        distance_driven_m: 2800.0,
        speed_kmh: 118.0,
        speed_mps: None,
        engine_rpm: 6800.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.65,
        turbo_pressure_pa: None,
        engine_temp_c: 94.0,
        gear_label: "4".to_string(),
        auto_shift: false,
        throttle: 0.85,
        brake: 0.0,
        handbrake: 0.0,
        steer: -0.15,
        ffb_output: 0.35,
        off_track: true,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "COCKPIT".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: HudDashMode::Minidash,
        warnings: HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: Some(Arc::new(MinidashLayout::default_1280())),
        mechanical_alert: Some("RADIATOR LEAK".to_string()),
        pacenote: None,
        banner: None,
        pause_menu: None,
        stage_results: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
    };

    let simple_menu = MenuOverlayState {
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
        status_message: Some("READY TO LAUNCH".to_string()),
        hovered_tab: None,
        hovered_row: None,
        panel: None,
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };

    renderer.set_hud(None);
    renderer.set_menu(Some(simple_menu.clone()));
    let menu_only = renderer.render_to_rgba8(640, 360, &front_cam).expect("menu only");
    let menu_only_quads = renderer.last_hud_quad_count();

    renderer.set_hud(Some(minidash_hud));
    renderer.set_menu(Some(simple_menu));
    let menu_with_stale_hud = renderer
        .render_to_rgba8(640, 360, &front_cam)
        .expect("menu with stale hud");
    assert_eq!(
        renderer.last_hud_quad_count(),
        menu_only_quads,
        "menu.is_some() must suppress HUD quad emission completely"
    );
    assert_eq!(
        count_diff_pixels(&menu_only, &menu_with_stale_hud, 0),
        0,
        "menu with stale HudState must match clean menu pixel-for-pixel"
    );

    // 4. `HudRenderer` grows vertex/index buffers dynamically above 4096 quads without clipping the footer.
    let dense_rows: Vec<MenuPanelRow> = (0..40)
        .map(|i| MenuPanelRow {
            label: format!("STAGE {:02} VERY DENSE TEXT ROW FOR QUAD OVERFLOW TEST", i + 1),
            value_text: format!("GRAVEL DRY 6.5KM PB 03:{:02}.99", i % 60),
            badge: Some("RSF".to_string()),
            badge_tone: MenuTone::Accent,
            bar_01: Some(0.6),
            checked: Some(true),
        })
        .collect();
    let dense_details: Vec<MenuDetailLine> = (0..50)
        .map(|i| MenuDetailLine {
            left: format!("TELEMETRY METRIC CHANNEL {:02} DESCRIPTION DETAIL LABEL INFO", i + 1),
            right: format!("VALUE {:02}.50 NM / 100.0% ACTIVE STATUS METRIC DATA", i + 1),
            tone: MenuTone::Normal,
        })
        .collect();
    let dense_menu = MenuOverlayState {
        active_tab: MenuTab::Garage,
        stages: Vec::new(),
        cars: Vec::new(),
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Stages,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: false,
        has_pb_replay: false,
        status_message: Some("STATUS FOOTER MUST STILL RENDER ABOVE 4096 QUADS".to_string()),
        hovered_tab: None,
        hovered_row: None,
        panel: Some(MenuPanelView {
            header_right: "PROFILE: MULLIGATAWNY // DYNAMIC QUAD GROWTH TEST".to_string(),
            left_title: "DENSE LIST (EXCEEDS 4096 QUADS)".to_string(),
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            left_rows: dense_rows,
            selected_row: 0,
            right_title: "DENSE DETAILS (EXCEEDS 4096 QUADS)".to_string(),
            right_lines: dense_details,
            right_gauge: Some(("BUFFER GROWTH GAUGE".to_string(), 0.9, MenuTone::Good)),
            footer_summary: "FOOTER SUMMARY VISIBLE PAST QUAD 4096".to_string(),
            footer_actions: "[ENTER] CONFIRM   [ESC] BACK".to_string(),
        }),
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    };

    renderer.set_hud(None);
    renderer.set_menu(Some(dense_menu));
    // 4K / Retina resolution (`3840x2160`, scale clamped to 2.25) exposes more rows/characters
    // simultaneously, exceeding the initial 4096-quad GPU buffer and exercising dynamic growth.
    let dense_rgba = renderer
        .render_to_rgba8(3840, 2160, &front_cam)
        .expect("render >4096 quad dense menu");
    let emitted = renderer.last_hud_quad_count();
    let cap = renderer.hud_quad_capacity();
    assert!(
        emitted > 4096 && cap >= emitted,
        "HudRenderer must emit and grow GPU capacity past 4096 quads (emitted={emitted}, cap={cap})"
    );
    // Verify the bottom footer strip (emitted last, well after quad #4096) rendered bright glyphs.
    let footer_bright_px = (1960..2160)
        .flat_map(|y| (0..3840).map(move |x| (x, y)))
        .filter(|&(x, y)| {
            let idx = (y * 3840 + x) * 4;
            dense_rgba[idx] > 150 || dense_rgba[idx + 1] > 150 || dense_rgba[idx + 2] > 150
        })
        .count();
    assert!(
        footer_bright_px > 800,
        "footer glyphs emitted past quad #4096 must render cleanly (bright_px={footer_bright_px})"
    );

    // L12: After dynamic growth > 4096, shrinking back to a light HUD must render cleanly without
    // stale buffer residue, and an active launcher menu must simultaneously suppress `pause_menu`,
    // `stage_results`, and `virtual_mirror`.
    use rbr_render::{MenuCarItem, MenuStageItem, PauseMenuOverlay, PostStageResultsOverlay};
    let clean_menu = MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        focus: MenuFocusPane::Stages,
        stages: vec![MenuStageItem {
            name: "HARWOOD FOREST".to_string(),
            surface: "GRAVEL".to_string(),
            length_text: "6.0 KM".to_string(),
            is_btb: false,
            pb_text: None,
        }],
        selected_stage: 0,
        cars: vec![MenuCarItem {
            name: "XSARA WRC".to_string(),
            tag: "WRC".to_string(),
        }],
        selected_car: 0,
        condition_label: "DRY".to_string(),
        ghost_enabled: false,
        countdown_enabled: true,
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
    renderer.set_hud(None);
    renderer.set_menu(Some(clean_menu.clone()));
    let frame_menu_only = renderer
        .render_to_rgba8(1280, 720, &front_cam)
        .expect("render clean menu after quad growth");
    assert!(
        renderer.last_hud_quad_count() < 1500 && renderer.hud_quad_capacity() >= cap,
        "shrunk menu must emit fewer quads while reusing grown buffer cleanly"
    );

    let noisy_hud = HudState {
        stage_name: "HARWOOD".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "01:02.34".to_string(),
        penalty_text: None,
        progress_01: 0.5,
        distance_remaining_m: 1200.0,
        distance_driven_m: 1200.0,
        speed_kmh: 100.0,
        speed_mps: None,
        engine_rpm: 6000.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.5,
        turbo_pressure_pa: None,
        engine_temp_c: 90.0,
        gear_label: "3".to_string(),
        auto_shift: false,
        throttle: 0.5,
        brake: 0.0,
        handbrake: 0.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: true,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "COCKPIT".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: Some("PUNCTURE".to_string()),
        pacenote: None,
        banner: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
        pause_menu: Some(PauseMenuOverlay {
            stage_name: "HARWOOD".to_string(),
            subtitle: "PAUSED".to_string(),
            items: vec!["RESUME".to_string(), "QUIT".to_string()],
            selected: 0,
            hovered: None,
            center_menu_4_3: false,
            retail_style: false,
            options_panel: None,
        }),
        stage_results: Some(PostStageResultsOverlay {
            title: "FINISHED".to_string(),
            stage_name: "HARWOOD".to_string(),
            mode_badges: Vec::new(),
            raw_time: "01:02.34".to_string(),
            penalties: "0.0S".to_string(),
            total_time: "01:02.34".to_string(),
            split1: "00:30.00".to_string(),
            split2: "00:45.00".to_string(),
            max_speed: "140 KM/H".to_string(),
            standings_title: "STANDINGS".to_string(),
            standings_rows: vec![("1. DRIVER".to_string(), "01:02.34".to_string(), MenuTone::Good)],
            bulletins: Vec::new(),
            footer_hint: "[ENTER]".to_string(),
            center_menu_4_3: false,
            retail_style: false,
        }),
    };
    renderer.set_hud(Some(noisy_hud));
    renderer.set_menu(Some(clean_menu));
    let frame_menu_suppressed = renderer
        .render_to_rgba8(1280, 720, &front_cam)
        .expect("render menu with pause/results suppressed");
    assert_eq!(
        count_diff_pixels(&frame_menu_only, &frame_menu_suppressed, 0),
        0,
        "menu.is_some() must suppress pause_menu and stage_results pixel-for-pixel"
    );
}

#[test]
fn fast_s6_1_btb_four_uv_channels_sample_independently_on_gpu() {
    // Use a single 2x2 split texture where each quadrant has a distinct color:
    //   TL (0.25, 0.25) = Red (255, 0, 0)     -> uv0 (tex0 diffuse)
    //   TR (0.75, 0.25) = Green (0, 255, 0)   -> uv1 (tex1 vert-lerp 2nd diffuse)
    //   BL (0.25, 0.75) = White (255, 255, 255) -> uv2 (tex2 multiply = 1.0) vs dark
    //   BR (0.75, 0.75) = Blue (0, 0, 255)    -> uv3 (tex3 additive = +blue)
    let mut split_rgba = Vec::with_capacity(4 * 4 * 4);
    for y in 0..4u32 {
        for x in 0..4u32 {
            let px = match (x >= 2, y >= 2) {
                (false, false) => [255u8, 0, 0, 255],     // TL: red
                (true, false) => [0, 255, 0, 255],        // TR: green
                (false, true) => [255, 255, 255, 255],    // BL: white
                (true, true) => [0, 0, 255, 255],         // BR: blue
            };
            split_rgba.extend_from_slice(&px);
        }
    }

    let mut scene = SceneData::new();
    let tex_idx = scene.textures.len();
    scene.textures.push(TextureAsset::Rgba8 {
        name: "split_4quad".to_string(),
        width: 4,
        height: 4,
        data: split_rgba,
    });

    // Horizontal ground quad with blend=0.5 (mixes tex0=red + tex1=green), tex2=white (x1.0),
    // and tex3=blue (+blue) via four independent UV coordinates!
    let v_off = scene.vertices.len() as u32;
    let i_off = scene.indices.len() as u32;
    for pos in [
        [-4.0f32, 0.0, -4.0],
        [-4.0, 0.0, 4.0],
        [4.0, 0.0, 4.0],
        [4.0, 0.0, -4.0],
    ] {
        scene.vertices.push(GpuVertex {
            position: pos,
            normal: [0.0, 1.0, 0.0],
            color: [1.0, 1.0, 1.0, 0.5],
            uv0: [0.25, 0.25], // TL -> red
            uv1: [0.75, 0.25], // TR -> green
            uv2: [0.25, 0.75], // BL -> white multiplier
            uv3: [0.75, 0.75], // BR -> blue additive
            weights: [0.0; 2],
        });
    }
    scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::new(-4.0, -0.1, -4.0),
        bounds_max: Vec3::new(4.0, 0.1, 4.0),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: v_off,
        first_index: i_off,
        index_count: 6,
        tex0: tex_idx,
        tex1: Some(tex_idx),
        tex2: Some(tex_idx),
        tex3: Some(tex_idx),
        has_second_tex: true,
        vert_lerp_blend: true,
        btb_shader_mode: BtbShaderMode::MultiplyAdd,
        specular_color: [1.0, 1.0, 1.0],
        alpha_cutout: false,
        alpha_ref: 0.0,
        lit: false,
        is_sky: false,
        emissive_boost: 1.0,
        base_color: [1.0; 4],
        shininess: 0.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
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
        ..DrawSurface::default()
    });

    let mut renderer = Renderer::new_headless(&scene).expect("4-UV GPU renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 6.0, -0.1), Vec3::ZERO, 50.0);
    let rgba = renderer.render_to_rgba8(64, 64, &cam).expect("render 4-UV quad");
    let rgb = mean_center_rgb(&rgba, 64, 64, 8);
    // All three channels must be strongly bright: R (from uv0), G (from uv1), B (from uv3),
    // preserved by white multiplier (from uv2)! Before FAST-S6-1, tex2 and tex3 both sampled uv1
    // (green), yielding B ~ 0 and R ~ 0!
    assert!(
        rgb[0] > 120.0 && rgb[1] > 120.0 && rgb[2] > 180.0,
        "4-UV MultiplyAddVertLerp must sample tex0..tex3 independently via uv0..uv3 (got rgb={rgb:?})"
    );
}

#[test]
fn p6_stage_b_badges_and_deform_invalidation_gpu() {
    use rbr_render::{HudDashMode, HudState, HudWarnings, MenuTone, PostStageResultsOverlay};

    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Cars/ACCENT/ACCENT.sgc").is_file() {
        return;
    }
    let mut scene = SceneData::new();
    let mut opts = CarLoadOptions::new("Cars/ACCENT/ACCENT.sgc");
    opts.tyre = TyreKind::Gravel;
    opts.dynamic_car = true;
    load_car_into_scene(&root, &opts, &mut scene).expect("load ACCENT car");
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 2.2, 6.0), Vec3::new(0.0, 0.7, 0.0), 48.0);

    // 1. Equal-revision car deformation invalidation forces GPU re-upload instead of skipping.
    let mut zones_left = [0.0f32; 64];
    for z in [1, 5, 6, 7] {
        zones_left[z] = 1.0;
    }
    let disp1 = renderer.update_car_deformation(&zones_left, 1);
    assert!(disp1 > 0.0, "initial revision 1 deformation must displace vertices");
    assert_eq!(
        renderer.update_car_deformation(&zones_left, 1),
        0.0,
        "duplicate revision without invalidation must be skipped"
    );
    let mut zones_right = [0.0f32; 64];
    for z in [8, 9, 10] {
        zones_right[z] = 1.0;
    }
    renderer.invalidate_car_deformation();
    let disp2 = renderer.update_car_deformation(&zones_right, 1);
    assert!(
        disp2 > 0.0,
        "invalidate_car_deformation must force GPU re-upload even when restored revision == 1"
    );

    // 2. PostStageResultsOverlay mode_badges (e.g. retirement reason pills) GPU rendering check.
    let clean_hud = HudState {
        stage_name: "HARWOOD FOREST".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "01:12.40".to_string(),
        penalty_text: None,
        progress_01: 0.42,
        distance_remaining_m: 1800.0,
        distance_driven_m: 1300.0,
        speed_kmh: 118.0,
        speed_mps: None,
        engine_rpm: 6200.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.6,
        turbo_pressure_pa: None,
        engine_temp_c: 90.0,
        gear_label: "4".to_string(),
        auto_shift: true,
        throttle: 0.8,
        brake: 0.0,
        handbrake: 0.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "CHASE".to_string(),
        input_label: "KB".to_string(),
        audio_label: "OFF".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pacenote: None,
        banner: None,
        pause_menu: None,
        stage_results: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
    };
    let mut res_clean = clean_hud;
    res_clean.stage_results = Some(PostStageResultsOverlay {
        title: "STAGE COMPLETE // TIMING SHEET".to_string(),
        stage_name: "HARWOOD FOREST".to_string(),
        mode_badges: Vec::new(),
        raw_time: "02:14.20".to_string(),
        penalties: "0.0S".to_string(),
        total_time: "02:14.20".to_string(),
        split1: "00:44.10".to_string(),
        split2: "01:30.50".to_string(),
        max_speed: "152 KM/H".to_string(),
        standings_title: "STAGE BENCHMARKS".to_string(),
        standings_rows: vec![("1. DRIVER".to_string(), "02:14.20".to_string(), MenuTone::Heading)],
        bulletins: Vec::new(),
        footer_hint: "[ENTER] CONTINUE".to_string(),
        center_menu_4_3: false,
        retail_style: false,
    });
    renderer.set_hud(Some(res_clean.clone()));
    let frame_res_clean = renderer.render_to_rgba8(1280, 720, &cam).expect("results clean");

    let mut res_badged = res_clean;
    res_badged.stage_results.as_mut().unwrap().mode_badges =
        vec![("RETIRED: TERMINAL DAMAGE".to_string(), MenuTone::Warning)];
    renderer.set_hud(Some(res_badged));
    let frame_res_badged = renderer.render_to_rgba8(1280, 720, &cam).expect("results badged");
    assert!(
        count_diff_pixels(&frame_res_clean, &frame_res_badged, 10) > 1_000,
        "PostStageResultsOverlay mode_badges must render visibly"
    );
}

#[test]
fn retail_car_mud_scrape_and_3d_window_cracks_render_with_zero_extra_pipelines() {
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Cars/XSARA/XSARA.sgc").is_file() {
        return;
    }
    let mut scene = SceneData::new();
    let mut opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
    opts.tyre = TyreKind::Gravel;
    opts.dynamic_car = true;
    load_car_into_scene(&root, &opts, &mut scene).expect("load XSARA");
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let base_pipelines = renderer.pipelines_compiled();

    // Front-quarter exterior camera seeing hood/bumper + front windscreen (`car_initial_body_matrix`
    // maps car forward `-Z` to world `+Z`, matching `CameraPreset::Car`).
    let cam = Camera::look_at(Vec3::new(1.8, 1.5, 3.8), Vec3::new(0.0, 0.75, 0.3), 46.0);
    renderer.set_car_wear(0.0, [0.270_588, 0.223_529, 0.137_255], [0.0; 4]);
    let pristine = renderer.render_to_rgba8(320, 240, &cam).expect("pristine car");

    // 1. Progressive mud (`0.9`) shifts body albedo toward mud tint & damps clearcoat.
    renderer.set_car_wear(0.9, [0.270_588, 0.223_529, 0.137_255], [0.0; 4]);
    let muddy = renderer.render_to_rgba8(320, 240, &cam).expect("muddy car");
    let mud_diffs = count_diff_pixels(&pristine, &muddy, 6);
    assert!(
        mud_diffs > 1_200,
        "mud_amount=0.9 must visibly coat car body & tyres (changed pixels={mud_diffs})"
    );

    // 2. Per-vertex scrape + 3D front window cracks visibly alter hood/windshield from exterior cam.
    renderer.set_car_wear(0.0, [0.270_588, 0.223_529, 0.137_255], [0.95, 0.0, 0.0, 0.0]);
    let cracked = renderer.render_to_rgba8(320, 240, &cam).expect("cracked windshield");
    let crack_diffs = count_diff_pixels(&pristine, &cracked, 6);
    assert!(
        crack_diffs > 90,
        "3D WS_Broken.dds front windscreen cracks must be visible externally (changed={crack_diffs})"
    );

    let mut zones = [0.0f32; 64];
    zones[1..=12].fill(1.0);
    let disp = renderer.update_car_deformation(&zones, 1);
    assert!(disp > 0.0);
    let scraped = renderer.render_to_rgba8(320, 240, &cam).expect("scraped+cracked car");
    let scrape_diffs = count_diff_pixels(&cracked, &scraped, 8);
    assert!(
        scrape_diffs > 400,
        "deformed car scrape overlay + crumple must visibly alter body (changed={scrape_diffs})"
    );

    // 3. Reloading scene resets wear cleanly and compiles 0 extra pipelines.
    renderer.reload_scene(&scene);
    assert_eq!(
        renderer.pipelines_compiled(),
        base_pipelines,
        "car wear features must require 0 extra GPU pipelines across reload_scene"
    );
    let reloaded = renderer.render_to_rgba8(320, 240, &cam).expect("reloaded pristine");
    assert_eq!(
        count_diff_pixels(&pristine, &reloaded, 2),
        0,
        "reload_scene must reset car mud/scrape/cracks cleanly back to pristine"
    );
}

#[test]
fn retail_interior_cockpit_switching_and_pivots_render_zero_extra_pipelines() {
    let Some(root) = game_root() else {
        return;
    };
    let car_rel = if root.join("Cars/BMW_M3_E30/BMW_M3_E30.sgc").is_file() {
        "Cars/BMW_M3_E30/BMW_M3_E30.sgc"
    } else if root.join("Cars/LANCER_EVO_VII/LANCER_EVO_VII.sgc").is_file() {
        "Cars/LANCER_EVO_VII/LANCER_EVO_VII.sgc"
    } else {
        return;
    };
    let mut scene = SceneData::new();
    let mut opts = CarLoadOptions::new(car_rel);
    opts.tyre = TyreKind::Gravel;
    opts.dynamic_car = true;
    load_car_into_scene(&root, &opts, &mut scene).expect("load car with i_* interior");

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let base_pipelines = renderer.pipelines_compiled();
    assert!(
        renderer.has_interior_cockpit(),
        "{car_rel} must advertise interior cockpit draws"
    );

    // Driver-eye cockpit camera looking forward over steering wheel & gauge cluster.
    let cam_origin = scene
        .car_ini
        .as_ref()
        .and_then(|c| c.internal.as_ref())
        .map(|c| {
            Vec3::new(
                -c.pos[0],
                c.pos[1] + scene.car_ground_offset_y,
                -c.pos[2],
            )
        })
        .unwrap_or(Vec3::new(-0.32, 1.08, -0.15));
    let cam = Camera::look_at(cam_origin, cam_origin + Vec3::new(0.0, -0.12, 1.8), 64.0);

    renderer.set_hide_driver_in_cockpit(true);
    renderer.set_cockpit_interior_mode(false);
    let ext_cockpit = renderer.render_to_rgba8(320, 240, &cam).expect("ext mode");

    renderer.set_cockpit_interior_mode(true);
    let int_cockpit = renderer.render_to_rgba8(320, 240, &cam).expect("int mode");
    let delta = count_diff_pixels(&ext_cockpit, &int_cockpit, 6);
    assert!(
        delta > 800,
        "switching to retail i_* interior cockpit mode on {car_rel} must visibly render dedicated interior cockpit/cluster (changed={delta})"
    );

    // Adversarial NaN/Inf steering & wiper inputs clamp to finite matrices.
    renderer.set_steering_wheel_angle(f32::NAN);
    renderer.set_wiper_angle(f32::INFINITY);
    assert!(renderer.model_slot_matrix(11).is_finite());
    assert!(renderer.model_slot_matrix(20).is_finite());

    // 5GTT pivot switch check + reload_scene 0-pipeline-rebuild invariant.
    if root.join("Cars/5GTT/5GTT.sgc").is_file() {
        let mut s5 = SceneData::new();
        let mut o5 = CarLoadOptions::new("Cars/5GTT/5GTT.sgc");
        o5.dynamic_car = true;
        load_car_into_scene(&root, &o5, &mut s5).expect("load 5GTT");
        renderer.reload_scene(&s5);
        assert_eq!(renderer.pipelines_compiled(), base_pipelines);
        renderer.set_cockpit_interior_mode(false);
        let m_ext = renderer.model_slot_matrix(11);
        renderer.set_cockpit_interior_mode(true);
        let m_ext_cockpit = renderer.model_slot_matrix(11);
        let m_int = renderer.model_slot_matrix(22);
        assert_eq!(
            m_ext, m_ext_cockpit,
            "5GTT exterior slot 11 must remain invariant in Cockpit mode so CSM shadows stay aligned"
        );
        assert!(
            (m_ext.w_axis.truncate() - m_int.w_axis.truncate()).length() > 0.02,
            "5GTT dedicated interior slot 22 must preserve distinct i_steeringwheel pivot vs exterior slot 11"
        );
    }

    // Fallback safety: synthetic scene with 0 InteriorOnly draws must NEVER go blank when interior mode is requested.
    let mut synth = SceneData::new();
    let base_v = synth.vertices.len() as u32;
    synth.vertices.extend_from_slice(&[
        GpuVertex { position: [-1.0, -1.0, 3.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [0.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
        GpuVertex { position: [ 1.0, -1.0, 3.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [1.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
        GpuVertex { position: [ 0.0,  1.0, 3.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [0.5, 1.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
    ]);
    let base_i = synth.indices.len() as u32;
    synth.indices.extend_from_slice(&[0, 1, 2]);
    synth.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(0.0, 0.0, 3.0),
        bounds_min: Vec3::new(-1.0, -1.0, 2.9),
        bounds_max: Vec3::new(1.0, 1.0, 3.1),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: base_v,
        first_index: base_i,
        index_count: 3,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [1.0; 3],
        alpha_cutout: false,
        alpha_ref: 0.0,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [0.95, 0.25, 0.20, 1.0],
        shininess: 16.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_player_car: true,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: 0,
        car_view_scope: rbr_render::CarViewScope::ExteriorOnly,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
    });
    renderer.reload_scene(&synth);
    assert!(!renderer.has_interior_cockpit());
    let synth_cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0), 60.0);
    renderer.set_cockpit_interior_mode(false);
    let s_off = renderer.render_to_rgba8(160, 120, &synth_cam).expect("synth off");
    renderer.set_cockpit_interior_mode(true);
    let s_on = renderer.render_to_rgba8(160, 120, &synth_cam).expect("synth on");
    assert_eq!(
        count_diff_pixels(&s_off, &s_on, 1),
        0,
        "scenes without InteriorOnly draws must fall back cleanly to rendering ExteriorOnly"
    );
}

#[test]
fn rbr_countdown_start_lights_overlay_and_suppression_gpu() {
    use rbr_render::{HudBannerDisplay, HudBannerKind, HudDashMode, HudState, HudWarnings};
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Plugins/RBRCountdown/countdown_0005_5.png").is_file() {
        return;
    }
    let mut scene = SceneData::new();
    scene.game_root = Some(root.clone());
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    assert!(
        renderer.has_rbr_countdown_atlas(),
        "RBRCountdown atlas must load from shipped Plugins/RBRCountdown/"
    );
    let cam = Camera::look_at(Vec3::new(0.0, 2.0, -4.0), Vec3::new(0.0, 2.0, 10.0), 60.0);

    let make_cd_hud = |rem: Option<f32>, banner: Option<HudBannerDisplay>, paused: bool| HudState {
        stage_name: "HARWOOD".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "00:00.00".to_string(),
        penalty_text: None,
        progress_01: 0.0,
        distance_remaining_m: 1000.0,
        distance_driven_m: 0.0,
        speed_kmh: 0.0,
        speed_mps: None,
        engine_rpm: 3000.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: Some(7000.0),
        is_top_gear: false,
        turbo_boost_01: 0.0,
        turbo_pressure_pa: None,
        engine_temp_c: 88.0,
        gear_label: "1".to_string(),
        auto_shift: false,
        throttle: 0.0,
        brake: 0.0,
        handbrake: 1.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "COCKPIT".to_string(),
        input_label: "KB".to_string(),
        audio_label: "OFF".to_string(),
        dash_mode: HudDashMode::Off,
        warnings: HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pause_menu: paused.then(|| rbr_render::PauseMenuOverlay {
            stage_name: "HARWOOD".to_string(),
            subtitle: "00:00.00".to_string(),
            selected: 0,
            hovered: None,
            items: vec!["RESUME".to_string()],
            center_menu_4_3: false,
            retail_style: false,
            options_panel: None,
        }),
        stage_results: None,
        pacenote: None,
        banner,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: rem,
    };

    renderer.set_hud(Some(make_cd_hud(None, None, false)));
    let blank = renderer.render_to_rgba8(640, 360, &cam).expect("blank");

    renderer.set_hud(Some(make_cd_hud(
        Some(4.95),
        Some(HudBannerDisplay {
            title: "5".to_string(),
            subtitle: "GET READY".to_string(),
            kind: HudBannerKind::Countdown,
        }),
        false,
    )));
    let img_5 = renderer.render_to_rgba8(640, 360, &cam).expect("digit 5");
    let q_5 = renderer.last_hud_quad_count();

    renderer.set_hud(Some(make_cd_hud(Some(1.45), None, false)));
    let img_2 = renderer.render_to_rgba8(640, 360, &cam).expect("digit 2");

    renderer.set_hud(Some(make_cd_hud(
        Some(-0.25),
        Some(HudBannerDisplay {
            title: "GO!".to_string(),
            subtitle: "STAGE LIVE".to_string(),
            kind: HudBannerKind::Go,
        }),
        false,
    )));
    let img_go = renderer.render_to_rgba8(640, 360, &cam).expect("GO");
    let q_go = renderer.last_hud_quad_count();

    assert!(count_diff_pixels(&blank, &img_5, 10) > 600, "digit 5 + dots must draw clearly");
    assert!(count_diff_pixels(&img_5, &img_2, 10) > 300, "digit 5 vs digit 2 must differ");
    assert!(count_diff_pixels(&img_2, &img_go, 10) > 300, "digit 2 vs GO must differ");
    // Banner deduplication: `rem = 4.95` with Countdown banner emits ONLY the 18 countdown quads,
    // and `rem = -0.25` with Go banner emits ONLY 1 GO quad (not the duplicate text banner box!).
    assert_eq!(q_5, 18, "Countdown banner must deduplicate when RBRCountdown sprite is active");
    assert_eq!(q_go, 1, "Go banner must deduplicate when RBRCountdown GO sprite is active");

    // Pause menu suppresses countdown overlay cleanly (no countdown quads mixed under pause modal).
    renderer.set_hud(Some(make_cd_hud(Some(2.5), None, true)));
    let paused_img = renderer.render_to_rgba8(640, 360, &cam).expect("paused");
    renderer.set_hud(Some(make_cd_hud(None, None, true)));
    let paused_no_cd = renderer.render_to_rgba8(640, 360, &cam).expect("paused no cd");
    assert_eq!(
        count_diff_pixels(&paused_img, &paused_no_cd, 1),
        0,
        "pause menu must suppress RBRCountdown overlay completely"
    );

    // Fallback when game_root is absent (`has_rbr_countdown_atlas == false`): text banner draws cleanly.
    let empty_scene = SceneData::new();
    let mut fallback_renderer = Renderer::new_headless(&empty_scene).expect("fallback renderer");
    assert!(!fallback_renderer.has_rbr_countdown_atlas());
    fallback_renderer.set_hud(Some(make_cd_hud(
        Some(2.5),
        Some(HudBannerDisplay {
            title: "3".to_string(),
            subtitle: "GET READY".to_string(),
            kind: HudBannerKind::Countdown,
        }),
        false,
    )));
    let _ = fallback_renderer.render_to_rgba8(640, 360, &cam).expect("fallback banner");
    assert!(
        fallback_renderer.last_hud_quad_count() >= 5,
        "missing RBRCountdown assets must fall back to drawing text center banner"
    );
}

#[test]
fn audit_b_r1_r2_cockpit_shadow_slots_isolated_and_carglass_alpha_preserved_gpu() {
    use rbr_render::scene::{
        INTERIOR_STEERING_WHEEL_SLOT, INTERIOR_WIPER_LEFT_SLOT, STEERING_WHEEL_SLOT,
        WIPER_LEFT_SLOT,
    };

    // R-1: Toggling Cockpit interior mode on XSARA must NOT mutate exterior shadow slots 11/20/21,
    // while interior slots 22/23 carry the distinct i_* NodeTM transforms.
    if let Some(root) = game_root() {
        let xsara = "Cars/XSARA/XSARA.sgc";
        if root.join(xsara).is_file() {
            let mut scene = SceneData::new();
            let mut opts = CarLoadOptions::new(xsara);
            opts.dynamic_car = true;
            load_car_into_scene(&root, &opts, &mut scene).expect("load XSARA");
            let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");

            renderer.set_cockpit_interior_mode(false);
            let ext_sw_off = renderer.model_slot_matrix(STEERING_WHEEL_SLOT as usize);
            let ext_wl_off = renderer.model_slot_matrix(WIPER_LEFT_SLOT as usize);
            let int_sw_off = renderer.model_slot_matrix(INTERIOR_STEERING_WHEEL_SLOT as usize);
            let int_wl_off = renderer.model_slot_matrix(INTERIOR_WIPER_LEFT_SLOT as usize);

            renderer.set_cockpit_interior_mode(true);
            let ext_sw_on = renderer.model_slot_matrix(STEERING_WHEEL_SLOT as usize);
            let ext_wl_on = renderer.model_slot_matrix(WIPER_LEFT_SLOT as usize);
            let int_sw_on = renderer.model_slot_matrix(INTERIOR_STEERING_WHEEL_SLOT as usize);
            let int_wl_on = renderer.model_slot_matrix(INTERIOR_WIPER_LEFT_SLOT as usize);

            assert_eq!(
                ext_sw_off, ext_sw_on,
                "R-1: Cockpit mode must not overwrite exterior STEERING_WHEEL_SLOT shadow transform"
            );
            assert_eq!(
                ext_wl_off, ext_wl_on,
                "R-1: Cockpit mode must not overwrite exterior WIPER_LEFT_SLOT shadow transform"
            );
            assert_eq!(int_sw_off, int_sw_on);
            assert_eq!(int_wl_off, int_wl_on);
            assert!(
                (ext_sw_on.w_axis.truncate() - int_sw_on.w_axis.truncate()).length() > 0.05,
                "R-1: XSARA exterior and interior steering slots must hold their distinct NodeTMs"
            );
        }
    }

    // R-2: Grazing `CarGlass` (`shininess = 104.0`) with `alpha == 0.0` cutout texel must stay
    // completely invisible (no milky Fresnel sheet), and `alpha == 0.94` frit must NOT drop to 0.85.
    let make_glass_scene = |alpha_f: Option<f32>| -> SceneData {
        let mut s = SceneData::new();
        // Solid bright green backdrop plane behind glass so alpha leakage shows immediately.
        let bg_v0 = s.vertices.len() as u32;
        s.vertices.extend_from_slice(&[
            GpuVertex { position: [-6.0, -4.0, 4.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [0.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            GpuVertex { position: [6.0, -4.0, 4.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [1.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            GpuVertex { position: [6.0, 4.0, 4.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [1.0, 1.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            GpuVertex { position: [-6.0, 4.0, 4.0], normal: [0.0, 0.0, -1.0], color: [1.0; 4], uv0: [0.0, 1.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
        ]);
        let bg_i0 = s.indices.len() as u32;
        s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            bounds_center: Vec3::new(0.0, 0.0, 4.0),
            bounds_min: Vec3::new(-6.0, -4.0, 3.9),
            bounds_max: Vec3::new(6.0, 4.0, 4.1),
            min_draw_dist: 0.0,
        max_draw_dist: 0.0,
            vertex_offset: bg_v0,
            first_index: bg_i0,
            index_count: 6,
            tex0: 0,
            tex1: None,
            tex2: None,
            tex3: None,
            has_second_tex: false,
            vert_lerp_blend: false,
            btb_shader_mode: BtbShaderMode::Standard,
            specular_color: [0.0; 3],
            alpha_cutout: false,
            alpha_ref: 0.0,
            lit: false,
            is_sky: false,
            emissive_boost: 0.0,
            base_color: [0.08, 0.86, 0.16, 1.0],
            shininess: 16.0,
            transform_slot: 0,
            light_switch: None,
            detachable_panel: None,
            crew_role: None,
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
        ..DrawSurface::default()
        });

        if let Some(a) = alpha_f {
            // Pure-black CarGlass quad tilted to grazing incidence (~82 deg from view ray).
            let gv0 = s.vertices.len() as u32;
            let n = Vec3::new(0.985, 0.0, -0.17).normalize().to_array();
            s.vertices.extend_from_slice(&[
                GpuVertex { position: [-2.0, -2.0, 2.0], normal: n, color: [1.0; 4], uv0: [0.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
                GpuVertex { position: [2.0, -2.0, 2.0], normal: n, color: [1.0; 4], uv0: [1.0, 0.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
                GpuVertex { position: [2.0, 2.0, 2.0], normal: n, color: [1.0; 4], uv0: [1.0, 1.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
                GpuVertex { position: [-2.0, 2.0, 2.0], normal: n, color: [1.0; 4], uv0: [0.0, 1.0], uv1: [0.0; 2], uv2: [0.0; 2], uv3: [0.0; 2], weights: [0.0; 2] },
            ]);
            let gi0 = s.indices.len() as u32;
            s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
            s.draws.push(DrawSurface {
                layer: RenderLayer::Transparent,
                lod: LodClass::Always,
                bounds_center: Vec3::new(0.0, 0.0, 2.0),
                bounds_min: Vec3::new(-2.0, -2.0, 1.9),
                bounds_max: Vec3::new(2.0, 2.0, 2.1),
                min_draw_dist: 0.0,
        max_draw_dist: 0.0,
                vertex_offset: gv0,
                first_index: gi0,
                index_count: 6,
                tex0: 0,
                tex1: None,
                tex2: None,
                tex3: None,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [0.0; 3],
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: true,
                is_sky: false,
                emissive_boost: 0.0,
                base_color: [0.0, 0.0, 0.0, a],
                shininess: 104.0,
                transform_slot: 0,
                light_switch: None,
                detachable_panel: None,
                crew_role: None,
                is_player_car: true,
                start_clock_lamp: None,
                animated_char_idx: None,
                source_prop_id: None,
                car_wear_flags: 0,
                car_view_scope: rbr_render::CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
            });
        }
        s
    };

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let mut r_bg = Renderer::new_headless(&make_glass_scene(None)).expect("bg");
    let img_bg = r_bg.render_to_rgba8(64, 64, &cam).expect("bg render");

    let mut r_cutout = Renderer::new_headless(&make_glass_scene(Some(0.0))).expect("cutout");
    let img_cutout = r_cutout.render_to_rgba8(64, 64, &cam).expect("cutout render");
    assert_eq!(
        count_diff_pixels(&img_bg, &img_cutout, 2),
        0,
        "R-2: grazing CarGlass texels with alpha == 0.0 must not receive Fresnel alpha boost"
    );

    // Semi-opaque black frit (alpha = 0.94) at normal incidence must stay darker than
    // alpha = 0.85 — verifying it is never clamped downward to 0.85.
    let mut s_frit_94 = make_glass_scene(Some(0.94));
    for v in &mut s_frit_94.vertices[4..] {
        v.normal = [0.0, 0.0, -1.0];
    }
    let mut s_frit_85 = make_glass_scene(Some(0.85));
    for v in &mut s_frit_85.vertices[4..] {
        v.normal = [0.0, 0.0, -1.0];
    }
    let mut r94 = Renderer::new_headless(&s_frit_94).expect("frit94");
    let img94 = r94.render_to_rgba8(64, 64, &cam).expect("frit94 render");
    let mut r85 = Renderer::new_headless(&s_frit_85).expect("frit85");
    let img85 = r85.render_to_rgba8(64, 64, &cam).expect("frit85 render");
    let center = (32 * 64 + 32) * 4;
    let g94 = img94[center + 1];
    let g85 = img85[center + 1];
    assert!(
        g94 < g85,
        "R-2: alpha=0.94 frit (green={g94}) must stay more opaque than alpha=0.85 (green={g85})"
    );
}

#[test]
fn fnc_cloth_tearing_reset_and_living_world_setpieces_gpu() {
    use rbr_render::fence_cloth::{
        FenceCarCollider, FenceClothChainDef, FenceClothPostDef, emit_rest_fence_posts,
        emit_rest_fence_spans,
    };
    use rbr_render::{CharacterBehaviorKind, spawn_stage_start_marshals};

    // 1. Dynamic tearing `.fnc` rally tape on GPU: intact -> car impact tears & droops -> reset restores.
    let mut scene = SceneData::new();
    let posts = vec![
        FenceClothPostDef {
            foot: Vec3::new(-1.5, 0.0, 0.0),
            color: [1.0, 0.25, 0.15, 1.0],
            valid_span_to_next: true,
        },
        FenceClothPostDef {
            foot: Vec3::new(1.5, 0.0, 0.0),
            color: [1.0, 0.25, 0.15, 1.0],
            valid_span_to_next: false,
        },
    ];
    let span_style = rbr_formats::fnc::RETAIL_FENCE_STYLES[0];
    let post_style = rbr_formats::fnc::RETAIL_FENCE_STYLES[4];
    let svbase = scene.vertices.len() as u32;
    let sibase = scene.indices.len() as u32;
    let (sv, si, smin, smax) =
        emit_rest_fence_spans(&posts, span_style, &mut scene.vertices, &mut scene.indices);
    let span_draw_idx = scene.draws.len();
    scene.draws.push(rbr_render::DrawSurface {
        layer: RenderLayer::Cutout,
        lod: LodClass::Always,
        bounds_center: (smin + smax) * 0.5,
        bounds_min: smin,
        bounds_max: smax,
        min_draw_dist: 0.0,
        max_draw_dist: 260.0,
        vertex_offset: svbase,
        first_index: sibase,
        index_count: si,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [1.0; 3],
        alpha_cutout: true,
        alpha_ref: 0.04,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [1.0; 4],
        shininess: 0.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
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
        ..DrawSurface::default()
    });
    let pvbase = scene.vertices.len() as u32;
    let pibase = scene.indices.len() as u32;
    let (pv, pi, pmin, pmax) =
        emit_rest_fence_posts(&posts, post_style, &mut scene.vertices, &mut scene.indices);
    let post_draw_idx = scene.draws.len();
    scene.draws.push(rbr_render::DrawSurface {
        layer: RenderLayer::Cutout,
        lod: LodClass::Always,
        bounds_center: (pmin + pmax) * 0.5,
        bounds_min: pmin,
        bounds_max: pmax,
        min_draw_dist: 0.0,
        max_draw_dist: 220.0,
        vertex_offset: pvbase,
        first_index: pibase,
        index_count: pi,
        tex0: 0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [1.0; 3],
        alpha_cutout: false,
        alpha_ref: 0.0,
        lit: false,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [0.35, 0.28, 0.20, 1.0],
        shininess: 0.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_player_car: false,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: 0,
        car_view_scope: rbr_render::CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Clamp,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
    });
    scene.fence_chains.push(FenceClothChainDef {
        span_style,
        post_style,
        is_barbed_wire: false,
        posts,
        span_draw_idx: Some(span_draw_idx),
        span_vertex_start: svbase,
        span_vertex_count: sv,
        post_draw_idx: Some(post_draw_idx),
        post_vertex_start: pvbase,
        post_vertex_count: pv,
        rest_bounds_min: smin.min(pmin),
        rest_bounds_max: smax.max(pmax),
    });

    let cam = Camera::look_at(Vec3::new(0.0, 0.85, -3.2), Vec3::new(0.0, 0.85, 0.0), 55.0);
    let mut renderer = Renderer::new_headless(&scene).expect("fence cloth renderer");
    assert_eq!(renderer.fence_cloth_chain_count(), 1);
    let intact = renderer.render_to_rgba8(256, 144, &cam).expect("intact render");

    for step in 0..40 {
        let z = -1.5 + (step as f32) * (15.0 / 60.0);
        let car = FenceCarCollider {
            center_render: Vec3::new(0.0, 0.7, z),
            rot_render: glam::Mat3::IDENTITY,
            half_extents: Vec3::new(0.9, 0.65, 2.0),
            vel_render: Vec3::new(0.0, 0.0, 15.0),
        };
        renderer.update_fence_cloth(1.0 / 60.0, Some(&car), Vec3::new(1.0, 0.0, 0.5));
    }
    assert!(renderer.is_fence_chain_torn(0), "GPU fence chain must tear after car impact");
    let torn = renderer.render_to_rgba8(256, 144, &cam).expect("torn render");
    let diff_torn = count_diff_pixels(&intact, &torn, 12);
    assert!(
        diff_torn > 80,
        "torn & drooping .fnc tape must visibly differ from intact baseline (diff={diff_torn} px)"
    );

    renderer.reset_fence_cloth();
    assert!(!renderer.is_fence_chain_torn(0));
    let restored = renderer.render_to_rgba8(256, 144, &cam).expect("restored render");
    assert_eq!(
        count_diff_pixels(&intact, &restored, 1),
        0,
        "reset_fence_cloth must restore pixel-identical intact fence geometry"
    );

    // 2. Shipped Living-World Set-Pieces: Rescue Helicopter transparent rotors + no_cull + live
    //    Stretcher pose, Car-Flip spectators visibility, and BirdStrike 2-clip FSM + impact emit.
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Maps/track-41_M.lbs").is_file() {
        return;
    }
    let mut stage_scene =
        load_stage(&root, &StageLoadOptions::new("Maps/track-41_M")).expect("load track-41_M");
    stage_scene.game_root = Some(root.clone());
    let _ = spawn_stage_start_marshals(&root, &mut stage_scene, |_, _, y| y);

    // Verify Rescue Helicopter preloaded with transparent Rotor material and `no_cull`.
    let heli_idx = stage_scene
        .animated_characters
        .iter()
        .position(|c| matches!(c.behavior, CharacterBehaviorKind::RescueHelicopter))
        .expect("RescueHelicopter must be preloaded");
    assert!(stage_scene.animated_characters[heli_idx].no_cull);
    assert!(stage_scene.animated_characters[heli_idx].hidden);
    assert!(
        stage_scene
            .draws
            .iter()
            .any(|d| d.animated_char_idx == Some(heli_idx) && d.layer == RenderLayer::Transparent),
        "rescuechopper Rotor material must route to RenderLayer::Transparent"
    );
    assert!(
        stage_scene
            .animated_characters
            .iter()
            .filter(|c| matches!(c.behavior, CharacterBehaviorKind::CarFlipSpectator { .. }))
            .count()
            == 5,
        "all 5 regional car-flip spectator slots must preload on track-41_M"
    );

    let mut r_stage = Renderer::new_headless(&stage_scene).expect("stage renderer");
    assert!(
        r_stage.fence_cloth_chain_count() > 0,
        "track-41_M must populate live FenceClothSim chains"
    );

    // Activate Rescue Helicopter at elapsed=5.0 s -> live default/Stretcher poses exist > 100 m out!
    let anchor = stage_scene.start_pose.position + Vec3::Y * 10.0;
    r_stage.set_rescue_helicopter_state(true, 5.0, anchor, 0.0);
    r_stage.update_animated_characters(5.0);
    let pose5 = r_stage
        .rescue_heli_world_poses()
        .expect("active Rescue Helicopter must expose live bone poses");
    r_stage.set_rescue_helicopter_state(true, 22.5, anchor, 0.0);
    r_stage.update_animated_characters(22.5);
    let pose22 = r_stage
        .rescue_heli_world_poses()
        .expect("Rescue Helicopter takeoff clip pose");
    assert!(
        pose5.default_world.distance(pose22.default_world) > 100.0,
        "Rescue Helicopter must fly in >100 m from t=5 s to hover at t=22.5 s"
    );

    // Car-flip trigger & hide cycle + screen fade overlay render cleanly without GPU error.
    r_stage.trigger_car_flip(stage_scene.start_pose.position, Vec3::NEG_Z, 1, |_, _, y| y);
    r_stage.update_animated_characters(23.0);
    r_stage.set_screen_fade_alpha(1.0);
    let fade_cam = Camera::look_at(anchor, anchor + Vec3::NEG_Z * 10.0, 60.0);
    let faded = r_stage.render_to_rgba8(64, 36, &fade_cam).expect("faded render");
    assert!(
        faded
            .as_chunks::<4>()
            .0
            .iter()
            .all(|px| px[0] <= 2 && px[1] <= 2 && px[2] <= 2),
        "screen_fade_alpha=1.0 must render solid black fade over 3D scene"
    );
    r_stage.hide_car_flip();
    r_stage.set_screen_fade_alpha(0.0);

    // BirdStrike FSM: track-41_M (montblanc, denom=1) arms birdstrike placements; moving car onto
    // placement triggers strike1a -> emits impact at t=0.50 s -> finishes strike1b at t=2.0 s.
    if let Some(bs) = stage_scene
        .animated_characters
        .iter()
        .find(|c| matches!(c.behavior, CharacterBehaviorKind::BirdStrike { .. }))
    {
        r_stage.set_force_birdstrike(true);
        let bs_pos = bs.rest_world_matrix.w_axis.truncate();
        r_stage.set_vehicle_pose(
            glam::Mat4::from_translation(bs_pos),
            [0.0; 4],
            [0.0; 4],
            [0.0; 4],
        );
        let mut total_impacts = 0usize;
        let mut t = 24.0f32;
        for _ in 0..50 {
            t += 0.05;
            r_stage.update_animated_characters(t);
            total_impacts += r_stage.drain_birdstrike_impacts().len();
        }
        assert!(
            total_impacts >= 1,
            "moving car through montblanc BirdStrike trigger must emit BirdstrikeImpact at end of strike1a"
        );
    }
}

#[test]
fn rbrhud_3d_gauges_emissive_mask_overlays_car_fixes_and_zero_regression_gpu() {
    use rbr_render::scene::{
        CAR_WEAR_FLAG_EMISSIVE_MASK, CAR_WEAR_FLAG_INTERIOR_NO_FOG, CarViewScope, TextureAsset,
    };
    use rbr_render::{
        CarLoadOptions, RbrHudOverlayPack, RbrHudPhase, RbrHudTelemetrySnapshot,
        load_car_into_scene,
    };

    // 1. Synthetic dual-layer `CarTextureNoDirtEmMask.pso` GPU verification (`em.a` always-on vs
    //    `em.rgb` conditional backlighting when night/overcast/headlights/ambient<1.0).
    let mut em_scene = SceneData::new();
    em_scene.atmosphere.night_dusk_factor = 0.0;
    em_scene.atmosphere.overcast_factor = 0.0;
    em_scene.atmosphere.car_ambient_scale = 1.0;
    em_scene.atmosphere.sun_to_dir = Vec3::new(0.0, 0.3, -1.0).normalize();
    let white_tex = em_scene.push_texture(TextureAsset::solid_rgba("white_base", [180, 180, 180, 255]));
    // 2×1 linear emissive mask: left texel = `a`-only always-on (0,0,0,255); right texel = `rgb`-only red (255,0,0,0).
    let em_mask_tex = em_scene.push_linear_texture(TextureAsset::Rgba8 {
        name: "em_mask".to_string(),
        width: 2,
        height: 1,
        data: vec![0, 0, 0, 255, 255, 0, 0, 0],
    });
    em_scene.vertices = vec![
        GpuVertex {
            position: [-1.0, -1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            color: [1.0; 4],
            uv0: [0.0, 1.0],
            uv1: [0.0, 1.0],
            uv2: [0.0, 1.0],
            uv3: [0.0, 1.0],
            weights: [0.0, 0.0],
        },
        GpuVertex {
            position: [1.0, -1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            color: [1.0; 4],
            uv0: [1.0, 1.0],
            uv1: [1.0, 1.0],
            uv2: [1.0, 1.0],
            uv3: [1.0, 1.0],
            weights: [0.0, 0.0],
        },
        GpuVertex {
            position: [1.0, 1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            color: [1.0; 4],
            uv0: [1.0, 0.0],
            uv1: [1.0, 0.0],
            uv2: [1.0, 0.0],
            uv3: [1.0, 0.0],
            weights: [0.0, 0.0],
        },
        GpuVertex {
            position: [-1.0, 1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            color: [1.0; 4],
            uv0: [0.0, 0.0],
            uv1: [0.0, 0.0],
            uv2: [0.0, 0.0],
            uv3: [0.0, 0.0],
            weights: [0.0, 0.0],
        },
    ];
    em_scene.indices = vec![0, 1, 2, 0, 2, 3];
    em_scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::splat(-2.0),
        bounds_max: Vec3::splat(2.0),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: 0,
        first_index: 0,
        index_count: 6,
        tex0: white_tex,
        tex1: None,
        tex2: None,
        tex3: Some(em_mask_tex),
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [1.0, 1.0, 1.0],
        alpha_cutout: false,
        alpha_ref: 0.0,
        lit: true,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [1.0, 1.0, 1.0, 1.0],
        shininess: 14.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_player_car: true,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: CAR_WEAR_FLAG_EMISSIVE_MASK | CAR_WEAR_FLAG_INTERIOR_NO_FOG,
        car_view_scope: CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Clamp,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Clamp,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
    });
    let mut r_em = Renderer::new_headless(&em_scene).expect("emissive mask renderer");
    let em_cam = Camera::look_at(Vec3::new(0.0, 0.0, 2.2), Vec3::ZERO, 50.0);
    let day_px = r_em.render_to_rgba8(64, 32, &em_cam).expect("day render");
    r_em.set_night_dusk(1.0);
    let night_px = r_em.render_to_rgba8(64, 32, &em_cam).expect("night render");
    let sample_px = |buf: &[u8], x: usize, y: usize| -> [u8; 4] {
        let i = (y * 64 + x) * 4;
        [buf[i], buf[i + 1], buf[i + 2], buf[i + 3]]
    };
    // Note: LH camera at +Z looking toward -Z puts x=-0.5 on screen-right and x=+0.5 on screen-left;
    // sample both sides (`x=20` and `x=44`, row `y=16`) and identify the `em.a` (neutral gray) vs `em.rgb` (red) half.
    let n_left = sample_px(&night_px, 20, 16);
    let n_right = sample_px(&night_px, 44, 16);
    let d_left = sample_px(&day_px, 20, 16);
    let d_right = sample_px(&day_px, 44, 16);
    let (day_a, night_a, day_rgb, night_rgb) = if n_left[0] as i32 - n_left[1] as i32
        > n_right[0] as i32 - n_right[1] as i32
    {
        (d_right, n_right, d_left, n_left)
    } else {
        (d_left, n_left, d_right, n_right)
    };
    assert!(
        night_a[0] >= 120 && night_a[1] >= 120 && day_a[0] >= 120,
        "em.a always-on half must remain brightly self-lit in both day ({day_a:?}) and night ({night_a:?})"
    );
    let day_red_excess = day_rgb[0] as i32 - day_rgb[1] as i32;
    let night_red_excess = night_rgb[0] as i32 - night_rgb[1] as i32;
    assert!(
        day_red_excess.abs() <= 10 && night_red_excess >= 70,
        "em.rgb conditional red backlight must be OFF in bright day ({day_rgb:?}, excess={day_red_excess}) and ON at night ({night_rgb:?}, excess={night_red_excess})"
    );

    let Some(root) = game_root() else {
        return;
    };

    // 2. Shipped `124_Abarth_RGT`: 3D live RT gauges + `emissive_mask` + `INTERIOR_NO_FOG` + live pixel delta.
    if root.join("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc").is_file() {
        let mut car_scene = SceneData::new();
        car_scene.game_root = Some(root.clone());
        let mut opts = CarLoadOptions::new("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc");
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut car_scene).expect("load 124_Abarth_RGT");
        assert!(
            !car_scene.rbrhud_gauges.is_empty(),
            "124_Abarth_RGT must activate RSF RBRHUD 3D gauge target"
        );
        assert!(
            car_scene.draws.iter().any(|d| {
                (d.car_wear_flags & CAR_WEAR_FLAG_EMISSIVE_MASK) != 0 && d.tex3.is_some()
            }),
            "124_Abarth_RGT gauge cluster must bind linear emissive_mask in tex3"
        );
        assert!(
            car_scene.draws.iter().any(|d| {
                d.car_view_scope == CarViewScope::InteriorOnly
                    && (d.car_wear_flags & CAR_WEAR_FLAG_INTERIOR_NO_FOG) != 0
            }),
            "InteriorOnly draws must carry CAR_WEAR_FLAG_INTERIOR_NO_FOG"
        );

        let mut r_car = Renderer::new_headless(&car_scene).expect("car renderer");
        assert!(r_car.rbrhud_gauge_target_count() >= 1);
        let cam = Camera::look_at(Vec3::new(0.0, 1.5, 4.0), Vec3::new(0.0, 0.8, 0.0), 50.0);

        let t1 = RbrHudTelemetrySnapshot {
            rpm: 1200.0,
            rpm_limit: 8000.0,
            gear_rbrhud: 2,
            speed_kph: 15.0,
            coolant_temp_c: 50.0,
            turbo_pressure_bar: 1.0,
            ..Default::default()
        };
        r_car.set_rbrhud_telemetry(t1, RbrHudPhase::InRace, RbrHudOverlayPack::Off, 0.016);
        let _ = r_car.render_to_rgba8(64, 36, &cam).expect("frame 1");
        assert!(r_car.rbrhud_gauge_last_vertex_count() > 0);
        let (_, _, px1) = r_car
            .readback_rbrhud_gauge_rgba8(0)
            .expect("readback gauge frame 1");

        let t2 = RbrHudTelemetrySnapshot {
            rpm: 7600.0,
            rpm_limit: 8000.0,
            gear_rbrhud: 6,
            speed_kph: 192.0,
            coolant_temp_c: 115.0,
            turbo_pressure_bar: 1.95,
            ..Default::default()
        };
        r_car.set_rbrhud_telemetry(t2, RbrHudPhase::InRace, RbrHudOverlayPack::Off, 0.016);
        let _ = r_car.render_to_rgba8(64, 36, &cam).expect("frame 2");
        let (_, _, px2) = r_car
            .readback_rbrhud_gauge_rgba8(0)
            .expect("readback gauge frame 2");
        let changed_bytes = px1
            .iter()
            .zip(&px2)
            .filter(|(a, b)| a.abs_diff(**b) > 8)
            .count();
        assert!(
            changed_bytes > 500,
            "3D cockpit gauge RT must update pixels across RPM/gear/boost changes (changed={changed_bytes})"
        );

        // `--no-rbrhud-gauges` disables RBRHUD 3D gauges cleanly.
        let mut disabled_scene = SceneData::new();
        let mut disabled_opts = CarLoadOptions::new("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc");
        disabled_opts.enable_rbrhud_gauges = false;
        load_car_into_scene(&root, &disabled_opts, &mut disabled_scene)
            .expect("load 124_Abarth_RGT without gauges");
        assert!(disabled_scene.rbrhud_gauges.is_empty());
    }

    // 3. Shipped `i20_rally2`: multi-mode (`End` key) cycling updates gauge pixels.
    if root.join("Cars/i20_rally2/i20_rally2.sgc").is_file() {
        let mut s_i20 = SceneData::new();
        s_i20.game_root = Some(root.clone());
        load_car_into_scene(&root, &CarLoadOptions::new("Cars/i20_rally2/i20_rally2.sgc"), &mut s_i20)
            .expect("load i20_rally2");
        let mut r_i20 = Renderer::new_headless(&s_i20).expect("i20 renderer");
        assert!(
            r_i20.rbrhud_gauge_max_mode() >= 2,
            "i20_rally2 must expose >= 2 gauge modes"
        );
        let cam = Camera::look_at(Vec3::new(0.0, 1.5, 4.0), Vec3::new(0.0, 0.8, 0.0), 50.0);
        let snap = RbrHudTelemetrySnapshot {
            rpm: 5500.0,
            speed_kph: 112.0,
            gear_rbrhud: 4,
            ..Default::default()
        };
        r_i20.set_rbrhud_gauge_mode(1);
        r_i20.set_rbrhud_telemetry(snap.clone(), RbrHudPhase::InRace, RbrHudOverlayPack::Off, 0.016);
        let _ = r_i20.render_to_rgba8(64, 36, &cam).expect("i20 mode 1");
        let (_, _, m1) = r_i20.readback_rbrhud_gauge_rgba8(0).expect("m1 readback");

        let m_next = r_i20.cycle_rbrhud_gauge_mode();
        assert_eq!(m_next, 2);
        r_i20.set_rbrhud_telemetry(snap, RbrHudPhase::InRace, RbrHudOverlayPack::Off, 0.016);
        let _ = r_i20.render_to_rgba8(64, 36, &cam).expect("i20 mode 2");
        let (_, _, m2) = r_i20.readback_rbrhud_gauge_rgba8(0).expect("m2 readback");
        let mode_diff = m1
            .iter()
            .zip(&m2)
            .filter(|(a, b)| a.abs_diff(**b) > 8)
            .count();
        assert!(
            mode_diff > 500,
            "cycling End key from mode 1 -> mode 2 on i20_rally2 must change gauge pixels (diff={mode_diff})"
        );
    }

    // 4. 2D Overlays (`default_in_race.ini` & `RallyClean.ini`) + Zero VRAM when `Off`.
    let mut ov_scene = SceneData::new();
    ov_scene.game_root = Some(root.clone());
    let mut r_ov = Renderer::new_headless(&ov_scene).expect("overlay renderer");
    let ov_cam = Camera::look_at(Vec3::new(0.0, 2.0, 5.0), Vec3::ZERO, 55.0);
    let ov_telem = RbrHudTelemetrySnapshot {
        speed_kph: 138.0,
        rpm: 6400.0,
        rpm_limit: 7500.0,
        gear_rbrhud: 5,
        throttle: 0.85,
        brake: 0.0,
        race_time_s: 42.37,
        distance_driven_m: 620.0,
        stage_length_m: 1000.0,
        ..Default::default()
    };
    r_ov.set_rbrhud_telemetry(ov_telem.clone(), RbrHudPhase::InRace, RbrHudOverlayPack::Off, 0.016);
    let off_px = r_ov.render_to_rgba8(320, 180, &ov_cam).expect("off overlay");
    assert_eq!(r_ov.rbrhud_overlay_last_vertex_count(), 0);
    assert_eq!(
        r_ov.rbrhud_overlay_cached_atlas_count(),
        0,
        "Off pack must allocate 0 overlay atlases (0 MB VRAM)"
    );

    r_ov.set_rbrhud_telemetry(
        ov_telem.clone(),
        RbrHudPhase::InRace,
        RbrHudOverlayPack::Default,
        0.5,
    );
    let def_px = r_ov.render_to_rgba8(320, 180, &ov_cam).expect("default overlay");
    assert!(r_ov.rbrhud_overlay_last_vertex_count() > 0);
    assert!(r_ov.rbrhud_overlay_cached_atlas_count() >= 1);
    let def_delta = off_px
        .iter()
        .zip(&def_px)
        .filter(|(a, b)| a.abs_diff(**b) > 8)
        .count();
    assert!(
        def_delta > 200,
        "default_in_race.ini overlay must visibly render onto frame (delta={def_delta})"
    );

    r_ov.set_rbrhud_telemetry(
        ov_telem.clone(),
        RbrHudPhase::InRace,
        RbrHudOverlayPack::RallyClean,
        0.5,
    );
    let rc_px = r_ov.render_to_rgba8(320, 180, &ov_cam).expect("rallyclean overlay");
    assert!(r_ov.rbrhud_overlay_last_vertex_count() > 0);
    let rc_delta = off_px
        .iter()
        .zip(&rc_px)
        .filter(|(a, b)| a.abs_diff(**b) > 8)
        .count();
    assert!(
        rc_delta > 200,
        "RallyClean.ini overlay must visibly render onto frame (delta={rc_delta})"
    );

    // M14: Cycling back to `Off` must immediately drop cached 2D overlay atlas VRAM to `0`.
    r_ov.set_rbrhud_telemetry(
        ov_telem.clone(),
        RbrHudPhase::InRace,
        RbrHudOverlayPack::Off,
        0.016,
    );
    let _ = r_ov.render_to_rgba8(320, 180, &ov_cam).expect("off overlay clear");
    assert_eq!(
        r_ov.rbrhud_overlay_cached_atlas_count(),
        0,
        "Audit C M14: cycling back to Off must free cached 2D overlay atlas textures"
    );

    // M15: Partial `RoadbookRecce` pack (no dash/timer/countdown elements) must NOT suppress
    // built-in HUD digidash/timer quads (`last_hud_quad_count() >= 20`).
    let hud_cfg = rbr_render::HudCustomization {
        rbrhud_overlay_pack: RbrHudOverlayPack::RoadbookRecce,
        ..rbr_render::HudCustomization::default()
    };
    let hud_partial = rbr_render::HudState {
        stage_name: "HARWOOD".to_string(),
        surface_name: "GRAVEL".to_string(),
        race_time_text: "00:42.37".to_string(),
        penalty_text: None,
        progress_01: 0.62,
        distance_remaining_m: 380.0,
        distance_driven_m: 620.0,
        speed_kmh: 138.0,
        speed_mps: None,
        engine_rpm: 6400.0,
        redline_rpm: 7500.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.5,
        turbo_pressure_pa: None,
        engine_temp_c: 90.0,
        gear_label: "5".to_string(),
        auto_shift: false,
        throttle: 0.85,
        brake: 0.0,
        handbrake: 0.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "CHASE".to_string(),
        input_label: "KB".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: rbr_render::HudDashMode::Digidash,
        warnings: rbr_render::HudWarnings::default(),
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pause_menu: None,
        stage_results: None,
        pacenote: None,
        banner: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: hud_cfg,
        countdown_overlay: None,
    };
    r_ov.set_hud(Some(hud_partial));
    r_ov.set_rbrhud_telemetry(
        ov_telem,
        RbrHudPhase::InRace,
        RbrHudOverlayPack::RoadbookRecce,
        0.5,
    );
    let _ = r_ov.render_to_rgba8(320, 180, &ov_cam).expect("roadbook recce");
    assert!(
        r_ov.last_hud_quad_count() >= 20,
        "Audit C M15: RoadbookRecce must keep built-in driving HUD quads active (got {})",
        r_ov.last_hud_quad_count()
    );
    r_ov.set_hud(None);

    // 5. Retail non-RBRHUD car (`XSARA`): zero gauge targets, zero emissive mask regressions.
    if root.join("Cars/XSARA/XSARA.sgc").is_file() {
        let mut xsara = SceneData::new();
        load_car_into_scene(&root, &CarLoadOptions::new("Cars/XSARA/XSARA.sgc"), &mut xsara)
            .expect("load XSARA");
        assert!(xsara.rbrhud_gauges.is_empty());
        assert!(
            xsara
                .draws
                .iter()
                .all(|d| (d.car_wear_flags & CAR_WEAR_FLAG_EMISSIVE_MASK) == 0),
            "retail XSARA has no RBRHUD gauge and must keep zero emissive mask flags"
        );
    }
}

#[test]
fn retail_skydome_clouds_hoffman_preetham_scattering_and_live_switching_gpu() {
    use rbr_formats::ini::{TrackWeatherPreset, WeatherPresetKind};
    use rbr_render::Atmosphere;

    // 1. SkyDome Hoffman-Preetham `g = 1.0` looking straight at the sun (`cos_theta = -1.0`):
    //    must produce zero black/NaN pixels AND match exact `UseFog` + `SkyboxSaturation` fog mix.
    let mut preset = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
    preset.greenstein_value = 1.0;
    preset.use_fog = true;
    preset.fog_rgb = [0.72, 0.72, 0.72];
    preset.skybox_saturation = 0.0; // 100% FogRGB whiteout (`127O_N_heavysnow_heavycloud` parity)
    let mut s_whiteout = SceneData::new();
    s_whiteout.atmosphere = Atmosphere::from_weather_preset(&preset);
    s_whiteout.atmosphere.scatter_mode = 1;
    let sun_dir = Vec3::from(s_whiteout.atmosphere.scattering.sun_dir_c41).normalize();
    let cam_at_sun = Camera::look_at(Vec3::ZERO, sun_dir * 50.0, 60.0);

    let mut r_sky = Renderer::new_headless(&s_whiteout).expect("sky renderer");
    r_sky.set_sun_flares_enabled(false);
    let img_fog0 = r_sky.render_to_rgba8(64, 64, &cam_at_sun).expect("render sat=0");
    let center = ((32 * 64 + 32) * 4) as usize;
    let want_fog = (0.72f32 * 255.0).round() as i32;
    for ch in 0..3 {
        assert!(
            (i32::from(img_fog0[center + ch]) - want_fog).abs() <= 6,
            "UseFog=true, SkyboxSaturation=0.0 must output exact FogRGB (~{want_fog}), got {:?}",
            &img_fog0[center..center + 3]
        );
    }

    // Compare `UseFog=true, SkyboxSaturation=1.0` against `UseFog=false` looking directly at sun (g=1.0).
    let mut p_sat1 = preset.clone();
    p_sat1.skybox_saturation = 1.0;
    r_sky.set_weather_preset(&p_sat1);
    let img_sat1 = r_sky.render_to_rgba8(64, 64, &cam_at_sun).expect("render sat=1");

    let mut p_nofog = preset.clone();
    p_nofog.use_fog = false;
    p_nofog.skybox_saturation = 0.0;
    r_sky.set_weather_preset(&p_nofog);
    let img_nofog = r_sky.render_to_rgba8(64, 64, &cam_at_sun).expect("render nofog");
    assert_eq!(
        count_diff_pixels(&img_sat1, &img_nofog, 2),
        0,
        "SkyboxSaturation=1.0 with UseFog=true must equal UseFog=false bit-for-bit"
    );
    // Verify zero NaN/black pixels on the sun disc when Greenstein_Value == 1.0!
    assert!(
        img_nofog
            .as_chunks::<4>()
            .0
            .iter()
            .all(|px| px[0] > 0 || px[1] > 0 || px[2] > 0),
        "g=1.0 at cos_theta=-1.0 must produce zero NaN/black pixels across the sky dome"
    );

    // 2. Real shipped `Maps/track-41_M` + `Maps/Clouds.lbs`: camera-follow translation invariance
    //    AND zero-rebuild live `B`-key switching (`Us_clear` -> `Us_overcast` -> `Us_precipitation`).
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Maps/track-41_M.lbs").is_file() || !root.join("Maps/Clouds.lbs").is_file() {
        return;
    }
    let stage = load_stage(&root, &StageLoadOptions::new("Maps/track-41_M"))
        .expect("load track-41_M");
    let mut r_stage = Renderer::new_headless(&stage).expect("stage renderer");
    r_stage.set_sun_flares_enabled(false);
    let base_pipes = r_stage.pipelines_compiled();

    let max_stage_y = stage
        .draws
        .iter()
        .filter(|d| d.cloud_name.is_none())
        .map(|d| d.bounds_max.y)
        .filter(|y| y.is_finite())
        .fold(0.0_f32, f32::max);
    let cam_y = max_stage_y + 200.0;
    let cam_up_a = Camera::look_at_with_up(
        Vec3::new(0.0, cam_y, 0.0),
        Vec3::new(0.0, cam_y + 100.0, 0.01),
        Vec3::Z,
        65.0,
    );
    let cam_up_b = Camera::look_at_with_up(
        Vec3::new(500.0, cam_y, 500.0),
        Vec3::new(500.0, cam_y + 100.0, 500.01),
        Vec3::Z,
        65.0,
    );
    let sky_a = r_stage.render_to_rgba8(64, 64, &cam_up_a).expect("cloud at origin");
    let sky_b = r_stage.render_to_rgba8(64, 64, &cam_up_b).expect("cloud at +500m");
    let diff_ab = count_diff_pixels(&sky_a, &sky_b, 4);
    assert!(
        diff_ab < 64,
        "camera-following Clouds.lbs dome (models[19]) must stay centered overhead after +500m shift (diff={diff_ab}, cam_y={cam_y:.1})"
    );

    let mut p_overcast = TrackWeatherPreset::default_for(WeatherPresetKind::Overcast, 0.0);
    p_overcast.cloud_name = "Us_overcast".to_string();
    r_stage.set_weather_preset(&p_overcast);
    let sky_overcast = r_stage.render_to_rgba8(64, 64, &cam_up_a).expect("cloud overcast");
    assert!(
        count_diff_pixels(&sky_a, &sky_overcast, 6) > 200,
        "live set_weather_preset must switch active Clouds.lbs dome & scattering visibly"
    );
    assert_eq!(
        r_stage.pipelines_compiled(),
        base_pipes,
        "live cloud/weather switching must compile 0 new pipelines"
    );
}

#[test]
fn retail_foliage_sway_lockstep_and_rl_anim_uv_scroll_gpu() {
    // 1. Swaying `LbsFoliageSway` cutout quad (`amp=1, freq=2`) + rigid `amp=0` quad with poisoned
    //    `freq = 3.11e36`: advancing `t = 0 -> PI/2` shifts swaying canopy cleanly with 0 depth cracks
    //    and 0 NaN corruption on rigid geometry, while directional shadow follows in lockstep.
    let mut s = SceneData::new();
    s.atmosphere.sky_horizon = [0.04, 0.05, 0.08];
    s.atmosphere.sky_zenith = [0.02, 0.03, 0.06];
    let green_tex = s.push_texture(TextureAsset::solid_rgba("leaf_green", [40, 210, 60, 255]));
    let red_tex = s.push_texture(TextureAsset::solid_rgba("trunk_red", [220, 45, 45, 255]));
    // Split 2x1 animated texture: left = bright blue, right = bright yellow.
    let anim_tex = s.push_texture(TextureAsset::Rgba8 {
        name: "anim_split".to_string(),
        width: 2,
        height: 1,
        data: vec![20, 80, 240, 255, 245, 220, 20, 255],
    });

    // Swaying foliage quad centered at x = -0.5, z = 4.0 (amp = 1.0 -> dx = ±0.075 m, freq = 2.0).
    let sv0 = s.vertices.len() as u32;
    for p in [
        [-0.9, -0.5, 4.0],
        [-0.1, -0.5, 4.0],
        [-0.1, 0.5, 4.0],
        [-0.9, 0.5, 4.0],
    ] {
        s.vertices.push(GpuVertex {
            position: p,
            normal: [0.0, 0.0, -1.0],
            color: [1.0; 4],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [1.0, 2.0], // amp=1.0, freq=2.0
            uv3: [0.0, 0.0], // phase=0.0
            weights: [0.0, 0.0],
        });
    }
    let si0 = s.indices.len() as u32;
    s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Cutout,
        vertex_offset: sv0,
        first_index: si0,
        index_count: 6,
        tex0: green_tex,
        btb_shader_mode: BtbShaderMode::LbsFoliageSway,
        alpha_cutout: true,
        alpha_ref: 0.5,
        ..DrawSurface::default()
    });

    // Rigid trunk quad at x = +0.5 with `amp = 0.0` AND poisoned `freq = 3.11e36` (WGSL NaN guard!).
    let rv0 = s.vertices.len() as u32;
    for p in [
        [0.1, -0.5, 4.0],
        [0.9, -0.5, 4.0],
        [0.9, 0.5, 4.0],
        [0.1, 0.5, 4.0],
    ] {
        s.vertices.push(GpuVertex {
            position: p,
            normal: [0.0, 0.0, -1.0],
            color: [1.0; 4],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [0.0, 3.11e36],
            uv3: [0.0, 0.0],
            weights: [0.0, 0.0],
        });
    }
    let ri0 = s.indices.len() as u32;
    s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Cutout,
        vertex_offset: rv0,
        first_index: ri0,
        index_count: 6,
        tex0: red_tex,
        btb_shader_mode: BtbShaderMode::LbsFoliageSway,
        alpha_cutout: true,
        alpha_ref: 0.5,
        ..DrawSurface::default()
    });

    // Animated `RL*Anim` quad at bottom center scrolling UV0 by +0.5/s.
    let av0 = s.vertices.len() as u32;
    for p in [
        [-0.8, -1.6, 4.0],
        [0.8, -1.6, 4.0],
        [0.8, -0.7, 4.0],
        [-0.8, -0.7, 4.0],
    ] {
        s.vertices.push(GpuVertex {
            position: p,
            normal: [0.0, 0.0, -1.0],
            color: [1.0; 4],
            uv0: [0.25, 0.5],
            uv1: [0.25, 0.5],
            uv2: [0.25, 0.5],
            uv3: [0.25, 0.5],
            weights: [0.0, 0.0],
        });
    }
    let ai0 = s.indices.len() as u32;
    // CW front-facing for Left-Handed camera looking along +Z (`opaque_pipeline` has Back culling).
    s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        vertex_offset: av0,
        first_index: ai0,
        index_count: 6,
        tex0: anim_tex,
        uv_scroll_01: [0.5, 0.0, 0.0, 0.0],
        ..DrawSurface::default()
    });

    let cam = Camera::look_at(Vec3::new(0.0, -0.3, 0.0), Vec3::new(0.0, -0.3, 4.0), 50.0);
    let mut r = Renderer::new_headless(&s).expect("sway+anim renderer");
    r.set_sim_time(0.0);
    let f0 = r.render_to_rgba8(128, 128, &cam).expect("t=0");
    // At t = PI/2 with freq = 2.0, cos(PI) = -1 -> dx shifts from +0.075 to -0.075 (0.15 m shift!)
    // At t = 1.0, RL*Anim uv0.x shifts from 0.25 (blue) -> 0.75 (yellow)!
    r.set_sim_time(std::f32::consts::FRAC_PI_2);
    let f_sway = r.render_to_rgba8(128, 128, &cam).expect("t=PI/2");
    r.set_sim_time(1.0);
    let f_anim = r.render_to_rgba8(128, 128, &cam).expect("t=1.0");

    // Verify swaying green canopy moved horizontally across the left half (x in 20..64, y in 20..70).
    let mut sway_green_delta = 0usize;
    let mut rigid_red_pixels = 0usize;
    for y in 25..75 {
        for x in 15..64 {
            let i = (y * 128 + x) * 4;
            if f0[i + 1].abs_diff(f_sway[i + 1]) > 40 {
                sway_green_delta += 1;
            }
        }
        for x in 68..112 {
            let i = (y * 128 + x) * 4;
            if f_sway[i] > 120 && f_sway[i + 1] < 80 {
                rigid_red_pixels += 1;
            }
        }
    }
    assert!(
        sway_green_delta >= 20,
        "LbsFoliageSway must displace swaying foliage cleanly across Equal-depth prepass (delta={sway_green_delta})"
    );
    assert!(
        rigid_red_pixels > 200,
        "rigid amp=0 vertices with freq=3.11e36 must stay intact and NaN-free (red_px={rigid_red_pixels})"
    );

    // Verify RL*Anim quad at bottom-center flipped from blue (t=0) to yellow (t=1.0).
    let anim_px = (102 * 128 + 64) * 4;
    assert!(
        f0[anim_px + 2] > f0[anim_px] + 60,
        "RL*Anim at t=0 should sample blue half, got {:?}",
        &f0[anim_px..anim_px + 3]
    );
    assert!(
        f_anim[anim_px] > f_anim[anim_px + 2] + 60,
        "RL*Anim at t=1.0 (+0.5/s scroll) should sample yellow half, got {:?}",
        &f_anim[anim_px..anim_px + 3]
    );
}

#[test]
fn retail_rbrhud_windscreen_opacity_car_classes_beckmann_and_water_reflections_gpu() {
    use rbr_render::{
        CAR_SHADER_CLASS_INT_GLASS, CAR_SHADER_CLASS_PAINT, CAR_SHADER_CLASS_RIM_LIGHT,
        CAR_SHADER_CLASS_SHIFT, CAR_SHADER_CLASS_TEXTURE, CAR_WEAR_FLAG_HEMI_AMBIENT,
        WindscreenShaderParams,
    };

    // 1. RBRHUD `CarGlassInternal.pso` windscreen opacity + threshold + zero specular/EnvCube/fog.
    let mut ws_scene = SceneData::new();
    ws_scene.atmosphere.use_fog = true;
    ws_scene.atmosphere.fog_start = 0.1;
    ws_scene.atmosphere.fog_end = 1.0;
    ws_scene.atmosphere.fog_density = 0.92;
    ws_scene.atmosphere.fog_color = [0.95, 0.1, 0.95];
    let bg_tex = ws_scene.push_texture(TextureAsset::solid_rgba("bg_green", [20, 220, 40, 255]));
    // 2x1 windscreen texture: left = translucent tint (alpha=102 ~ 0.40), right = opaque sunstrip (alpha=235 ~ 0.92).
    let ws_tex = ws_scene.push_texture(TextureAsset::Rgba8 {
        name: "ws_split".to_string(),
        width: 2,
        height: 1,
        data: vec![12, 12, 18, 102, 12, 12, 18, 235],
    });
    // Green backdrop at z=4.
    let bv0 = ws_scene.vertices.len() as u32;
    for p in [[-4.0, -4.0, 4.0], [4.0, -4.0, 4.0], [4.0, 4.0, 4.0], [-4.0, 4.0, 4.0]] {
        ws_scene.vertices.push(GpuVertex {
            position: p,
            normal: [0.0, 0.0, -1.0],
            color: [1.0; 4],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [0.5, 0.5],
            uv3: [0.5, 0.5],
            weights: [0.0, 0.0],
        });
    }
    let bi0 = ws_scene.indices.len() as u32;
    ws_scene.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
    ws_scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        vertex_offset: bv0,
        first_index: bi0,
        index_count: 6,
        tex0: bg_tex,
        specular_color: [1.0, 1.0, 1.0],
        emissive_boost: 1.0, // self-lit bright green background
        car_wear_flags: 128, // no fog on background reference
        ..DrawSurface::default()
    });
    // Left half (`u=0.25`, exact `alpha=0.40 < 0.85`) and right half (`u=0.75`, exact `alpha=0.92 >= 0.85`)
    // as two clean sub-quads so linear texture filtering never blurs across the 0.85 threshold.
    let wv0 = ws_scene.vertices.len() as u32;
    for (x0, x1, u) in [(-1.5, -0.05, 0.25_f32), (0.05, 1.5, 0.75_f32)] {
        for p in [[x0, -1.5, 2.0], [x1, -1.5, 2.0], [x1, 1.5, 2.0], [x0, 1.5, 2.0]] {
            ws_scene.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color: [1.0; 4],
                uv0: [u, 0.5],
                uv1: [u, 0.5],
                uv2: [u, 0.5],
                uv3: [u, 0.5],
                weights: [0.0, 0.0],
            });
        }
    }
    let wi0 = ws_scene.indices.len() as u32;
    ws_scene
        .indices
        .extend_from_slice(&[0, 3, 2, 0, 2, 1, 4, 7, 6, 4, 6, 5]);
    ws_scene.draws.push(DrawSurface {
        layer: RenderLayer::Transparent,
        vertex_offset: wv0,
        first_index: wi0,
        index_count: 12,
        tex0: ws_tex,
        lit: true,
        shininess: 14.0,
        car_wear_flags: (CAR_SHADER_CLASS_INT_GLASS << CAR_SHADER_CLASS_SHIFT) | 128,
        ..DrawSurface::default()
    });

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let mut r_ws = Renderer::new_headless(&ws_scene).expect("ws renderer");
    r_ws.set_cockpit_interior_mode(true);
    r_ws.set_shadows_enabled(false);
    // Baseline opacity = 1.0: left glass dims green slightly, right opaque sunstrip is nearly black.
    r_ws.set_windscreen_params(Some(WindscreenShaderParams {
        opacity: 1.0,
        transparency_threshold: 0.85,
        transparent_regions_only: true,
    }));
    let img_op1 = r_ws.render_to_rgba8(64, 64, &cam).expect("op=1.0");
    // Opacity = 0.0 with transparent_regions_only = true: left glass turns 100% clear (bright green),
    // while right opaque sunstrip (0.92 >= 0.85) stays dark!
    r_ws.set_windscreen_params(Some(WindscreenShaderParams {
        opacity: 0.0,
        transparency_threshold: 0.85,
        transparent_regions_only: true,
    }));
    let img_op0_only = r_ws.render_to_rgba8(64, 64, &cam).expect("op=0 only");
    // Opacity = 0.0 with transparent_regions_only = false: BOTH halves turn clear!
    r_ws.set_windscreen_params(Some(WindscreenShaderParams {
        opacity: 0.0,
        transparency_threshold: 0.85,
        transparent_regions_only: false,
    }));
    let img_op0_all = r_ws.render_to_rgba8(64, 64, &cam).expect("op=0 all");

    let left_px = (32 * 64 + 16) * 4;
    let right_px = (32 * 64 + 48) * 4;
    assert!(
        img_op0_only[left_px + 1] > img_op1[left_px + 1] + 25,
        "RBRHUD opacity=0 must make translucent windscreen region clearer (op1={}, op0={})",
        img_op1[left_px + 1],
        img_op0_only[left_px + 1]
    );
    assert!(
        img_op0_only[right_px + 1].abs_diff(img_op1[right_px + 1]) <= 4,
        "transparentRegionsOnly=true must preserve opaque sunstrip (alpha=0.92 >= 0.85): op1={}, op0={}",
        img_op1[right_px + 1],
        img_op0_only[right_px + 1]
    );
    assert!(
        img_op0_all[right_px + 1] > img_op0_only[right_px + 1] + 80,
        "transparentRegionsOnly=false must also clear opaque sunstrip (only={}, all={})",
        img_op0_only[right_px + 1],
        img_op0_all[right_px + 1]
    );

    // 2. Retail `CarPaint` `tex0.a` clearcoat mask + `CarRim` vs `CarTextureNoDirt` specular/EnvCube routing.
    let mut car_s = SceneData::new();
    car_s.atmosphere.sun_to_dir = Vec3::new(0.0, 0.0, -1.0);
    car_s.atmosphere.ambient_color = [0.2, 0.2, 0.2];
    car_s.atmosphere.diffuse_color = [0.2, 0.2, 0.2];
    car_s.atmosphere.sky_horizon = [0.95, 0.95, 0.95];
    car_s.atmosphere.sky_zenith = [0.95, 0.95, 0.95];
    let matte_tex = car_s.push_texture(TextureAsset::solid_rgba("paint_matte", [28, 28, 28, 0]));
    let gloss_tex = car_s.push_texture(TextureAsset::solid_rgba("paint_gloss", [28, 28, 28, 255]));
    let add_quad = |s: &mut SceneData, x0: f32, x1: f32, tex: usize, flags: u32, shin: f32| {
        let v0 = s.vertices.len() as u32;
        for p in [[x0, -1.0, 4.0], [x1, -1.0, 4.0], [x1, 1.0, 4.0], [x0, 1.0, 4.0]] {
            s.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color: [1.0; 4],
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
                uv2: [0.5, 0.5],
                uv3: [0.5, 0.5],
                weights: [0.0, 0.0],
            });
        }
        let i0 = s.indices.len() as u32;
        s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            vertex_offset: v0,
            first_index: i0,
            index_count: 6,
            tex0: tex,
            lit: true,
            shininess: shin,
            car_wear_flags: flags,
            ..DrawSurface::default()
        });
    };
    add_quad(
        &mut car_s,
        -2.0,
        -1.0,
        matte_tex,
        (CAR_SHADER_CLASS_PAINT << CAR_SHADER_CLASS_SHIFT) | CAR_WEAR_FLAG_HEMI_AMBIENT,
        68.0,
    );
    add_quad(
        &mut car_s,
        -1.0,
        0.0,
        gloss_tex,
        (CAR_SHADER_CLASS_PAINT << CAR_SHADER_CLASS_SHIFT) | CAR_WEAR_FLAG_HEMI_AMBIENT,
        68.0,
    );
    add_quad(
        &mut car_s,
        0.0,
        1.0,
        gloss_tex,
        CAR_SHADER_CLASS_RIM_LIGHT << CAR_SHADER_CLASS_SHIFT,
        48.0,
    );
    add_quad(
        &mut car_s,
        1.0,
        2.0,
        gloss_tex,
        CAR_SHADER_CLASS_TEXTURE << CAR_SHADER_CLASS_SHIFT,
        48.0,
    );
    let mut r_mat = Renderer::new_headless(&car_s).expect("car class renderer");
    r_mat.set_shadows_enabled(false);
    let img_mat = r_mat.render_to_rgba8(128, 64, &cam).expect("render car classes");
    let px_matte = (32 * 128 + 22) * 4;
    let px_gloss = (32 * 128 + 50) * 4;
    let px_rim = (32 * 128 + 78) * 4;
    let px_tex = (32 * 128 + 106) * 4;
    assert_eq!(
        img_mat[px_matte + 3],
        255,
        "CarPaint with tex0.a=0 clearcoat mask must keep opaque framebuffer alpha=255"
    );
    assert!(
        img_mat[px_gloss] > img_mat[px_matte] + 40,
        "CarPaint tex0.a=1 glossy paint must reflect/highlight dramatically brighter than tex0.a=0 matte trim (matte={}, gloss={})",
        img_mat[px_matte],
        img_mat[px_gloss]
    );
    assert!(
        img_mat[px_rim] > img_mat[px_tex] + 35,
        "CarRim specular-only must highlight at sun half-angle while CarTexture stays matte (rim={}, tex={})",
        img_mat[px_rim],
        img_mat[px_tex]
    );

    // 3. Shipped reflection-bearing stage (`Maps/track-44_E` or `Maps/track-71_M`): `.lbs` `(1, 7)`
    //    `reflection_faces` emit opaque draws beneath translucent `LbsWater` (`base_color == [1; 4]`).
    if let Some(root) = game_root() {
        for stage_rel in ["Maps/track-44_E", "Maps/track-71_M"] {
            if !root.join(format!("{stage_rel}.lbs")).is_file() {
                continue;
            }
            let st = load_stage(&root, &StageLoadOptions::new(stage_rel)).expect("load water stage");
            let water_draws: Vec<&DrawSurface> = st
                .draws
                .iter()
                .filter(|d| d.btb_shader_mode == BtbShaderMode::LbsWater)
                .collect();
            assert!(!water_draws.is_empty(), "{stage_rel} must emit LbsWater draws");
            for wd in water_draws {
                assert_eq!(
                    wd.base_color, [1.0, 1.0, 1.0, 1.0],
                    "{stage_rel} water draw must use un-tinted retail [1,1,1,1] base_color"
                );
            }
            break;
        }
    }
}

#[test]
fn retail_car_drop_shadow_classic_shadow_mode_sun_flares_and_water_splash_sheets_gpu() {
    use glam::Mat4;
    use rbr_formats::ini::{TrackWeatherPreset, WeatherPresetKind};

    let Some(root) = game_root() else {
        return;
    };

    // 1. Under-car ground-conforming drop shadow (`Textures/car_dpshad2.tga`):
    //    darkens bright ground under chassis, respects `Car_Deep_Shadow_Alpha`, jump height > 1.0 m,
    //    and 180° inverted upright cull.
    let mut ds_scene = SceneData::new();
    ds_scene.game_root = Some(root.clone());
    ds_scene.car_is_dynamic = true;
    ds_scene.car_initial_body_matrix = Mat4::IDENTITY;
    ds_scene.atmosphere.car_deep_shadow_alpha = 1.0;
    let gv0 = ds_scene.vertices.len() as u32;
    for p in [[-6.0, 0.0, -6.0], [-6.0, 0.0, 6.0], [6.0, 0.0, 6.0], [6.0, 0.0, -6.0]] {
        ds_scene.vertices.push(GpuVertex {
            position: p,
            normal: [0.0, 1.0, 0.0],
            color: [1.0; 4],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [0.5, 0.5],
            uv3: [0.5, 0.5],
            weights: [0.0, 0.0],
        });
    }
    let gi0 = ds_scene.indices.len() as u32;
    ds_scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    ds_scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        vertex_offset: gv0,
        first_index: gi0,
        index_count: 6,
        tex0: 0,
        base_color: [0.85, 0.85, 0.85, 1.0],
        ..DrawSurface::default()
    });
    let mut r_ds = Renderer::new_headless(&ds_scene).expect("drop shadow renderer");
    r_ds.set_shadows_enabled(false);
    r_ds.set_sun_flares_enabled(false);
    assert!(
        r_ds.car_drop_shadow_shipped_tga_loaded(),
        "Textures/car_dpshad2.tga must decode from out/rbr_game"
    );
    assert_eq!(
        r_ds.sun_flare_shipped_dds_loaded(),
        4,
        "all 4 Textures/flare/{{sunflare02,flare02,flare03,flare04}}.dds must decode"
    );
    assert_eq!(
        r_ds.flare_shipped_textures_loaded(),
        (true, true),
        "both sunflare02.dds and reflection_flare.tga must decode"
    );

    let cam_top = Camera::look_at_with_up(
        Vec3::new(0.0, 6.0, -0.01),
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::Z,
        55.0,
    );
    r_ds.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let img_grounded = r_ds.render_to_rgba8(64, 64, &cam_top).expect("grounded drop shadow");
    assert!(r_ds.car_drop_shadow_active());

    // Lift car +1.25 m (> 1.0 m jump fade cutoff) -> drop shadow vanishes completely!
    r_ds.set_vehicle_pose(
        Mat4::from_translation(Vec3::new(0.0, 1.25, 0.0)),
        [0.0; 4],
        [0.0; 4],
        [0.0; 4],
    );
    let img_airborne = r_ds.render_to_rgba8(64, 64, &cam_top).expect("airborne jump");
    assert!(!r_ds.car_drop_shadow_active());

    // Roll car 180° upside down -> upright cull suppresses drop shadow!
    r_ds.set_vehicle_pose(
        Mat4::from_rotation_z(std::f32::consts::PI),
        [0.0; 4],
        [0.0; 4],
        [0.0; 4],
    );
    let img_flipped = r_ds.render_to_rgba8(64, 64, &cam_top).expect("flipped car");
    assert!(!r_ds.car_drop_shadow_active());

    let c_idx = (32 * 64 + 32) * 4;
    assert!(
        img_grounded[c_idx] + 35 < img_airborne[c_idx],
        "car_dpshad2.tga must visibly darken ground under grounded chassis (grounded={}, airborne={})",
        img_grounded[c_idx],
        img_airborne[c_idx]
    );
    assert_eq!(
        count_diff_pixels(&img_airborne, &img_flipped, 2),
        0,
        "airborne (>1m) and upside-down (180 deg) must both suppress drop shadow cleanly"
    );

    // `Car_Deep_Shadow_Alpha = 0.0` suppresses drop shadow even while grounded.
    let mut p_zero_deep = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
    p_zero_deep.car_deep_shadow_alpha = 0.0;
    r_ds.set_weather_preset(&p_zero_deep);
    r_ds.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let img_zero_deep = r_ds.render_to_rgba8(64, 64, &cam_top).expect("zero deep alpha");
    assert!(!r_ds.car_drop_shadow_active());
    assert_eq!(count_diff_pixels(&img_zero_deep, &img_airborne, 2), 0);

    // 2. Retail car-only directional shadow casts on sunny stages and emits 0 shadow draws
    //    when `Car_Shadow_Alpha == 0.0` (overcast).
    if root.join("Maps/track-41_M.lbs").is_file() && root.join("Cars/xsara/xsara.sgc").is_file() {
        let mut st = load_stage(&root, &StageLoadOptions::new("Maps/track-41_M"))
            .expect("load track-41_M");
        let mut co = CarLoadOptions::new("Cars/xsara/xsara.sgc");
        co.dynamic_car = true;
        load_car_into_scene(&root, &co, &mut st).expect("load xsara");
        let mut r_cls = Renderer::new_headless(&st).expect("classic renderer");
        let cam_st = Camera::look_at(
            st.start_pose.position - st.start_pose.forward * 6.0 + Vec3::Y * 2.5,
            st.start_pose.position + Vec3::Y * 0.8,
            55.0,
        );
        let mut p_sun = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
        p_sun.car_shadow_alpha = 0.30;
        r_cls.set_weather_preset(&p_sun);
        let _ = r_cls.render_to_rgba8(64, 64, &cam_st).expect("sunny classic");
        let sunny_draws = r_cls.last_frame_stats().shadow_draws_submitted;
        assert!(
            sunny_draws > 0,
            "Retail sunny stage must cast car-only directional shadow (draws={sunny_draws})"
        );
        let mut p_ov = TrackWeatherPreset::default_for(WeatherPresetKind::Overcast, 0.0);
        p_ov.car_shadow_alpha = 0.0;
        r_cls.set_weather_preset(&p_ov);
        let _ = r_cls.render_to_rgba8(64, 64, &cam_st).expect("overcast classic");
        assert_eq!(
            r_cls.last_frame_stats().shadow_draws_submitted,
            0,
            "Overcast stage with Car_Shadow_Alpha=0.0 must emit 0 shadow draws"
        );
    }

    // 3. `Misc/PCFlares.ini` sun lens-flare chain + same-frame 20×20 depth-buffer occlusion & overcast gate.
    let make_flare_scene = |with_occluder: bool, shadow_alpha: f32| -> SceneData {
        let mut s = SceneData::new();
        s.game_root = Some(root.clone());
        s.atmosphere.sun_to_dir = Vec3::new(0.18, 0.20, 0.96).normalize();
        s.atmosphere.car_shadow_alpha = shadow_alpha;
        s.atmosphere.sky_horizon = [0.05, 0.08, 0.14];
        s.atmosphere.sky_zenith = [0.02, 0.04, 0.08];
        if with_occluder {
            let v0 = s.vertices.len() as u32;
            // Opaque wall blocking the sun's 20×20 patch in screen space.
            for p in [[-4.0, -4.0, 5.0], [4.0, -4.0, 5.0], [4.0, 4.0, 5.0], [-4.0, 4.0, 5.0]] {
                s.vertices.push(GpuVertex {
                    position: p,
                    normal: [0.0, 0.0, -1.0],
                    color: [0.1, 0.1, 0.1, 1.0],
                    uv0: [0.5, 0.5],
                    uv1: [0.5, 0.5],
                    uv2: [0.5, 0.5],
                    uv3: [0.5, 0.5],
                    weights: [0.0, 0.0],
                });
            }
            let i0 = s.indices.len() as u32;
            s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
            s.draws.push(DrawSurface {
                layer: RenderLayer::Opaque,
                vertex_offset: v0,
                first_index: i0,
                index_count: 6,
                tex0: 0,
                base_color: [0.05, 0.05, 0.05, 1.0],
                ..DrawSurface::default()
            });
        }
        s
    };
    let cam_sun = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), 60.0);
    let mut r_fl_open = Renderer::new_headless(&make_flare_scene(false, 0.35)).expect("flare open");
    r_fl_open.set_sun_flares_enabled(true);
    let img_fl_open = r_fl_open.render_to_rgba8(128, 128, &cam_sun).expect("render flare open");

    let mut r_fl_occ = Renderer::new_headless(&make_flare_scene(true, 0.35)).expect("flare occ");
    r_fl_occ.set_sun_flares_enabled(true);
    let img_fl_occ = r_fl_occ.render_to_rgba8(128, 128, &cam_sun).expect("render flare occ");

    let mut r_fl_ov = Renderer::new_headless(&make_flare_scene(false, 0.0)).expect("flare overcast");
    r_fl_ov.set_sun_flares_enabled(true);
    let img_fl_ov = r_fl_ov.render_to_rgba8(128, 128, &cam_sun).expect("render flare overcast");

    let avg_luma = |buf: &[u8]| -> f32 {
        let mut sum = 0.0f32;
        for px in buf.as_chunks::<4>().0 {
            sum += 0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2]);
        }
        sum / (buf.len() / 4) as f32
    };
    let l_open = avg_luma(&img_fl_open);
    let l_occ = avg_luma(&img_fl_occ);
    let l_ov = avg_luma(&img_fl_ov);
    assert!(
        l_open > l_ov + 18.0,
        "unoccluded sun flare + dazzle must visibly lift frame vs overcast Car_Shadow_Alpha=0 (open={l_open:.1}, ov={l_ov:.1})"
    );
    assert!(
        l_occ + 18.0 < l_open,
        "20x20 depth-buffer occlusion wall must extinguish sun flare + dazzle (open={l_open:.1}, occ={l_occ:.1})"
    );

    // 4. 8 Twin-Curtain 3D Water-Crossing Splash Ribbons (`SplashColor.dds` + `SplashAlpha.tga`):
    let mut sp_scene = SceneData::new();
    sp_scene.game_root = Some(root);
    let mut r_sp = Renderer::new_headless(&sp_scene).expect("splash renderer");
    r_sp.set_sun_flares_enabled(false);
    let cam_sp = Camera::look_at(Vec3::new(0.0, 2.2, -5.0), Vec3::new(0.0, 0.8, 1.5), 60.0);
    let img_dry = r_sp.render_to_rgba8(96, 96, &cam_sp).expect("dry baseline");
    assert_eq!(r_sp.active_water_splash_indices(), 0);

    let make_wheels = |depth: f32, z_off: f32| -> [WheelEffectInput; 4] {
        [
            Vec3::new(-0.8, 0.0, z_off + 1.3),
            Vec3::new(0.8, 0.0, z_off + 1.3),
            Vec3::new(-0.8, 0.0, z_off - 1.3),
            Vec3::new(0.8, 0.0, z_off - 1.3),
        ]
        .map(|pos| WheelEffectInput {
            grounded: true,
            contact_pos: pos,
            contact_normal: Vec3::Y,
            spray_origin: pos + Vec3::Y * 0.15,
            velocity: Vec3::new(0.0, 0.0, 18.0),
            slip_ratio: 0.08,
            slip_angle: 0.0,
            normal_load: 3500.0,
            tyre_width: 0.22,
            surface: EffectSurfaceKind::Water,
            water_depth_m: depth,
            ..Default::default()
        })
    };
    for step in 0..7 {
        let w = make_wheels(0.25, step as f32 * 0.35);
        r_sp.update_effects(&w, 0.05);
    }
    let img_splash = r_sp.render_to_rgba8(96, 96, &cam_sp).expect("water splash sheets");
    assert!(
        r_sp.active_water_splash_indices() >= 8 * 5 * 6,
        "all 8 twin-curtain water splash sheets must emit active curved ribbon indices (got {})",
        r_sp.active_water_splash_indices()
    );
    assert!(
        count_diff_pixels(&img_dry, &img_splash, 10) > 60,
        "3D water-crossing splash sheets must render visibly on GPU"
    );
    // Dry driving for 0.70 s expires all splash slices cleanly back to 0 indices.
    for _ in 0..14 {
        let w = make_wheels(0.0, 4.0);
        r_sp.update_effects(&w, 0.05);
    }
    let _ = r_sp.render_to_rgba8(96, 96, &cam_sp).expect("post-dry expire");
    assert_eq!(
        r_sp.active_water_splash_indices(),
        0,
        "water splash sheets must expire cleanly to 0 indices after >0.60s dry driving"
    );
}

#[test]
fn audit_c_r2_hoffman_sky_non_srgb_and_reflection_preterrain_order_gpu() {
    use rbr_render::scene::CAR_WEAR_FLAG_MODULATE_VCOL_ALPHA;
    use rbr_render::{DrawSurface, GpuVertex, LodClass, RenderLayer, RendererConfig};

    // 1. R2-M1: Hoffman-Preetham `fs_sky` early return (`scatter_mode == 1`) must software
    //    sRGB-encode on non-sRGB targets (`Rgba8Unorm`) to match hardware `Rgba8UnormSrgb`.
    let mut sky_scene = SceneData::new();
    sky_scene.atmosphere.scatter_mode = 1;
    sky_scene.atmosphere.sun_to_dir = Vec3::new(0.45, 0.52, 0.72).normalize();
    sky_scene.atmosphere.scattering.sun_dir_c41 = sky_scene.atmosphere.sun_to_dir.to_array();
    let cam_sky = Camera::look_at(Vec3::new(0.0, 2.0, 0.0), Vec3::new(10.0, 6.0, 20.0), 60.0);

    let mut r_srgb = Renderer::new_headless_with_config(
        &sky_scene,
        RendererConfig {
            color_format: wgpu::TextureFormat::Rgba8UnormSrgb,
            ..RendererConfig::default()
        },
    )
    .expect("srgb sky renderer");
    r_srgb.set_sun_flares_enabled(false);
    let img_srgb = r_srgb.render_to_rgba8(64, 64, &cam_sky).expect("srgb sky render");

    let mut r_unorm = Renderer::new_headless_with_config(
        &sky_scene,
        RendererConfig {
            color_format: wgpu::TextureFormat::Rgba8Unorm,
            ..RendererConfig::default()
        },
    )
    .expect("unorm sky renderer");
    r_unorm.set_sun_flares_enabled(false);
    let img_unorm = r_unorm.render_to_rgba8(64, 64, &cam_sky).expect("unorm sky render");

    let mid = (32 * 64 + 32) * 4;
    let srgb_px = [img_srgb[mid], img_srgb[mid + 1], img_srgb[mid + 2]];
    let unorm_px = [img_unorm[mid], img_unorm[mid + 1], img_unorm[mid + 2]];
    assert!(
        srgb_px[0] > 40 || srgb_px[1] > 40 || srgb_px[2] > 40,
        "Hoffman-Preetham sky must be visibly bright (got srgb={srgb_px:?})"
    );
    for ch in 0..3 {
        let diff = (i32::from(srgb_px[ch]) - i32::from(unorm_px[ch])).abs();
        assert!(
            diff <= 3,
            "R2-M1: Hoffman-Preetham fs_sky on Rgba8Unorm must match Rgba8UnormSrgb (ch={ch}, srgb={srgb_px:?}, unorm={unorm_px:?})"
        );
    }

    // 2. R2-M2: Pre-terrain `RenderLayer::Reflection` draws strictly in authoring order
    //    (`refl_bg` blue at z=10 first, `refl_fg` green at z=20 second -> green wins despite
    //    being farther!), clipped by `Opaque` terrain (left half -> red wins), and overlaid by
    //    `Transparent` water (right half, red alpha=0.5 at z=25 -> blends over green reflection
    //    despite being farther than both reflections!).
    let mut rscene = SceneData::new();
    rscene.atmosphere.fog_start = 10_000.0;
    rscene.atmosphere.fog_end = 20_000.0;
    rscene.atmosphere.scatter_mode = 0;

    let push_quad = |s: &mut SceneData,
                     x0: f32,
                     x1: f32,
                     y0: f32,
                     y1: f32,
                     z: f32,
                     color: [f32; 4],
                     layer: RenderLayer| {
        let vbase = s.vertices.len() as u32;
        let ibase = s.indices.len() as u32;
        let corners = [
            [x0, y0, z],
            [x1, y0, z],
            [x1, y1, z],
            [x0, y1, z],
        ];
        for p in corners {
            s.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color,
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
                uv2: [0.0, 0.0],
                uv3: [0.0, 0.0],
                weights: [0.0, 0.0],
            });
        }
        // Clockwise winding in LH Y-up (`+X` right, `+Y` up, looking `+Z`) so `Opaque` passes backface culling.
        s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
        s.draws.push(DrawSurface {
            layer,
            lod: LodClass::Always,
            bounds_center: [(x0 + x1) * 0.5, (y0 + y1) * 0.5, z].into(),
            bounds_min: [x0, y0, z - 0.1].into(),
            bounds_max: [x1, y1, z + 0.1].into(),
            vertex_offset: vbase,
            first_index: ibase,
            index_count: 6,
            tex0: 0,
            lit: false,
            base_color: [1.0, 1.0, 1.0, color[3]],
            car_wear_flags: if layer == RenderLayer::Reflection {
                CAR_WEAR_FLAG_MODULATE_VCOL_ALPHA
            } else {
                0
            },
            ..DrawSurface::default()
        });
    };

    // Authored 1st: blue WATERBOWL reflection closer at z=10.
    push_quad(&mut rscene, -20.0, 20.0, -20.0, 20.0, 10.0, [0.0, 0.0, 1.0, 1.0], RenderLayer::Reflection);
    // Authored 2nd: green WATER_REFLECTION farther at z=20 (must paint OVER blue!).
    push_quad(&mut rscene, -20.0, 20.0, -20.0, 20.0, 20.0, [0.0, 1.0, 0.0, 1.0], RenderLayer::Reflection);
    // Opaque terrain covering left half (`x < 0`) at z=15 (must clip both reflections!).
    push_quad(&mut rscene, -20.0, 0.0, -20.0, 20.0, 15.0, [1.0, 0.0, 0.0, 1.0], RenderLayer::Opaque);
    // Transparent water (50% red) covering right half (`x > 0`) farther at z=25 (must paint OVER green!).
    push_quad(&mut rscene, 0.0, 20.0, -20.0, 20.0, 25.0, [1.0, 0.0, 0.0, 0.5], RenderLayer::Transparent);

    let cam_r = Camera::look_at(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 10.0), 60.0);
    let mut r_refl = Renderer::new_headless(&rscene).expect("reflection renderer");
    r_refl.set_sun_flares_enabled(false);
    let img_r = r_refl.render_to_rgba8(64, 64, &cam_r).expect("reflection render");

    // In LH Y-up looking down `+Z`, `-X` is screen-left (`col = 16`, opaque red terrain) and
    // `+X` is screen-right (`col = 48`, lake hole: green reflection + 50% red water).
    let left_px = &img_r[(32 * 64 + 16) * 4..(32 * 64 + 16) * 4 + 3];
    let right_px = &img_r[(32 * 64 + 48) * 4..(32 * 64 + 48) * 4 + 3];
    assert!(
        left_px[0] > 140 && left_px[1] < 25 && left_px[2] < 25,
        "R2-M2: opaque terrain must clip pre-terrain reflection (terrain_px={left_px:?})"
    );
    assert!(
        right_px[0] > 90 && right_px[1] > 90 && right_px[2] < 25,
        "R2-M2: authoring-ordered green reflection must overwrite closer blue reflection AND semi-transparent water must composite on top (lake_px={right_px:?})"
    );

    // 3. Shipped `.lbs` reflection stage check (`Maps/track-44_E` or `Maps/track-71_M`).
    if let Some(root) = game_root() {
        for stage_rel in ["Maps/track-44_E", "Maps/track-71_M"] {
            if !root.join(format!("{stage_rel}.lbs")).is_file() {
                continue;
            }
            let st = load_stage(&root, &StageLoadOptions::new(stage_rel)).expect("load refl stage");
            let refl_count = st
                .draws
                .iter()
                .filter(|d| d.layer == RenderLayer::Reflection)
                .count();
            assert!(
                refl_count > 0,
                "R2-M2: {stage_rel} (1, 7) reflection_faces must emit RenderLayer::Reflection draws"
            );
            assert!(
                !st.draws.iter().any(|d| {
                    d.layer == RenderLayer::Transparent
                        && (d.car_wear_flags & CAR_WEAR_FLAG_MODULATE_VCOL_ALPHA) != 0
                }),
                "R2-M2: {stage_rel} reflection_faces must not be placed in distance-sorted RenderLayer::Transparent"
            );
            break;
        }
    }
}

#[test]
fn pacenote_camera_editor_overlay_and_cockpit_visibility_gpu() {
    use rbr_render::{
        CameraEditorOverlay, CarViewScope, CockpitPartKind, CockpitPartVisibility,
        CockpitVisibilityOverrides, DrawSurface, GpuVertex, LodClass, RenderLayer,
    };

    let mut scene = SceneData::new();
    scene.atmosphere.fog_start = 10_000.0;
    scene.atmosphere.fog_end = 20_000.0;
    scene.atmosphere.scatter_mode = 0;

    let vbase = scene.vertices.len() as u32;
    let ibase = scene.indices.len() as u32;
    for p in [
        [-1.5, -1.5, 5.0],
        [1.5, -1.5, 5.0],
        [1.5, 1.5, 5.0],
        [-1.5, 1.5, 5.0],
    ] {
        scene.vertices.push(GpuVertex {
            position: p,
            normal: [0.0, 0.0, -1.0],
            color: [0.95, 0.15, 0.15, 1.0],
            uv0: [0.5, 0.5],
            uv1: [0.5, 0.5],
            uv2: [0.0, 0.0],
            uv3: [0.0, 0.0],
            weights: [0.0, 0.0],
        });
    }
    scene.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: [0.0, 0.0, 5.0].into(),
        bounds_min: [-1.5, -1.5, 4.9].into(),
        bounds_max: [1.5, 1.5, 5.1].into(),
        vertex_offset: vbase,
        first_index: ibase,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [1.0, 1.0, 1.0, 1.0],
        is_player_car: true,
        car_view_scope: CarViewScope::InteriorOnly,
        cockpit_part: CockpitPartKind::SteeringWheel,
        ..DrawSurface::default()
    });

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0), 60.0);
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_sun_flares_enabled(false);
    renderer.set_cockpit_interior_mode(true);

    let visible_img = renderer
        .render_to_rgba8(320, 180, &cam)
        .expect("render wheel visible");
    renderer.set_cockpit_visibility(CockpitVisibilityOverrides {
        steering_wheel: CockpitPartVisibility::Hide,
        ..CockpitVisibilityOverrides::default()
    });
    let hidden_img = renderer
        .render_to_rgba8(320, 180, &cam)
        .expect("render wheel hidden");
    let wheel_diff = count_diff_pixels(&visible_img, &hidden_img, 20);
    assert!(
        wheel_diff > 2_000,
        "hiding CockpitPartKind::SteeringWheel must remove wheel draw in cockpit mode (diff={wheel_diff}px)"
    );

    renderer.set_camera_editor(Some(CameraEditorOverlay {
        title: "CAMERA EDITOR — XSARA".to_string(),
        slot_label: "Cam_internal".to_string(),
        rows: vec![
            ("SEAT FORE/AFT".to_string(), "+0.850 m".to_string()),
            ("FOV (4:3)".to_string(), "75.0 deg (1.309 rad)".to_string()),
        ],
        selected_row: 0,
        step_label: "0.01".to_string(),
        dirty: true,
        status_msg: Some("SAVED: cameras/xsara.ini".to_string()),
    }));
    let editor_img = renderer
        .render_to_rgba8(640, 360, &cam)
        .expect("render camera editor");
    renderer.set_camera_editor(None);
    let clear_img = renderer
        .render_to_rgba8(640, 360, &cam)
        .expect("render without camera editor");
    let overlay_diff = count_diff_pixels(&editor_img, &clear_img, 12);
    assert!(
        overlay_diff > 5_000,
        "CameraEditorOverlay must draw visible right-hand card pixels (diff={overlay_diff}px)"
    );
}

#[test]
fn btb_rx_scattering_specular_without_color_halving_and_car_cook_torrance_b_gpu() {
    use rbr_render::scene::{Atmosphere, BtbShaderMode, RetailScatteringConstants};

    let sun = Vec3::new(0.0, std::f32::consts::FRAC_1_SQRT_2, -std::f32::consts::FRAC_1_SQRT_2);
    let sample_center = |img: &[u8], w: u32, h: u32| -> [f32; 3] {
        let idx = (((h / 2) * w + (w / 2)) * 4) as usize;
        [img[idx] as f32, img[idx + 1] as f32, img[idx + 2] as f32]
    };

    // 1. R-1 (`rbr_rx.dll!0x100198b0`, `scattering.h`): `scatter_mode == 2` applies linear fog
    //    (0..4000 m toward `(0.51, 0.58, 0.66)`) + positive Rayleigh inscatter at far distance.
    let render_btb_quad_at_z = |z_dist: f32| -> [f32; 3] {
        let mut s = SceneData::new();
        s.atmosphere = Atmosphere {
            sun_to_dir: sun,
            scatter_mode: 2,
            use_fog: true,
            fog_color: [0.51, 0.58, 0.66],
            fog_start: 0.0,
            fog_end: 4000.0,
            scattering: RetailScatteringConstants::for_btb_rx(sun),
            ..Atmosphere::default()
        };
        let tex = s.push_texture(TextureAsset::solid_rgba("dark_road", [40, 40, 40, 255]));
        let half = z_dist * 0.8;
        let base_v = s.vertices.len() as u32;
        for p in [
            [-half, -half, z_dist],
            [half, -half, z_dist],
            [half, half, z_dist],
            [-half, half, z_dist],
        ] {
            s.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color: [0.5, 0.5, 0.5, 1.0],
                uv0: [0.0, 0.0],
                uv1: [0.0, 0.0],
                uv2: [0.0, 0.0],
                uv3: [0.0, 0.0],
                weights: [0.0, 0.0],
            });
        }
        let base_i = s.indices.len() as u32;
        s.indices
            .extend_from_slice(&[base_v, base_v + 1, base_v + 2, base_v, base_v + 2, base_v + 3]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Cutout,
            vertex_offset: 0,
            first_index: base_i,
            index_count: 6,
            tex0: tex,
            btb_shader_mode: BtbShaderMode::Standard,
            specular_color: [0.4, 0.4, 0.4],
            bounds_min: Vec3::new(-half, -half, z_dist - 1.0),
            bounds_max: Vec3::new(half, half, z_dist + 1.0),
            bounds_center: Vec3::new(0.0, 0.0, z_dist),
            ..DrawSurface::default()
        });
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, z_dist), 55.0);
        let mut r = Renderer::new_headless(&s).expect("btb scatter renderer");
        r.set_sun_flares_enabled(false);
        r.set_shadows_enabled(false);
        let img = r.render_to_rgba8(64, 64, &cam).expect("render btb quad");
        sample_center(&img, 64, 64)
    };
    let near_px = render_btb_quad_at_z(15.0);
    let far_px = render_btb_quad_at_z(1800.0);
    assert!(
        far_px[2] > near_px[2] + 40.0 && far_px[2] > far_px[0] + 10.0,
        "R-1: BTB RX scattering.h at 1800 m must blend blue-tinted fog/inscatter: near={near_px:?} far={far_px:?}"
    );

    // 2. R-2 (`BTB_DiffuseSpecular.fx:109-121`): specular highlight must NOT scale by INI SpecularColor!
    let render_btb_spec = |spec_col_slot: [f32; 3]| -> [f32; 3] {
        let mut s = SceneData::new();
        s.atmosphere.sun_to_dir = Vec3::new(0.0, 0.0, -1.0);
        let diff = s.push_texture(TextureAsset::solid_rgba("diff", [20, 20, 20, 255]));
        let spec = s.push_texture(TextureAsset::solid_rgba("spec", [255, 255, 255, 255]));
        for p in [
            [-5.0, -5.0, 5.0],
            [5.0, -5.0, 5.0],
            [5.0, 5.0, 5.0],
            [-5.0, 5.0, 5.0],
        ] {
            s.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color: [1.0; 4],
                uv0: [0.0, 0.0],
                uv1: [0.0, 0.0],
                uv2: [0.0, 0.0],
                uv3: [0.0, 0.0],
                weights: [0.0, 0.0],
            });
        }
        s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Cutout,
            first_index: 0,
            index_count: 6,
            tex0: diff,
            tex3: Some(spec),
            btb_shader_mode: BtbShaderMode::Specular,
            specular_color: spec_col_slot,
            shininess: 8.0,
            bounds_min: Vec3::new(-5.0, -5.0, 4.0),
            bounds_max: Vec3::new(5.0, 5.0, 6.0),
            bounds_center: Vec3::new(0.0, 0.0, 5.0),
            ..DrawSurface::default()
        });
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0), 55.0);
        let mut r = Renderer::new_headless(&s).expect("btb spec renderer");
        r.set_sun_flares_enabled(false);
        r.set_shadows_enabled(false);
        let img = r.render_to_rgba8(64, 64, &cam).expect("render btb spec");
        sample_center(&img, 64, 64)
    };
    let spec_a = render_btb_spec([0.1, 0.1, 0.1]);
    let spec_b = render_btb_spec([1.0, 1.0, 1.0]);
    assert!(
        (spec_a[0] - spec_b[0]).abs() < 2.0 && spec_a[0] > 140.0,
        "R-2: BTB_DiffuseSpecular must ignore SpecularColor (spec_a={spec_a:?}, spec_b={spec_b:?})"
    );

    // 3. R-4 (`HedgeHog3D.dll!0x1007ba90`): `CookTorranceB` modulates car specular highlight strength.
    let render_car_ctb = |ct_b: f32| -> [f32; 3] {
        let mut s = SceneData::new();
        s.atmosphere.sun_to_dir = Vec3::new(0.0, 0.0, -1.0);
        let paint = s.push_texture(TextureAsset::solid_rgba("paint", [25, 25, 25, 255]));
        for p in [
            [-5.0, -5.0, 5.0],
            [5.0, -5.0, 5.0],
            [5.0, 5.0, 5.0],
            [-5.0, 5.0, 5.0],
        ] {
            s.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color: [1.0; 4],
                uv0: [0.0, 0.0],
                uv1: [0.0, 0.0],
                uv2: [0.0, 0.0],
                uv3: [0.0, 0.0],
                weights: [0.0, 0.0],
            });
        }
        s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            first_index: 0,
            index_count: 6,
            tex0: paint,
            lit: true,
            car_wear_flags: 1u32 << 8, // shader_class == 1u (CarPaint)
            specular_color: [1.0, 1.0, 0.0], // kf = 0 so specular isolates CookTorranceB
            car_shader_params: [0.0, 1.0, 3.0, 0.55],
            car_cook_torrance_bm: [ct_b, 35.0],
            shininess: 32.0,
            bounds_min: Vec3::new(-5.0, -5.0, 4.0),
            bounds_max: Vec3::new(5.0, 5.0, 6.0),
            bounds_center: Vec3::new(0.0, 0.0, 5.0),
            ..DrawSurface::default()
        });
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0), 55.0);
        let mut r = Renderer::new_headless(&s).expect("car ct_b renderer");
        r.set_sun_flares_enabled(false);
        r.set_shadows_enabled(false);
        let img = r.render_to_rgba8(64, 64, &cam).expect("render car ct_b");
        sample_center(&img, 64, 64)
    };
    let ctb_lo = render_car_ctb(0.4);
    let ctb_hi = render_car_ctb(3.5);
    assert!(
        ctb_hi[0] > ctb_lo[0] + 40.0,
        "R-4: higher CookTorranceB must boost car specular highlight (lo={ctb_lo:?}, hi={ctb_hi:?})"
    );
}

#[test]
fn car_fx_hot_brakediscs_particles_and_whip_antennas_headless_parity() {
    use glam::{Mat4, Vec3};
    use rbr_render::{Camera, CarLampRole, CarLoadOptions, Renderer, SceneData, TyreKind, load_car_into_scene};

    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");

    // 1. Real mod car (`Cars/C3_r5/C3_r5.sgc` or fallback synthetic): hot `_lit` brake discs + SGC whip antennas.
    let mut scene = SceneData::new();
    scene.game_root = root.is_dir().then(|| root.clone());
    let mod_car = "Cars/C3_r5/C3_r5.sgc";
    let has_mod_car = root.join(mod_car).is_file();
    if has_mod_car {
        let mut opts = CarLoadOptions::new(mod_car);
        opts.tyre = TyreKind::Gravel;
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut scene)
            .expect("load C3_r5 with hot brakediscs and SGC whip antennas");
        assert!(
            scene
                .draws
                .iter()
                .any(|d| matches!(d.lamp_role, Some(CarLampRole::BrakeDiscLit(_)))),
            "C3_r5 must load thermal BrakeDiscLit meshes when !as_ghost && !preview_only"
        );
        // Audit E (`E3-M1`): BrakeDiscLit must receive emissive_boost == 2.25 (not shadowed by 1.65).
        assert!(
            scene.draws.iter().any(|d| {
                matches!(d.lamp_role, Some(CarLampRole::BrakeDiscLit(_)))
                    && (d.emissive_boost - 2.25).abs() < 1e-4
            }),
            "BrakeDiscLit draws must use emissive_boost == 2.25"
        );
        // Audit E (`E3-H3`): C3_r5 omits `[Point_antenna_*]` in C3_r5.ini — must NOT fabricate
        // ghost whips from donor `.sgc` Aux(18,0) helpers (`HedgeHog3D!0x10018b00`).
        assert!(
            scene.car_antenna_chains.is_empty(),
            "C3_r5 omits [Point_antenna_*] in C3_r5.ini and must not spawn donor .sgc whips"
        );
        // Load an INI-equipped car (`124_Abarth_RGT` or `XSARA`) to verify INI whip chains load cleanly!
        let ini_antenna_car = "Cars/XSARA/XSARA.sgc";
        if root.join(ini_antenna_car).is_file() {
            let mut xs_scene = SceneData::new();
            let mut xs_opts = CarLoadOptions::new(ini_antenna_car);
            xs_opts.dynamic_car = true;
            load_car_into_scene(&root, &xs_opts, &mut xs_scene).expect("load XSARA.sgc");
            assert!(
                !xs_scene.car_antenna_chains.is_empty(),
                "XSARA.ini [Point_antenna_01..04] must populate dynamic whip antenna chains"
            );
            scene.car_antenna_chains = xs_scene.car_antenna_chains;
        } else {
            scene.car_antenna_chains.push([
                Vec3::new(0.0, 1.40, -0.10),
                Vec3::new(0.0, 1.60, -0.15),
                Vec3::new(0.0, 1.80, -0.20),
                Vec3::new(0.0, 2.00, -0.25),
            ]);
        }
    } else {
        scene.car_antenna_chains.push([
            Vec3::new(0.0, 1.40, -0.10),
            Vec3::new(0.0, 1.60, -0.15),
            Vec3::new(0.0, 1.80, -0.20),
            Vec3::new(0.0, 2.00, -0.25),
        ]);
    }

    let mut renderer = Renderer::new_headless(&scene).expect("init car fx renderer");
    let cam = Camera::look_at(Vec3::new(2.2, 0.9, 1.8), Vec3::new(0.0, 0.6, 0.0), 50.0);

    // 2. Cold vs hot brake rotors visibly change rendered output when `_lit` meshes exist.
    renderer.set_brake_disc_temps([310.0; 4]);
    let cold_img = renderer.render_to_rgba8(256, 144, &cam).expect("render cold");
    renderer.set_brake_disc_temps([900.0; 4]);
    let hot_img = renderer.render_to_rgba8(256, 144, &cam).expect("render hot");
    if has_mod_car {
        let diff_px = cold_img
            .as_chunks::<4>()
            .0
            .iter()
            .zip(hot_img.as_chunks::<4>().0.iter())
            .filter(|(a, b)| {
                a[0].abs_diff(b[0]) > 4 || a[1].abs_diff(b[1]) > 4 || a[2].abs_diff(b[2]) > 4
            })
            .count();
        assert!(
            diff_px > 10,
            "hot brake discs (>= 573.15 K) must visibly change rotor pixels (diff_px={diff_px})"
        );
    }

    // 3. Car-mounted particle emitters: exhaust smoke + ALS pop + radiator steam + engine fire + crash debris LUT.
    renderer.emit_car_exhaust(
        &[Vec3::new(0.4, 0.3, 2.0)],
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, -15.0),
        Vec3::ZERO,
        Vec3::Z,
        0.85,
        0.9,
        1.2,
        0.95,
        false,
        0.05,
    );
    let (_, p_after_exhaust) = renderer.effect_counts();
    assert!(
        p_after_exhaust >= 2,
        "exhaust + ALS pop (>0.8) + cyl soot must emit particles (got {p_after_exhaust})"
    );

    renderer.trigger_engine_fire();
    for _ in 0..8 {
        renderer.emit_engine_steam_and_fire(
            Vec3::new(0.0, 0.8, -1.4),
            Vec3::X,
            Vec3::NEG_Z,
            Vec3::Y,
            Vec3::ZERO,
            0.8,
            405.0,
            0.0,
            true,
            0.05,
        );
    }
    let (_, p_after_fire) = renderer.effect_counts();
    assert!(
        p_after_fire > p_after_exhaust + 4,
        "radiator steam + engine fire must emit bonnet particles (before={p_after_exhaust}, after={p_after_fire})"
    );

    // Crash debris LUT with >45° rollover 5x multiplier (`RBR!0x005df5f0`).
    renderer.emit_crash_debris(
        Vec3::new(0.0, 0.6, 0.0),
        0.0,
        Vec3::new(0.0, 0.0, -12.0),
        Vec3::new(0.95, 0.31, 0.0).normalize(), // ~72 deg rollover
        6_000.0,
    );
    let (_, p_after_debris) = renderer.effect_counts();
    assert!(
        p_after_debris > p_after_fire + 10,
        "rollover crash debris LUT must spawn debris shards + smoke (before={p_after_fire}, after={p_after_debris})"
    );

    // 4. Dynamic roof whip antennas: lateral acceleration deflects tip; steady-state 144 Hz cruise
    //    produces zero thrashing (`E3-H1`); >= 1.0 teleport guard resists jump!
    let tip0 = renderer.antenna_tip_positions()[0];
    // Constant-velocity 35 m/s cruise at 144 Hz must produce zero steady-state tip thrashing!
    renderer.clear_effects();
    for step in 0..48 {
        let z = -35.0 * (step as f32 / 144.0);
        renderer.update_car_antennas(Mat4::from_translation(Vec3::new(0.0, 0.0, z)), true, 1.0 / 144.0);
    }
    let tip_cruise = renderer.antenna_tip_positions()[0];
    assert!(
        (tip_cruise - tip0).length() < 2e-3,
        "steady 35 m/s cruise at 144 Hz must not thrash whip antenna tip (delta={})",
        (tip_cruise - tip0).length()
    );
    // Lateral acceleration deflects tip cleanly.
    renderer.clear_effects();
    renderer.update_car_antennas(Mat4::from_translation(Vec3::ZERO), true, 1.0 / 60.0);
    renderer.update_car_antennas(Mat4::from_translation(Vec3::new(0.08, 0.0, 0.0)), true, 1.0 / 60.0);
    renderer.update_car_antennas(Mat4::from_translation(Vec3::new(0.24, 0.0, 0.0)), true, 1.0 / 60.0);
    let tip_deflected = renderer.antenna_tip_positions()[0];
    assert!(
        (tip_deflected.x - tip0.x).abs() > 1e-4,
        "lateral car acceleration must deflect whip antenna tip (tip0={tip0:?}, deflected={tip_deflected:?})"
    );
    // Audit E (`E3-M3`): NaN exhaust input must NOT poison accumulators; subsequent valid call emits!
    renderer.emit_car_exhaust(
        &[Vec3::new(0.4, 0.3, 0.75)],
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::Z,
        f32::NAN,
        f32::NAN,
        f32::NAN,
        f32::NAN,
        false,
        0.05,
    );
    let (_, p_pre_rec) = renderer.effect_counts();
    renderer.emit_car_exhaust(
        &[Vec3::new(0.4, 0.3, 0.75)],
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::Z,
        0.9,
        0.9,
        0.0,
        0.95,
        false,
        0.05,
    );
    let (_, p_post_rec) = renderer.effect_counts();
    assert!(
        p_post_rec > p_pre_rec,
        "exhaust emitter must recover cleanly after NaN inputs (pre={p_pre_rec}, post={p_post_rec})"
    );
    // Render full frame with hot rotors + exhaust/fire/debris + dynamic whip antennas.
    let fx_img = renderer
        .render_to_rgba8(256, 144, &cam)
        .expect("render full car FX + whip antenna frame");
    assert_eq!(fx_img.len(), 256 * 144 * 4);
}

#[test]
fn stage1d_b3_hh3d_clip_planes_premove_flare_fog_and_post_process_filters() {
    use rbr_formats::ini::{CarLightFlareDef, CarLightKind};
    use rbr_render::{
        CarViewScope, DrawSurface, GpuVertex, LodClass, RenderLayer, RetailImageFilter,
        VehicleLightState,
    };

    let push_quad = |s: &mut SceneData,
                     x0: f32,
                     x1: f32,
                     y0: f32,
                     y1: f32,
                     z: f32,
                     color: [f32; 4],
                     layer: RenderLayer,
                     cull_backface: bool,
                     car_view_scope: CarViewScope| {
        let vbase = s.vertices.len() as u32;
        let ibase = s.indices.len() as u32;
        for p in [[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]] {
            s.vertices.push(GpuVertex {
                position: p,
                normal: [0.0, 0.0, -1.0],
                color,
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
                uv2: [0.0, 0.0],
                uv3: [0.0, 0.0],
                weights: [0.0, 0.0],
            });
        }
        // CW front-facing for camera at origin looking down +Z.
        s.indices.extend_from_slice(&[0, 3, 2, 0, 2, 1]);
        s.draws.push(DrawSurface {
            layer,
            lod: LodClass::Always,
            bounds_center: [(x0 + x1) * 0.5, (y0 + y1) * 0.5, z].into(),
            bounds_min: [x0, y0, z - 0.1].into(),
            bounds_max: [x1, y1, z + 0.1].into(),
            vertex_offset: vbase,
            first_index: ibase,
            index_count: 6,
            tex0: 0,
            lit: false,
            base_color: [1.0, 1.0, 1.0, color[3]],
            cull_backface,
            car_view_scope,
            is_player_car: layer == RenderLayer::ParticleOcclusion,
            ..DrawSurface::default()
        });
    };

    // 1. `GAP-HH3D-LBS-CLIP-PLANES-AND-VIS-CHUNKS`:
    //    `RenderLayer::ClipPlanes` Z-only prepass writes depth ONLY (no color!) before `Opaque`.
    //    Left half (`x < 0`): two-sided (`cull_backface=false`) clip plane at z=5 occludes red opaque wall at z=10.
    //    Right half (`x > 0`): one-sided (`cull_backface=true`) clip plane at z=5 occludes red opaque wall at z=10.
    //    Center strip (`x in [-0.3, 0.3]`): no clip plane -> bright red opaque wall shows through!
    let mut clip_scene = SceneData::new();
    clip_scene.atmosphere.scatter_mode = 0;
    clip_scene.atmosphere.sky_horizon = [0.05, 0.12, 0.45];
    clip_scene.atmosphere.sky_zenith = [0.05, 0.12, 0.45];
    clip_scene.atmosphere.fog_start = 10_000.0;
    clip_scene.atmosphere.fog_end = 20_000.0;
    // Red opaque wall behind everything at z=10:
    push_quad(
        &mut clip_scene,
        -12.0,
        12.0,
        -12.0,
        12.0,
        10.0,
        [1.0, 0.05, 0.05, 1.0],
        RenderLayer::Opaque,
        false,
        CarViewScope::Both,
    );
    // Left two-sided ClipPlane (List B) at z=5 covering x in [-12, -1.0]:
    push_quad(
        &mut clip_scene,
        -12.0,
        -1.0,
        -12.0,
        12.0,
        5.0,
        [0.0, 1.0, 0.0, 1.0], // green vertex color MUST NOT be written!
        RenderLayer::ClipPlanes,
        false,
        CarViewScope::Both,
    );
    // Right one-sided ClipPlane (List A) at z=5 covering x in [1.0, 12.0]:
    push_quad(
        &mut clip_scene,
        1.0,
        12.0,
        -12.0,
        12.0,
        5.0,
        [0.0, 1.0, 0.0, 1.0], // green vertex color MUST NOT be written!
        RenderLayer::ClipPlanes,
        true,
        CarViewScope::Both,
    );

    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), 60.0);
    let mut r_clip = Renderer::new_headless(&clip_scene).expect("clip renderer");
    r_clip.set_sun_flares_enabled(false);
    let img_clip = r_clip.render_to_rgba8(64, 64, &cam).expect("clip render");
    let left_px = &img_clip[(32 * 64 + 10) * 4..(32 * 64 + 10) * 4 + 3];
    let mid_px = &img_clip[(32 * 64 + 32) * 4..(32 * 64 + 32) * 4 + 3];
    let right_px = &img_clip[(32 * 64 + 54) * 4..(32 * 64 + 54) * 4 + 3];
    assert!(
        mid_px[0] > 180 && mid_px[2] < 40,
        "center strip without ClipPlane must show red opaque wall (mid_px={mid_px:?})"
    );
    assert!(
        left_px[0] < 60 && left_px[1] < 80 && left_px[2] > 90,
        "left two-sided ClipPlane must depth-occlude red wall without writing green color (left_px={left_px:?})"
    );
    assert!(
        right_px[0] < 60 && right_px[1] < 80 && right_px[2] > 90,
        "right one-sided ClipPlane must depth-occlude red wall without writing green color (right_px={right_px:?})"
    );

    // Shipped stage check: `Maps/track-41_M` carries `(1,4)` ClipPlanes + `(2,0x0a)` VisibilityMeta + `(2,0x10)` TrackParams.
    if let Some(root) = game_root() {
        let stage_rel = "Maps/track-41_M";
        if root.join(format!("{stage_rel}.lbs")).is_file() {
            let st = load_stage(&root, &StageLoadOptions::new(stage_rel)).expect("load track-41_M");
            assert!(
                st.draws.iter().any(|d| d.layer == RenderLayer::ClipPlanes),
                "track-41_M must emit RenderLayer::ClipPlanes draws from (1,4)"
            );
            assert!(
                !st.stage_visibility_aabbs.is_empty(),
                "track-41_M must populate stage_visibility_aabbs from (2,0x0a)"
            );
            assert!(
                st.stage_track_bounds.is_some(),
                "track-41_M must populate stage_track_bounds from (2,0x10)"
            );
        }
    }

    // 2. `GAP-HH3D-CAR-PARTICLE-OCCLUSION-GEOMETRY`:
    //    `pc_e_premove` (`RenderLayer::ParticleOcclusion`) writes Z ONLY after `Transparent` and
    //    before 3D particles in exterior view, and is skipped in cockpit & bumper camera modes.
    let mut premove_scene = SceneData::new();
    premove_scene.atmosphere.scatter_mode = 0;
    premove_scene.atmosphere.sky_horizon = [0.02, 0.02, 0.05];
    premove_scene.atmosphere.sky_zenith = [0.02, 0.02, 0.05];
    premove_scene.atmosphere.fog_start = 10_000.0;
    premove_scene.atmosphere.fog_end = 20_000.0;
    push_quad(
        &mut premove_scene,
        -6.0,
        6.0,
        -6.0,
        6.0,
        1.8,
        [0.0, 1.0, 0.0, 1.0],
        RenderLayer::ParticleOcclusion,
        false,
        CarViewScope::ExteriorOnly,
    );
    let mut r_pre = Renderer::new_headless(&premove_scene).expect("premove renderer");
    r_pre.set_sun_flares_enabled(false);
    // Spawn dense bright steam + engine-fire + exhaust particles strictly behind the z=1.8
    // `pc_e_premove` occluder (at z=3.2) and advance age past the 12% fade-in ramp!
    r_pre.trigger_engine_fire();
    for _ in 0..10 {
        r_pre.emit_engine_steam_and_fire(
            Vec3::new(0.0, 0.0, 3.2),
            Vec3::X,
            Vec3::Z,
            Vec3::Y,
            Vec3::ZERO,
            1.0,
            405.0,
            1.0,
            true,
            0.05,
        );
    }
    let idle_wheels = [rbr_render::WheelEffectInput {
        grounded: false,
        contact_pos: Vec3::new(0.0, -50.0, 0.0),
        contact_normal: Vec3::Y,
        spray_origin: Vec3::new(0.0, -50.0, 0.0),
        velocity: Vec3::ZERO,
        slip_ratio: 0.0,
        slip_angle: 0.0,
        normal_load: 0.0,
        tyre_width: 0.2,
        surface: rbr_render::EffectSurfaceKind::Tarmac,
        water_depth_m: 0.0,
        ..Default::default()
    }; 4];
    r_pre.update_effects(&idle_wheels, 0.08);
    let avg_luma = |buf: &[u8]| -> f32 {
        let mut s = 0.0f32;
        for px in buf.as_chunks::<4>().0 {
            s += 0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2]);
        }
        s / (buf.len() / 4) as f32
    };
    r_pre.set_cockpit_interior_mode(false);
    r_pre.set_bumper_camera_mode(false);
    let img_ext = r_pre.render_to_rgba8(64, 64, &cam).expect("ext premove");
    r_pre.set_cockpit_interior_mode(true);
    let img_cockpit = r_pre.render_to_rgba8(64, 64, &cam).expect("cockpit premove");
    r_pre.set_cockpit_interior_mode(false);
    r_pre.set_bumper_camera_mode(true);
    let img_bumper = r_pre.render_to_rgba8(64, 64, &cam).expect("bumper premove");

    let l_ext = avg_luma(&img_ext);
    let l_cockpit = avg_luma(&img_cockpit);
    let l_bumper = avg_luma(&img_bumper);
    assert!(
        l_cockpit > l_ext + 4.0,
        "pc_e_premove must occlude particles in exterior view but NOT in cockpit mode (ext={l_ext:.2}, cockpit={l_cockpit:.2})"
    );
    assert!(
        l_bumper > l_ext + 4.0,
        "pc_e_premove must occlude particles in exterior view but NOT in bumper mode (ext={l_ext:.2}, bumper={l_bumper:.2})"
    );

    // 3. `GAP-HH3D-CAR-LIGHT-FLARE-FOG`:
    //    Car light flares attenuate by retail linear fog transmittance `clamp((fog_end - dist)/(fog_end - fog_start), 0, 1)`.
    let make_flare_fog_scene = |use_fog: bool, fog_start: f32, fog_end: f32| -> SceneData {
        let mut s = SceneData::new();
        s.atmosphere.scatter_mode = 0;
        s.atmosphere.sky_horizon = [0.02, 0.02, 0.04];
        s.atmosphere.sky_zenith = [0.02, 0.02, 0.04];
        s.atmosphere.use_fog = use_fog;
        s.atmosphere.fog_start = fog_start;
        s.atmosphere.fog_end = fog_end;
        s.atmosphere.fog_density = if use_fog { 1.0 } else { 0.0 };
        s.atmosphere.fog_color = [0.3, 0.3, 0.35];
        s.atmosphere.scattering.raw_use_fog = use_fog;
        s.atmosphere.scattering.raw_fog_start = fog_start;
        s.atmosphere.scattering.raw_fog_end = fog_end;
        s.car_light_flares.push(CarLightFlareDef {
            id: 0,
            kind: CarLightKind::Headlight,
            pos: [0.0, 0.0, 20.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 1.0, 1.0],
            size: 2.5,
            car_part: "light_lf".to_string(),
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        });
        s
    };
    let mut r_fl_clear =
        Renderer::new_headless(&make_flare_fog_scene(false, 1000.0, 2000.0)).expect("clear flare");
    r_fl_clear.set_sun_flares_enabled(false);
    r_fl_clear.set_vehicle_lights(VehicleLightState {
        headlights: true,
        ..VehicleLightState::default()
    });
    let img_fl_clear = r_fl_clear.render_to_rgba8(64, 64, &cam).expect("render clear flare");

    // Distance = 20 m; fog_start = 5 m, fog_end = 22 m -> fog factor = (22 - 20) / (22 - 5) = 0.118!
    let mut r_fl_fog =
        Renderer::new_headless(&make_flare_fog_scene(true, 5.0, 22.0)).expect("fog flare");
    r_fl_fog.set_sun_flares_enabled(false);
    r_fl_fog.set_vehicle_lights(VehicleLightState {
        headlights: true,
        ..VehicleLightState::default()
    });
    let img_fl_fog = r_fl_fog.render_to_rgba8(64, 64, &cam).expect("render fog flare");

    let peak_luma = |buf: &[u8]| -> u8 {
        buf.as_chunks::<4>()
            .0
            .iter()
            .map(|px| px[0].max(px[1]).max(px[2]))
            .max()
            .unwrap_or(0)
    };
    let peak_clear = peak_luma(&img_fl_clear);
    let peak_fog = peak_luma(&img_fl_fog);
    assert!(
        peak_clear > 95 && peak_fog + 35 < peak_clear,
        "dense retail stage fog must attenuate additive car light flare brightness (clear={peak_clear}, fog={peak_fog})"
    );

    // 4. `GAP-POSTPROCESS-IMAGE-FILTERS`:
    //    All 6 `filter.rbz` modes render distinct, valid pixels on GPU; `Off` allocates 0 targets;
    //    switching back to `Off` frees targets; `reload_scene` compiles 0 new pipelines!
    let mut pp_scene = SceneData::new();
    pp_scene.atmosphere.scatter_mode = 0;
    pp_scene.atmosphere.sky_horizon = [0.22, 0.36, 0.62];
    pp_scene.atmosphere.sky_zenith = [0.08, 0.16, 0.42];
    pp_scene.atmosphere.fog_start = 10_000.0;
    pp_scene.atmosphere.fog_end = 20_000.0;
    // Bright high-contrast colored shapes so Sepia, Glow (>0.65), RobertsEdge, WarpSpeed, Negative, FakeMotionBlur all respond visibly.
    push_quad(
        &mut pp_scene,
        -4.0,
        -0.5,
        -2.5,
        2.5,
        8.0,
        [0.98, 0.18, 0.12, 1.0],
        RenderLayer::Opaque,
        false,
        CarViewScope::Both,
    );
    push_quad(
        &mut pp_scene,
        0.5,
        4.0,
        -2.5,
        2.5,
        8.0,
        [0.95, 0.96, 0.92, 1.0],
        RenderLayer::Opaque,
        false,
        CarViewScope::Both,
    );

    let mut r_pp = Renderer::new_headless(&pp_scene).expect("pp renderer");
    r_pp.set_sun_flares_enabled(false);
    let base_pipelines = r_pp.pipelines_compiled();

    assert_eq!(r_pp.image_filter(), RetailImageFilter::Off);
    assert!(!r_pp.post_process_has_allocated_targets());
    let img_off = r_pp.render_to_rgba8(96, 64, &cam).expect("render Off");
    assert!(
        !r_pp.post_process_has_allocated_targets(),
        "RetailImageFilter::Off must never allocate offscreen post-process targets"
    );

    // Sub-threshold impulse (<= 7000 N·s) must NOT arm the 4.0 s crash trail timer.
    r_pp.notify_image_filter_crash_impulse(5_000.0);
    assert_eq!(r_pp.image_filter_crash_trail_timer_s(), 0.0);

    for filter in [
        RetailImageFilter::Sepia,
        RetailImageFilter::Glow,
        RetailImageFilter::RobertsEdge,
        RetailImageFilter::WarpSpeed,
        RetailImageFilter::Negative,
        RetailImageFilter::FakeMotionBlur,
    ] {
        r_pp.set_image_filter(filter);
        if filter == RetailImageFilter::WarpSpeed {
            r_pp.set_image_filter_speed_mps(50.0);
        }
        if filter == RetailImageFilter::FakeMotionBlur {
            r_pp.notify_image_filter_crash_impulse(9_500.0);
            assert!(
                (r_pp.image_filter_crash_trail_timer_s() - 4.0).abs() < 1e-4,
                ">7000 N·s crash impulse must arm 4.0 s CTrailFilter timer"
            );
            // Seed trail history with frame 1, then rotate camera slightly for frame 2 so motion trail diffs clearly!
            let _ = r_pp.render_to_rgba8(96, 64, &cam).expect("trail seed");
            let cam_shifted = Camera::look_at(Vec3::new(0.8, 0.0, 0.0), Vec3::new(0.8, 0.0, 10.0), 60.0);
            let img_trail = r_pp
                .render_to_rgba8(96, 64, &cam_shifted)
                .expect("trail frame 2");
            let img_shifted_off = {
                let mut r_tmp = Renderer::new_headless(&pp_scene).expect("tmp off");
                r_tmp.set_sun_flares_enabled(false);
                r_tmp.render_to_rgba8(96, 64, &cam_shifted).expect("shifted off")
            };
            let diff = count_diff_pixels(&img_shifted_off, &img_trail, 8);
            assert!(
                diff > 200,
                "FakeMotionBlur active crash trail must ghost previous frame over shifted frame (diff={diff}px)"
            );
            assert!(r_pp.post_process_has_allocated_targets());
            continue;
        }
        let img_f = r_pp.render_to_rgba8(96, 64, &cam).expect("render filter");
        assert!(r_pp.post_process_has_allocated_targets());
        let diff = count_diff_pixels(&img_off, &img_f, 10);
        assert!(
            diff > 300,
            "filter {filter:?} must visibly alter frame vs Off (diff={diff}px)"
        );
        if filter == RetailImageFilter::Negative {
            let white_px_off = img_off[(32 * 96 + 70) * 4];
            let white_px_neg = img_f[(32 * 96 + 70) * 4];
            assert!(
                white_px_off > 180 && white_px_neg < 90,
                "Negative filter must invert bright quad (off={white_px_off}, neg={white_px_neg})"
            );
        }
    }

    // Switching back to Off immediately frees offscreen post-process RTs and restores exact baseline!
    r_pp.set_image_filter(RetailImageFilter::Off);
    assert!(
        !r_pp.post_process_has_allocated_targets(),
        "returning to RetailImageFilter::Off must immediately free offscreen targets"
    );
    let img_off_again = r_pp.render_to_rgba8(96, 64, &cam).expect("render Off again");
    assert_eq!(count_diff_pixels(&img_off, &img_off_again, 1), 0);

    // Reloading scene must compile 0 new pipelines (all depth-only & post-process pipelines precompiled once).
    r_pp.reload_scene(&pp_scene);
    assert_eq!(
        r_pp.pipelines_compiled(),
        base_pipelines,
        "reload_scene must compile 0 new pipelines"
    );
}

#[test]
fn stage1d_b4_pacenote_3d_billboards_overlays_and_articulated_wheel_linkages_gpu() {
    use rbr_render::{
        AttractModeOverlay, GRUNK_SLOT_BASE, PacenoteBillboardInput, SUSP_LINK_SLOT_BASE,
    };

    // 1. 3D pacenote billboards on existing `transparent_pipeline` (0 new GPU pipelines) +
    //    attract overlay & screenshot toast pixel visibility.
    let scene = SceneData::new();
    let mut r = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 2.5, 5.0), Vec3::new(0.0, 2.5, -20.0), 65.0);
    let base_img = r.render_to_rgba8(160, 120, &cam).expect("base frame");

    let notes = [PacenoteBillboardInput {
        stable_key: 42,
        note_id: 0, // Hairpin Left (red plate)
        distance_m: 30.0,
        ground_pos_render: Vec3::new(0.0, 0.5, -10.0),
        ground_hit: true,
    }];
    r.set_3d_pacenote_billboards(&notes, 0.0, cam.forward());
    let pn_img = r.render_to_rgba8(160, 120, &cam).expect("3d pacenote frame");
    let pn_diff = count_diff_pixels(&base_img, &pn_img, 10);
    assert!(
        pn_diff > 100,
        "3D pacenote billboard must visibly render on transparent_pipeline (diff={pn_diff}px)"
    );

    r.set_3d_pacenote_billboards(&[], 0.0, cam.forward());
    r.set_attract_overlay(Some(AttractModeOverlay::default()));
    r.set_screenshot_toast(Some("Screenshots/rbr_001.bmp written.".to_string()));
    let ov_img = r.render_to_rgba8(320, 180, &cam).expect("overlay frame");
    let ov_base = {
        r.set_attract_overlay(None);
        r.set_screenshot_toast(None);
        r.render_to_rgba8(320, 180, &cam).expect("clear overlay frame")
    };
    let ov_diff = count_diff_pixels(&ov_base, &ov_img, 10);
    assert!(
        ov_diff > 80,
        "AttractModeOverlay + screenshot toast must visibly render (diff={ov_diff}px)"
    );

    // 2. Articulated wheel knuckles (`e_wheelgrunk_*`) & 2-point aim linkages (`e_wheel{hang,prop,stag,susp}_*`)
    //    on shipped `Cars/ACCENT/ACCENT.sgc`.
    let Some(root) = game_root() else {
        return;
    };
    let car_rel = "Cars/ACCENT/ACCENT.sgc";
    if !root.join(car_rel).is_file() {
        return;
    }
    let mut car_scene = SceneData::new();
    let mut opts = CarLoadOptions::new(car_rel);
    opts.dynamic_car = true;
    load_car_into_scene(&root, &opts, &mut car_scene).expect("load ACCENT");
    assert!(
        !car_scene.car_articulated_links.is_empty(),
        "ACCENT.sgc must extract articulated wheel linkages (locomotion_dll:0x1001b880)"
    );
    let grunk_draws = car_scene
        .draws
        .iter()
        .filter(|d| (GRUNK_SLOT_BASE..GRUNK_SLOT_BASE + 4).contains(&d.transform_slot))
        .count();
    let susp_draws = car_scene
        .draws
        .iter()
        .filter(|d| (SUSP_LINK_SLOT_BASE..SUSP_LINK_SLOT_BASE + 16).contains(&d.transform_slot))
        .count();
    assert!(grunk_draws > 0, "ACCENT.sgc must route e_wheelgrunk_* to GRUNK_SLOT_BASE");
    assert!(susp_draws > 0, "ACCENT.sgc must route e_wheel{{hang,prop,stag,susp}}_* to SUSP_LINK_SLOT_BASE");

    let mut cr = Renderer::new_headless(&car_scene).expect("car renderer");
    cr.set_vehicle_pose(glam::Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let rest_link_mat = cr.model_slot_matrix(SUSP_LINK_SLOT_BASE as usize);
    assert!(
        (rest_link_mat.w_axis.truncate()).length() < 1e-4,
        "at zero jounce/steer, articulated linkage transform must be identity (got {rest_link_mat:?})"
    );
    cr.set_vehicle_pose(
        glam::Mat4::IDENTITY,
        [0.35, 0.35, 0.0, 0.0],
        [0.0; 4],
        [0.14, -0.10, 0.08, -0.06],
    );
    let moved_grunk = cr.model_slot_matrix(GRUNK_SLOT_BASE as usize);
    let moved_link = cr.model_slot_matrix(SUSP_LINK_SLOT_BASE as usize);
    assert!(
        (moved_grunk - glam::Mat4::IDENTITY).to_cols_array().iter().map(|v| v.abs()).sum::<f32>() > 0.05,
        "e_wheelgrunk_lf must move under jounce/steer"
    );
    assert!(
        (moved_link - rest_link_mat).to_cols_array().iter().map(|v| v.abs()).sum::<f32>() > 0.02,
        "e_wheelhang_lf must articulate under jounce/steer"
    );
}

#[test]
fn sescenes_3d_backdrop_spawns_actors_and_renders_all_three_scenes() {
    use rbr_render::{MenuFocusPane, MenuOverlayState, MenuTab};

    let Some(root) = game_root() else {
        return;
    };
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

    let car_sgc = ["Cars/XSARA/XSARA.sgc", "Cars/xsara/xsara.sgc"]
        .into_iter()
        .find(|rel| root.join(rel).is_file())
        .map(str::to_string);
    let Some(car_sgc) = car_sgc else {
        return;
    };

    let (w, h) = (1280u32, 720u32);
    let mut renderer = Renderer::new_headless(&SceneData::new()).expect("headless renderer");
    let initial_pipelines = renderer.pipelines_compiled();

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

    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders");
    let _ = std::fs::create_dir_all(&out_dir);

    for (tag, stage_stem, dls_rel, arp_rel, dls_set, dls_event) in cases {
        let mut sopts = StageLoadOptions::new(stage_stem);
        sopts.backdrop_scene = true;
        let mut scene = load_stage(&root, &sopts)
            .unwrap_or_else(|e| panic!("load backdrop {stage_stem}: {e}"));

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

        renderer.reload_scene_keep_overlays(&scene);
        assert_eq!(
            renderer.pipelines_compiled(),
            initial_pipelines,
            "{tag}: reload_scene_keep_overlays must compile 0 new pipelines"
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

        renderer.set_menu(None);
        let clean_rgba = renderer
            .render_to_rgba8(w, h, &cam)
            .unwrap_or_else(|e| panic!("render {tag} backdrop: {e}"));
        rbr_render::save_png(
            out_dir.join(format!("sescene_backdrop_{tag}_1280.png")),
            w,
            h,
            &clean_rgba,
        )
        .expect("save backdrop png");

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
                has_3d_backdrop: false,
                center_menu_4_3: false,
                retail_frontend: None,
            };
            renderer.set_menu(Some(menu.clone()));
            let opaque_scrim = renderer.render_to_rgba8(w, h, &cam).expect("opaque scrim");
            menu.has_3d_backdrop = true;
            renderer.set_menu(Some(menu));
            let glass_scrim = renderer.render_to_rgba8(w, h, &cam).expect("glass scrim");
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

#[test]
fn tier4b_stencil_shadow_volumes_retail_parity_wheels_no_self_shadow_gates_and_multiview() {
    use rbr_formats::ini::{TrackWeatherPreset, WeatherPresetKind};
    use rbr_formats::triples::TriplesConfig;
    use rbr_render::{
        CarShadowFace, CarShadowVolumeMesh, RenderQualityConfig, RendererConfig, TriplesRenderState,
    };

    // 1. Build a synthetic scene with:
    //    - Flat ground at y = 0.0 (unlit bright grey)
    //    - Player car body quad at (-2.2, 0.6, 0.0) (`is_player_car = true, is_car_wheel_shadow_receiver = false`)
    //    - Exterior wheel quad at (+2.2, 0.6, 0.0) (`is_player_car = true, is_car_wheel_shadow_receiver = true`)
    //    - Overhead shadow volume at y = 4.0 covering x = [-4.5, 4.5], z = [-3.0, 3.0] with vertical sun (0, 1, 0)
    //      so its extruded volume encloses ground, wheel, AND car body!
    let mut scene = SceneData::new();
    scene.car_is_dynamic = true;
    scene.car_initial_body_matrix = glam::Mat4::IDENTITY;
    scene.atmosphere.sun_to_dir = Vec3::Y;
    scene.atmosphere.car_shadow_alpha = 0.35;
    scene.atmosphere.car_deep_shadow_alpha = 0.0;
    scene.atmosphere.fog_start = 500.0;
    scene.atmosphere.fog_end = 2000.0;

    let (gv, gi) = push_cw_quad_at(&mut scene, 0.0, 0.0, 0.0, 14.0, 14.0);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        vertex_offset: gv,
        first_index: gi,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.85, 0.85, 0.85, 1.0],
        transform_slot: 0,
        ..DrawSurface::default()
    });
    // Player car body (MUST NOT self-shadow: drawn in `2d-car` AFTER stencil shadow quad!).
    let (bv, bi) = push_cw_quad_at(&mut scene, -2.2, 0.6, 0.0, 0.9, 0.9);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(-2.2, 0.6, 0.0),
        vertex_offset: bv,
        first_index: bi,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.85, 0.85, 0.85, 1.0],
        transform_slot: 1,
        is_player_car: true,
        is_car_wheel_shadow_receiver: false,
        ..DrawSurface::default()
    });
    // Exterior wheel (MUST receive car stencil shadow: drawn BEFORE stencil shadow quad per `0x1001e430`!).
    let (wv, wi) = push_cw_quad_at(&mut scene, 2.2, 0.6, 0.0, 0.9, 0.9);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(2.2, 0.6, 0.0),
        vertex_offset: wv,
        first_index: wi,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.85, 0.85, 0.85, 1.0],
        transform_slot: 1,
        is_player_car: true,
        is_car_wheel_shadow_receiver: true,
        ..DrawSurface::default()
    });
    scene.car_shadow_volumes.push(CarShadowVolumeMesh {
        name: "s_e_body".to_string(),
        transform_slot: 1,
        vertices: vec![
            [-4.5, 4.0, -3.0],
            [-4.5, 4.0, 3.0],
            [4.5, 4.0, 3.0],
            [4.5, 4.0, -3.0],
        ],
        faces: vec![
            CarShadowFace { vertices: [0, 1, 2], normal: [0.0, 1.0, 0.0] },
            CarShadowFace { vertices: [0, 2, 3], normal: [0.0, 1.0, 0.0] },
        ],
    });

    let w = 240u32;
    let h = 180u32;
    let cam = Camera::look_at(Vec3::new(0.0, 6.0, -7.5), Vec3::new(0.0, 0.2, 0.0), 55.0);
    let vp = cam.view_projection(w as f32 / h as f32);
    let sample_world = |rgba: &[u8], pt: Vec3| -> f32 {
        let ndc = vp.project_point3(pt);
        assert!(ndc.x.abs() < 0.95 && ndc.y.abs() < 0.95, "point {pt:?} out of view: {ndc:?}");
        let px = (((ndc.x * 0.5 + 0.5) * w as f32) as u32).clamp(1, w - 2);
        let py = (((0.5 - ndc.y * 0.5) * h as f32) as u32).clamp(1, h - 2);
        let mut sum = 0.0f32;
        for dy in -1i32..=1 {
            for dx in -1i32..=1 {
                let i = (((py as i32 + dy) as u32 * w + (px as i32 + dx) as u32) * 4) as usize;
                sum += (f32::from(rgba[i]) + f32::from(rgba[i + 1]) + f32::from(rgba[i + 2])) / 3.0;
            }
        }
        sum / 9.0
    };

    // Retail exact TFACTOR byte for Car_Shadow_Alpha = 0.35: round((1 - 0.35) * 255) / 255 = 166/255.
    let expected_srgb_factor = ((1.0f32 - 0.35) * 255.0).round() / 255.0;

    // 2. Verify BOTH hardware sRGB (`Rgba8UnormSrgb`, MSAA 4×) AND non-sRGB (`Rgba8Unorm`, MSAA 1×)
    //    match retail `(1 - Car_Shadow_Alpha)` darkening on ground & exterior wheels while leaving
    //    the player car body unshadowed!
    for (label, fmt, msaa) in [
        ("srgb_msaa4", wgpu::TextureFormat::Rgba8UnormSrgb, 4),
        ("unorm_msaa1", wgpu::TextureFormat::Rgba8Unorm, 1),
    ] {
        let mut r = Renderer::new_headless_with_config(
            &scene,
            RendererConfig {
                color_format: fmt,
                msaa_samples: msaa,
                ..RendererConfig::default()
            },
        )
        .expect("headless renderer");

        r.set_shadows_enabled(false);
        let off = r.render_to_rgba8(w, h, &cam).expect("unshadowed");
        assert_eq!(r.last_frame_stats().shadow_draws_submitted, 0);

        r.set_shadows_enabled(true);
        let on = r.render_to_rgba8(w, h, &cam).expect("shadowed");
        assert_eq!(r.last_frame_stats().shadow_draws_submitted, 3, "{label}");

        // Ground directly under shadow volume -> darkened by exact retail `srgb_factor`.
        let g_off = sample_world(&off, Vec3::new(0.0, 0.0, 0.0));
        let g_on = sample_world(&on, Vec3::new(0.0, 0.0, 0.0));
        let g_exp = g_off * expected_srgb_factor;
        assert!(
            g_off > 190.0 && (g_on - g_exp).abs() < 4.5,
            "{label}: ground must darken by retail (1-a)={expected_srgb_factor:.4}: off={g_off:.1}, on={g_on:.1}, exp={g_exp:.1}"
        );

        // Exterior wheel (`is_car_wheel_shadow_receiver = true`) -> darkened by exact retail `srgb_factor`.
        let w_off = sample_world(&off, Vec3::new(2.2, 0.6, 0.0));
        let w_on = sample_world(&on, Vec3::new(2.2, 0.6, 0.0));
        let w_exp = w_off * expected_srgb_factor;
        assert!(
            w_off > 190.0 && (w_on - w_exp).abs() < 4.5,
            "{label}: exterior wheel must receive stencil shadow: off={w_off:.1}, on={w_on:.1}, exp={w_exp:.1}"
        );

        // Player car body (`is_player_car = true`, NOT wheel) -> MUST NOT self-shadow!
        let b_off = sample_world(&off, Vec3::new(-2.2, 0.6, 0.0));
        let b_on = sample_world(&on, Vec3::new(-2.2, 0.6, 0.0));
        assert!(
            b_off > 190.0 && (b_on - b_off).abs() < 1.5,
            "{label}: player car body must NEVER self-shadow: off={b_off:.1}, on={b_on:.1}"
        );

        // Ground outside shadow volume (`z = +4.5`, well past `z = [-3.0, 3.0]`) -> untouched!
        let o_off = sample_world(&off, Vec3::new(0.0, 0.0, 4.5));
        let o_on = sample_world(&on, Vec3::new(0.0, 0.0, 4.5));
        assert!(
            (o_on - o_off).abs() < 1.5,
            "{label}: sunlit ground outside volume must stay unshadowed: off={o_off:.1}, on={o_on:.1}"
        );
    }

    // 3. Retail gates: `RenderCarShadow=false` disables stencil shadow ONLY (NOT `car_dpshad2.tga`),
    //    `Car_Shadow_Alpha <= 1/510`, `cockpit_interior_mode`, and `bumper_camera_mode` all emit 0 draws.
    let mut r = Renderer::new_headless(&scene).expect("gate renderer");
    let mut p_both = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
    p_both.car_shadow_alpha = 0.35;
    p_both.car_deep_shadow_alpha = 0.65;
    r.set_weather_preset(&p_both);
    r.set_render_quality_config(RenderQualityConfig {
        render_car_shadow: false,
        ..RenderQualityConfig::default()
    });
    let _ = r.render_to_rgba8(w, h, &cam).expect("RenderCarShadow=false");
    assert_eq!(
        r.last_frame_stats().shadow_draws_submitted,
        0,
        "RenderCarShadow=false must disable stencil shadows"
    );
    assert!(
        r.car_drop_shadow_active(),
        "RenderCarShadow=false must NOT disable car_dpshad2.tga drop shadow"
    );
    r.set_render_quality_config(RenderQualityConfig::default());

    let mut p_tiny = p_both.clone();
    p_tiny.car_shadow_alpha = 0.001; // <= 1/510 -> rounds to 255/255 = invisible
    r.set_weather_preset(&p_tiny);
    let _ = r.render_to_rgba8(w, h, &cam).expect("tiny alpha");
    assert_eq!(r.last_frame_stats().shadow_draws_submitted, 0);
    r.set_weather_preset(&p_both);

    r.set_cockpit_interior_mode(true);
    let _ = r.render_to_rgba8(w, h, &cam).expect("cockpit");
    assert_eq!(
        r.last_frame_stats().shadow_draws_submitted,
        0,
        "cockpit interior view must disable car stencil shadows"
    );
    r.set_cockpit_interior_mode(false);

    r.set_bumper_camera_mode(true);
    let _ = r.render_to_rgba8(w, h, &cam).expect("bumper");
    assert_eq!(
        r.last_frame_stats().shadow_draws_submitted,
        0,
        "bumper camera must disable car stencil shadows"
    );
    r.set_bumper_camera_mode(false);

    // 4. Multi-view (`openRBRTriples` 3×1 at MSAA 4×): 3 views × 3 draws = 9, center viewport shadowed,
    //    stencil atomically cleared to 0 per viewport with zero cross-viewport corruption.
    let (tw, th) = (480u32, 120u32);
    r.set_triples_state(TriplesRenderState {
        enabled: true,
        config: TriplesConfig::default_triple(160, 120),
        ..Default::default()
    });
    let mut p_tri = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
    p_tri.car_shadow_alpha = 0.40;
    p_tri.car_deep_shadow_alpha = 0.0;
    r.set_weather_preset(&p_tri);
    r.set_shadows_enabled(false);
    let tri_off = r.render_to_rgba8(tw, th, &cam).expect("triples off");
    r.set_shadows_enabled(true);
    let tri_on = r.render_to_rgba8(tw, th, &cam).expect("triples on");
    assert_eq!(
        r.last_frame_stats().shadow_draws_submitted,
        9,
        "3-view Triples must emit 3 stencil draws per view (9 total)"
    );
    let center_off = mean_center_rgb(&tri_off, tw, th, 8);
    let center_on = mean_center_rgb(&tri_on, tw, th, 8);
    assert!(
        center_on[0] + 25.0 < center_off[0],
        "Triples center viewport must receive stencil shadow: off={center_off:?}, on={center_on:?}"
    );
    r.set_triples_state(TriplesRenderState::default());

    // 5. Shipped car (`Cars/xsara/xsara.sgc`) loads real `(17, 0)` `car_shadow_volumes` and casts
    //    stencil shadow, whereas ghost car (`as_ghost = true`) loads 0 shadow volumes (`0x1001f3f1`).
    if let Some(root) = game_root()
        && root.join("Cars/xsara/xsara.sgc").is_file()
    {
        let mut car_scene = SceneData::new();
        car_scene.game_root = Some(root.clone());
        car_scene.atmosphere.sun_to_dir = Vec3::new(0.45, 0.80, -0.38).normalize();
        car_scene.atmosphere.car_shadow_alpha = 0.45;
        car_scene.atmosphere.car_deep_shadow_alpha = 0.0;
        let (gv2, gi2) = push_cw_quad_at(&mut car_scene, 0.0, 0.0, 0.0, 20.0, 20.0);
        car_scene.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            bounds_center: Vec3::ZERO,
            vertex_offset: gv2,
            first_index: gi2,
            index_count: 6,
            tex0: 0,
            lit: false,
            base_color: [0.85, 0.85, 0.85, 1.0],
            transform_slot: 0,
            ..DrawSurface::default()
        });
        let mut co = CarLoadOptions::new("Cars/xsara/xsara.sgc");
        co.dynamic_car = true;
        load_car_into_scene(&root, &co, &mut car_scene).expect("load xsara");
        let total_sv_faces: usize = car_scene
            .car_shadow_volumes
            .iter()
            .map(|m| m.faces.len())
            .sum();
        assert!(
            !car_scene.car_shadow_volumes.is_empty() && total_sv_faces >= 100,
            "xsara.sgc must load real (17, 0) shadow volumes: meshes={}, faces={total_sv_faces}",
            car_scene.car_shadow_volumes.len()
        );
        let mut cr = Renderer::new_headless(&car_scene).expect("xsara renderer");
        let car_cam = Camera::look_at(Vec3::new(-4.5, 3.2, -5.5), Vec3::new(0.0, 0.4, 0.0), 50.0);
        cr.set_shadows_enabled(false);
        let car_off = cr.render_to_rgba8(240, 180, &car_cam).expect("xsara off");
        cr.set_shadows_enabled(true);
        let car_on = cr.render_to_rgba8(240, 180, &car_cam).expect("xsara on");
        assert_eq!(cr.last_frame_stats().shadow_draws_submitted, 3);
        let dark_px = count_diff_pixels(&car_off, &car_on, 20);
        assert!(
            dark_px > 200,
            "xsara.sgc stencil shadow must visibly darken ground pixels (dark_px={dark_px})"
        );

        // Ghost car NEVER loads or casts stencil shadows (`HedgeHog3D.dll!0x1001f3f1`).
        let mut ghost_scene = SceneData::new();
        ghost_scene.game_root = Some(root.clone());
        let mut go = CarLoadOptions::new("Cars/xsara/xsara.sgc");
        go.as_ghost = true;
        load_car_into_scene(&root, &go, &mut ghost_scene).expect("load ghost xsara");
        assert!(
            ghost_scene.car_shadow_volumes.is_empty(),
            "ghost car must load 0 car_shadow_volumes"
        );
        let mut gr = Renderer::new_headless(&ghost_scene).expect("ghost renderer");
        let _ = gr.render_to_rgba8(120, 90, &car_cam).expect("ghost frame");
        assert_eq!(gr.last_frame_stats().shadow_draws_submitted, 0);
    }
}

/// Discriminating regression test for all Tier 4B checkpoint parity audit findings:
/// - `T4B-G-O1-1`: first-match per `e_*` mesh attachment (`OPEL_MANTA_400`, `skoda_130LR`, `500_Abarth_R3T`)
/// - `T4B-G-O1-2`: strict explicit `CarRim`/`CarTire` only (`vw_golf_86`, `fabia_rs_rally2` empty shaders)
/// - `T4B-G-O1-3`: transparent exterior `CarRim`/`CarTire` drawn pre-shadow (`208_T16_R5_evo` + GPU pixel check)
/// - `T4B-G-O1-4`: `i_*` `CarRim`/`CarTire` (`126P` `i_steeringwheel` `preview_only`) excluded from pre-shadow
/// - `T4B-G-O1-5` (`STAGE-B-S6-15`): hidden detached panel (`world_matrix: None`) retains retail `0x10015820` shadow
/// - `T4B-C-O1-1`: `.sgs` animated Driver/CoDriver crew rendered post-shadow (no roof self-shadowing)
/// - `T4B-C-O1-2`: roof whip antennas rendered independently of `ParticleQuality::Off` and VR `render_particles = false`
#[test]
fn tier4b_checkpoint_audit_regressions_attachment_wheels_crew_detached_and_antennas() {
    use glam::Mat4;
    use rbr_formats::ini::ParticleQualityPreset;
    use rbr_render::{
        CarShadowFace, CarShadowVolumeMesh, CrewRole, DetachedPanelPose, RenderQualityConfig,
        TyreKind, VrOutputMode, VrRenderState,
    };

    // --- Part A: Shipped corpus regressions (T4B-G-O1-1, T4B-G-O1-2, T4B-G-O1-3, T4B-G-O1-4, T4B-C-O1-1) ---
    if let Some(root) = game_root() {
        // T4B-G-O1-1: duplicate `(17, 0)` names must attach at most 1 shadow volume per `e_*` mesh.
        if root.join("Cars/OPEL_MANTA_400/OPEL_MANTA_400.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/OPEL_MANTA_400/OPEL_MANTA_400.sgc");
            o.dynamic_car = true;
            load_car_into_scene(&root, &o, &mut s).expect("load OPEL_MANTA_400");
            let door_l_cnt = s
                .car_shadow_volumes
                .iter()
                .filter(|m| m.name == "s_door_l")
                .count();
            assert_eq!(
                door_l_cnt, 1,
                "T4B-G-O1-1: OPEL_MANTA_400 must attach only first s_door_l to e_door_l (got {door_l_cnt})"
            );
        }
        if root.join("Cars/skoda_130LR/skoda_130LR.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/skoda_130LR/skoda_130LR.sgc");
            o.dynamic_car = true;
            o.tyre = TyreKind::Gravel;
            load_car_into_scene(&root, &o, &mut s).expect("load skoda_130LR");
            let wheel_cnt = s
                .car_shadow_volumes
                .iter()
                .filter(|m| m.name.contains("_wheel_"))
                .count();
            assert_eq!(
                wheel_cnt, 4,
                "T4B-G-O1-1: skoda_130LR gravel must attach 4 wheel shadow volumes, not 8 (got {wheel_cnt})"
            );
        }
        if root.join("Cars/500_Abarth_R3T/500_Abarth_R3T.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/500_Abarth_R3T/500_Abarth_R3T.sgc");
            o.dynamic_car = true;
            o.tyre = TyreKind::Snow;
            load_car_into_scene(&root, &o, &mut s).expect("load 500_Abarth_R3T");
            let rf_cnt = s
                .car_shadow_volumes
                .iter()
                .filter(|m| m.name == "s_wheel_snow_rf")
                .count();
            let wheel_cnt = s
                .car_shadow_volumes
                .iter()
                .filter(|m| m.name.contains("_wheel_"))
                .count();
            assert_eq!(
                (rf_cnt, wheel_cnt),
                (1, 3),
                "T4B-G-O1-1: 500_Abarth_R3T snow has duplicate s_wheel_snow_rf and must attach (rf=1, total=3), not (2, 4)"
            );
        }

        // T4B-G-O1-2: vw_golf_86 gravel `e_wheel_gravel_*` FB2 has empty shader `""` -> NOT pre-shadow!
        if root.join("Cars/vw_golf_86/vw_golf_86.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/vw_golf_86/vw_golf_86.sgc");
            o.dynamic_car = true;
            o.tyre = TyreKind::Gravel;
            load_car_into_scene(&root, &o, &mut s).expect("load vw_golf_86");
            let wheel_non_recv = s
                .draws
                .iter()
                .filter(|d| (2..=5).contains(&d.transform_slot) && !d.is_car_wheel_shadow_receiver)
                .count();
            assert!(
                wheel_non_recv >= 4,
                "T4B-G-O1-2: vw_golf_86 empty-shader gravel wheel FaceBlocks must NOT be pre-shadow receivers (count={wheel_non_recv})"
            );
        }
        if root.join("Cars/fabia_rs_rally2/fabia_rs_rally2.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/fabia_rs_rally2/fabia_rs_rally2.sgc");
            o.dynamic_car = true;
            o.tyre = TyreKind::Gravel;
            load_car_into_scene(&root, &o, &mut s).expect("load fabia_rs_rally2");
            let wheel_non_recv = s
                .draws
                .iter()
                .filter(|d| (2..=5).contains(&d.transform_slot) && !d.is_car_wheel_shadow_receiver)
                .count();
            assert!(
                wheel_non_recv >= 4,
                "T4B-G-O1-2: fabia_rs_rally2 omitted-shader gravel wheel FaceBlocks must NOT be pre-shadow receivers (count={wheel_non_recv})"
            );
        }

        // T4B-G-O1-3: 208_T16_R5_evo snow transparent CarRim/CarTire FaceBlocks MUST be pre-shadow receivers.
        if root.join("Cars/208_T16_R5_evo/208_T16_R5_evo.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/208_T16_R5_evo/208_T16_R5_evo.sgc");
            o.dynamic_car = true;
            o.tyre = TyreKind::Snow;
            load_car_into_scene(&root, &o, &mut s).expect("load 208_T16_R5_evo");
            let trans_wheel_recv = s
                .draws
                .iter()
                .filter(|d| {
                    d.layer == RenderLayer::Transparent
                        && d.is_car_wheel_shadow_receiver
                        && !d.car_plastic_opacity
                })
                .count();
            assert!(
                trans_wheel_recv >= 4,
                "T4B-G-O1-3: 208_T16_R5_evo transparent snow CarRim/CarTire must be pre-shadow receivers (count={trans_wheel_recv})"
            );
        }

        // T4B-G-O1-4: 126P `i_steeringwheel` (CarTire shader, preview_only fallback) MUST NOT be pre-shadow.
        if root.join("Cars/126P/126p.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/126P/126p.sgc");
            o.dynamic_car = false;
            o.preview_only = true;
            load_car_into_scene(&root, &o, &mut s).expect("load 126P preview");
            let bad_sw = s
                .draws
                .iter()
                .filter(|d| {
                    d.cockpit_part == rbr_render::CockpitPartKind::SteeringWheel
                        && d.is_car_wheel_shadow_receiver
                })
                .count();
            assert_eq!(
                bad_sw, 0,
                "T4B-G-O1-4: 126P i_steeringwheel (bucket 0) must never be a pre-shadow wheel receiver"
            );
        }

        // T4B-C-O1-1: `.sgs` animated Driver/CoDriver on shipped `xsara.sgc` MUST be post-shadow player car draws.
        if root.join("Cars/xsara/xsara.sgc").is_file() {
            let mut s = SceneData::new();
            s.game_root = Some(root.clone());
            let mut o = CarLoadOptions::new("Cars/xsara/xsara.sgc");
            o.dynamic_car = true;
            load_car_into_scene(&root, &o, &mut s).expect("load xsara with .sgs crew");
            let crew_draws: Vec<_> = s.draws.iter().filter(|d| d.crew_role.is_some()).collect();
            assert!(
                !crew_draws.is_empty(),
                "xsara.sgc must load animated .sgs crew draws"
            );
            assert!(
                crew_draws
                    .iter()
                    .all(|d| d.is_player_car && !d.is_car_wheel_shadow_receiver),
                "T4B-C-O1-1: all .sgs Driver/CoDriver draws must be post-shadow player car draws"
            );
        }
    }

    // --- Part B: Synthetic GPU regressions (T4B-G-O1-3 transparent wheel, T4B-G-O1-5 hidden panel,
    //             T4B-C-O1-1 crew non-self-shadow, T4B-C-O1-2 whip antenna with ParticleQuality=Off) ---
    let mut scene = SceneData::new();
    scene.atmosphere.sun_to_dir = Vec3::Y;
    scene.atmosphere.car_shadow_alpha = 0.50;
    scene.atmosphere.car_deep_shadow_alpha = 0.0;
    scene.car_antenna_chains = vec![[
        Vec3::new(0.0, 0.2, 0.0),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, 0.8, 0.0),
        Vec3::new(0.0, 1.1, 0.0),
    ]];

    let push_quad = |sc: &mut SceneData, cx: f32, y: f32, cz: f32, hx: f32, hz: f32| -> (u32, u32) {
        let vb = sc.vertices.len() as u32;
        let ib = sc.indices.len() as u32;
        for pos in [
            [cx - hx, y, cz - hz],
            [cx - hx, y, cz + hz],
            [cx + hx, y, cz + hz],
            [cx + hx, y, cz - hz],
        ] {
            sc.vertices.push(GpuVertex {
                position: pos,
                normal: [0.0, 1.0, 0.0],
                color: [1.0; 4],
                uv0: [0.0; 2],
                uv1: [0.0; 2],
                uv2: [0.0; 2],
                uv3: [0.0; 2],
                weights: [0.0; 2],
            });
        }
        sc.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
        (vb, ib)
    };
    let make_box_sv = |name: &str, slot: u32, cx: f32, y0: f32, y1: f32, h: f32| -> CarShadowVolumeMesh {
        CarShadowVolumeMesh {
            name: name.to_string(),
            transform_slot: slot,
            vertices: vec![
                [cx - h, y1, -h],
                [cx - h, y1, h],
                [cx + h, y1, h],
                [cx + h, y1, -h],
                [cx - h, y0, -h],
                [cx - h, y0, h],
                [cx + h, y0, h],
                [cx + h, y0, -h],
            ],
            faces: vec![
                CarShadowFace { vertices: [0, 1, 2], normal: [0.0, 1.0, 0.0] },
                CarShadowFace { vertices: [0, 2, 3], normal: [0.0, 1.0, 0.0] },
            ],
        }
    };

    // Bright ground plane covering [-10, 10]
    let (gv, gi) = push_quad(&mut scene, 0.0, 0.0, 0.0, 10.0, 10.0);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        vertex_offset: gv,
        first_index: gi,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.85, 0.85, 0.85, 1.0],
        transform_slot: 0,
        ..DrawSurface::default()
    });
    // Left (-3.0): Transparent exterior `CarRim`/`CarTire` wheel receiver (must be darkened pre-shadow!)
    let (wv, wi) = push_quad(&mut scene, -3.0, 0.4, 0.0, 0.9, 0.9);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Transparent,
        lod: LodClass::Always,
        bounds_center: Vec3::new(-3.0, 0.4, 0.0),
        vertex_offset: wv,
        first_index: wi,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.85, 0.85, 0.85, 0.90],
        transform_slot: 1,
        is_player_car: true,
        is_car_wheel_shadow_receiver: true,
        ..DrawSurface::default()
    });
    scene
        .car_shadow_volumes
        .push(make_box_sv("s_e_body", 1, -3.0, 2.0, 2.5, 1.2));

    // Center (0.0): Post-shadow `.sgs` Driver crew quad (must NOT self-shadow!)
    let (cv, ci) = push_quad(&mut scene, 0.0, 0.4, 0.0, 0.9, 0.9);
    scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(0.0, 0.4, 0.0),
        vertex_offset: cv,
        first_index: ci,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.85, 0.85, 0.85, 1.0],
        transform_slot: 1,
        crew_role: Some(CrewRole::Driver),
        is_player_car: true,
        is_car_wheel_shadow_receiver: false,
        ..DrawSurface::default()
    });
    scene
        .car_shadow_volumes
        .push(make_box_sv("s_e_roof", 1, 0.0, 2.0, 2.5, 1.2));

    // Right (+3.0): Detachable panel (slot 12 = panel 0) shadow volume
    scene
        .car_shadow_volumes
        .push(make_box_sv("s_bonnet", 12, 3.0, 2.0, 2.5, 1.0));

    let mut r = Renderer::new_headless(&scene).expect("audit renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 10.0, -0.01), Vec3::ZERO, 50.0);
    let (w, h) = (256u32, 160u32);
    let vp = cam.view_projection(w as f32 / h as f32);
    let sample_world = |img: &[u8], x_world: f32, y_world: f32| -> f32 {
        let clip = vp * glam::Vec4::new(x_world, y_world, 0.0, 1.0);
        let ndc = clip.truncate() / clip.w;
        let px = ((ndc.x * 0.5 + 0.5) * w as f32).round() as isize;
        let py = ((0.5 - ndc.y * 0.5) * h as f32).round() as isize;
        let mut sum = 0.0f32;
        let mut cnt = 0.0f32;
        for dy in -2isize..=2 {
            for dx in -2isize..=2 {
                let ix = (px + dx).clamp(0, w as isize - 1) as usize;
                let iy = (py + dy).clamp(0, h as isize - 1) as usize;
                sum += f32::from(img[(iy * w as usize + ix) * 4]);
                cnt += 1.0;
            }
        }
        sum / cnt
    };

    // Hide detachable panel 0 (`detached: true, world_matrix: None`) -> visual hidden, retail shadow stays!
    let mut panels = [DetachedPanelPose::default(); 7];
    panels[0] = DetachedPanelPose {
        detached: true,
        world_matrix: None,
        local_offset: None,
    };
    r.set_detached_panels(panels);

    r.set_shadows_enabled(false);
    let img_off = r.render_to_rgba8(w, h, &cam).expect("audit shadows off");
    r.set_shadows_enabled(true);
    let img_on = r.render_to_rgba8(w, h, &cam).expect("audit shadows on");

    // T4B-G-O1-3 check: transparent CarRim/CarTire at x=-3.0 MUST be darkened by stencil shadow.
    let wheel_off = sample_world(&img_off, -3.0, 0.4);
    let wheel_on = sample_world(&img_on, -3.0, 0.4);
    assert!(
        wheel_on + 35.0 < wheel_off,
        "T4B-G-O1-3: transparent exterior CarRim/CarTire must receive stencil shadow: off={wheel_off:.1}, on={wheel_on:.1}"
    );

    // T4B-C-O1-1 check: post-shadow Driver crew at x=0.0 MUST NOT self-shadow.
    let crew_off = sample_world(&img_off, 0.0, 0.4);
    let crew_on = sample_world(&img_on, 0.0, 0.4);
    assert!(
        (crew_on - crew_off).abs() <= 2.0,
        "T4B-C-O1-1: Driver crew must not self-shadow under roof volume: off={crew_off:.1}, on={crew_on:.1}"
    );

    // T4B-G-O1-5 check (`STAGE-B-S6-15`): hidden detached panel at x=+3.0 retains retail 0x10015820 shadow.
    let panel_off = sample_world(&img_off, 3.0, 0.0);
    let panel_on = sample_world(&img_on, 3.0, 0.0);
    assert!(
        panel_on + 35.0 < panel_off,
        "T4B-G-O1-5: hidden detached panel must preserve retail 0x10015820 chassis-bound shadow: off={panel_off:.1}, on={panel_on:.1}"
    );

    // T4B-C-O1-2 check: roof whip antennas MUST remain visible when ParticleQuality=Off AND VR render_particles=false.
    let rq = RenderQualityConfig {
        particle_quality: ParticleQualityPreset::Off,
        ..RenderQualityConfig::default()
    };
    let mut vr = VrRenderState {
        output_mode: VrOutputMode::LeftEyeMirror,
        ..VrRenderState::default()
    };
    vr.config.render_particles = false;
    let ant_cam = Camera::look_at(Vec3::new(0.0, 0.55, -0.75), Vec3::new(0.0, 0.55, 0.0), 35.0);
    // White backdrop wall behind the antenna at z = +1.0
    let mut ant_scene = SceneData::new();
    ant_scene.car_antenna_chains = scene.car_antenna_chains.clone();
    let vb = ant_scene.vertices.len() as u32;
    let ib = ant_scene.indices.len() as u32;
    for pos in [
        [-3.0, -2.0, 1.0],
        [-3.0, 3.0, 1.0],
        [3.0, 3.0, 1.0],
        [3.0, -2.0, 1.0],
    ] {
        ant_scene.vertices.push(GpuVertex {
            position: pos,
            normal: [0.0, 0.0, -1.0],
            color: [1.0; 4],
            uv0: [0.0; 2],
            uv1: [0.0; 2],
            uv2: [0.0; 2],
            uv3: [0.0; 2],
            weights: [0.0; 2],
        });
    }
    ant_scene.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    ant_scene.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        bounds_center: Vec3::new(0.0, 0.5, 1.0),
        vertex_offset: vb,
        first_index: ib,
        index_count: 6,
        tex0: 0,
        lit: false,
        base_color: [0.95, 0.95, 0.95, 1.0],
        transform_slot: 0,
        ..DrawSurface::default()
    });
    let mut ar = Renderer::new_headless(&ant_scene).expect("antenna renderer");
    ar.set_render_quality_config(rq);
    ar.set_vr_state(vr);
    ar.update_car_antennas(Mat4::IDENTITY, false, 1.0 / 60.0);
    let ant_hidden = ar.render_to_rgba8(320, 240, &ant_cam).expect("ant hidden");
    ar.update_car_antennas(Mat4::IDENTITY, true, 1.0 / 60.0);
    let ant_shown = ar.render_to_rgba8(320, 240, &ant_cam).expect("ant shown");
    let ant_diff_px = count_diff_pixels(&ant_hidden, &ant_shown, 20);
    assert!(
        ant_diff_px >= 10,
        "T4B-C-O1-2: roof whip antenna must stay visible under ParticleQuality::Off & VR render_particles=false (diff_px={ant_diff_px})"
    );
}

#[test]
fn multiview_glow_post_process_seam_isolation_gpu() {
    use rbr_formats::triples::TriplesConfig;
    use rbr_render::{RetailImageFilter, TriplesRenderState};

    // R1-A5-1 (`A5-O2-1`): End-to-end GPU test verifying `PostProcessRenderer` (`post_process.rs:693`)
    // AND `fs_glow_combine` (`post_process.wgsl:166`) isolate quarter-res `Glow` bilinear sampling
    // across adjacent multi-view (`openRBRTriples` 3×1) viewports so bright white center view
    // (`x = 160`) bleeds ZERO glow into the pure-black left view's rightmost seam column (`x = 159`).
    let mut scene = SceneData::new();
    scene.atmosphere.fog_start = 1e6;
    scene.atmosphere.fog_end = 2e6;
    let push_quad = |s: &mut SceneData, pts: [[f32; 3]; 4], normal: [f32; 3], color: [f32; 4]| {
        let vb = s.vertices.len() as u32;
        let ib = s.indices.len() as u32;
        for pos in pts {
            s.vertices.push(GpuVertex {
                position: pos,
                normal,
                color: [1.0; 4],
                uv0: [0.0; 2],
                uv1: [0.0; 2],
                uv2: [0.0; 2],
                uv3: [0.0; 2],
                weights: [0.0; 2],
            });
        }
        s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            bounds_center: Vec3::from(pts[0]),
            vertex_offset: vb,
            first_index: ib,
            index_count: 6,
            tex0: 0,
            lit: false,
            base_color: color,
            transform_slot: 0,
            ..DrawSurface::default()
        });
    };
    // Center monitor faces `+Z`: pure white unlit quad filling center monitor (`x = 160..320`).
    push_quad(
        &mut scene,
        [[-1.0, -3.0, 1.5], [-1.0, 3.0, 1.5], [1.0, 3.0, 1.5], [1.0, -3.0, 1.5]],
        [0.0, 0.0, -1.0],
        [1.0, 1.0, 1.0, 1.0],
    );
    // Left monitor (rotated outward with bezel angle) sees pure black walls on BOTH `+X` and `-X`
    // as well as `-Z` so `x = 0..159` is guaranteed pure black while `x = 160` is pure white!
    push_quad(
        &mut scene,
        [[1.5, -3.0, -3.0], [1.5, 3.0, -3.0], [1.5, 3.0, 3.0], [1.5, -3.0, 3.0]],
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    );
    push_quad(
        &mut scene,
        [[-1.5, -3.0, -3.0], [-1.5, 3.0, -3.0], [-1.5, 3.0, 3.0], [-1.5, -3.0, 3.0]],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    );
    push_quad(
        &mut scene,
        [[-3.0, -3.0, -1.5], [-3.0, 3.0, -1.5], [3.0, 3.0, -1.5], [3.0, -3.0, -1.5]],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 0.0, 1.0],
    );
    let mut r = Renderer::new_headless(&scene).expect("glow seam renderer");
    let (w, h) = (480u32, 120u32);
    let mut tri_cfg = TriplesConfig::default_triple(160, 120);
    // Rotate left monitor 25° outward so its rightmost edge (`x = 159`) looks cleanly at the
    // black side wall rather than overlapping the center monitor's white quad.
    if let Some(left) = tri_cfg.left.as_mut() {
        left.angle = 25.0;
    }
    r.set_triples_state(TriplesRenderState {
        enabled: true,
        config: tri_cfg,
        ..Default::default()
    });
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 1.5), 50.0);

    r.set_image_filter(RetailImageFilter::Off);
    let off = r.render_to_rgba8(w, h, &cam).expect("triples glow off");
    r.set_image_filter(RetailImageFilter::Glow);
    let glow = r.render_to_rgba8(w, h, &cam).expect("triples glow on");

    let px_max_rgb = |img: &[u8], x: u32, y: u32| -> u8 {
        let i = ((y * w + x) * 4) as usize;
        img[i].max(img[i + 1]).max(img[i + 2])
    };
    let y_mid = h / 2;
    assert_eq!(
        px_max_rgb(&off, 159, y_mid),
        0,
        "sanity: left viewport seam x=159 must be pure black with filter Off"
    );
    assert!(
        px_max_rgb(&off, 160, y_mid) >= 200,
        "sanity: center viewport seam x=160 must be bright white with filter Off (got {})",
        px_max_rgb(&off, 160, y_mid)
    );
    let seam_left_glow = (20..100).map(|y| px_max_rgb(&glow, 159, y)).max().unwrap_or(0);
    assert!(
        seam_left_glow <= 2,
        "R1-A5-1 / A5-O2-1: quarter-res Glow must not bleed across seam x=160 -> x=159 (max RGB={seam_left_glow})"
    );
}
