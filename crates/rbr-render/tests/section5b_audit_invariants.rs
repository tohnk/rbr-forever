//! Phase 5 Section 5b (`rbr-render`) audit invariant & regression test suite.
//!
//! Each test discriminates a real bug surfaced in the Section 5b audit (High / Medium / Low)
//! against real shipped RSF game assets and headless Metal/wgpu rendering.

use std::path::PathBuf;

use glam::{Mat3, Mat4, Vec3};
use rbr_formats::dds::{DdsFormat, DdsImage, DdsMipLevel};
use rbr_formats::ini::{
    CarLightFlareDef, CarLightKind, TextureFilenameMap, TrackWeatherPreset, WeatherPresetKind,
};
use rbr_render::btb_loader::load_btb_stage;
use rbr_render::camera::aabb_distance_sq;
use rbr_render::particle_atlas::{ShippedSpriteAtlases, WS_LAYER_SNOW_ADD, WS_LAYER_WIPER_TRAIL};
use rbr_render::scene::{LodClass, TextureAsset, WIPER_LEFT_SLOT, WIPER_RIGHT_SLOT};
use rbr_render::{
    Atmosphere, BtbShaderMode, Camera, CarLoadOptions, DrawSurface, DynamicPropRenderItem,
    EffectSurfaceKind, GpuVertex, MenuFocusPane, MenuOverlayState, MenuTab, RenderLayer, Renderer,
    SceneData, StageLoadOptions, StageStartPose, StartClockDisplayState, VehicleLightState,
    WheelEffectInput, WindscreenOverlayInput, load_animated_character_into_scene,
    load_car_into_scene, load_stage, spawn_stage_start_marshals,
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

fn make_draw(vbase: u32, ibase: u32, layer: RenderLayer, lod: LodClass) -> DrawSurface {
    DrawSurface {
        layer,
        lod,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::splat(f32::INFINITY),
        bounds_max: Vec3::splat(f32::NEG_INFINITY),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset: vbase,
        first_index: ibase,
        index_count: 6,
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
    }
}

#[test]
fn s5b_h1_stage_texture_filename_map_dat_and_ini_resolve_deduplicated_stages() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. Binary `Maps/TextureFilenameMap.dat` parses all 6,970 RSF dedup pairs cleanly.
    let dat_bytes = std::fs::read(root.join("Maps/TextureFilenameMap.dat")).expect("read dat");
    let dat_map = TextureFilenameMap::parse_dat_bytes(&dat_bytes);
    assert_eq!(dat_map.len(), 6970, "expected 6,970 pairs in TextureFilenameMap.dat");

    // 2. Stages that previously resolved 0/40, 0/34, 0/45 textures must now resolve 100%.
    for stem in ["Maps/track-23_O", "Maps/track-41_O", "Maps/track-64_O"] {
        if !root.join(format!("{stem}.lbs")).is_file() {
            continue;
        }
        let scene = load_stage(&root, &StageLoadOptions::new(stem)).expect("load stage");
        assert!(
            scene.stage_textures_total > 0
                && scene.stage_textures_resolved == scene.stage_textures_total,
            "{stem} must resolve 100% of stage textures (got {}/{})",
            scene.stage_textures_resolved,
            scene.stage_textures_total
        );
    }

    // 3. Subfolder `TextureFilenameMap151.ini` remaps cleanly in wet weather.
    if root.join("Maps/151-Bergheim/track-151_M.lbs").is_file() {
        let mut opts = StageLoadOptions::new("Maps/151-Bergheim/track-151_M");
        opts.condition = "wet".to_string();
        let scene = load_stage(&root, &opts).expect("load Bergheim wet");
        assert!(
            scene.stage_textures_total > 0
                && scene.stage_textures_resolved == scene.stage_textures_total,
            "151-Bergheim wet must resolve 100% of stage textures (got {}/{})",
            scene.stage_textures_resolved,
            scene.stage_textures_total
        );
    }
}

#[test]
fn s5b_h2_switch_notused_meshes_hidden_and_inactive_extra_lightpod_flares_skipped() {
    let Some(root) = game_root() else {
        return;
    };

    // `124_Abarth_RGT`: `Point_light_bon1..4` have `Active = false` optional night lightpods and
    // must not emit floating daytime headlight flares, while standard `_lf`/`_rf` headlights remain.
    if root.join("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc").is_file() {
        let mut scene = SceneData::new();
        let opts = CarLoadOptions::new("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc");
        load_car_into_scene(&root, &opts, &mut scene).expect("load 124_Abarth_RGT");
        assert!(
            !scene
                .car_light_flares
                .iter()
                .any(|f| f.car_part.to_ascii_lowercase().contains("bon")),
            "inactive optional bonnet lightpod flares must be excluded: {:?}",
            scene
                .car_light_flares
                .iter()
                .map(|f| &f.car_part)
                .collect::<Vec<_>>()
        );
        assert!(
            scene
                .car_light_flares
                .iter()
                .any(|f| f.kind == CarLightKind::Headlight),
            "primary headlights must still emit flares"
        );
    }

    // `YARIS_WRC18` and `i20_WRC_21` author `Switch = true, Predicate = NotUsed` on static crew &
    // disabled lightpods/lamps; verify loading succeeds cleanly with disabled `_lit` meshes excluded.
    for car_rel in [
        "Cars/YARIS_WRC18/YARIS_WRC18.sgc",
        "Cars/i20_WRC_21/i20_wrc_21.sgc",
    ] {
        if !root.join(car_rel).is_file() {
            continue;
        }
        let mut scene = SceneData::new();
        let opts = CarLoadOptions::new(car_rel);
        load_car_into_scene(&root, &opts, &mut scene).expect("load car");
        assert!(!scene.draws.is_empty(), "{car_rel} must still draw valid exterior body");
    }
}

#[test]
fn s5b_h3_h4_btb_missing_tex_cache_and_two_pass_transparent_decals() {
    // H3: Synthetic BTB stage with 2 spatial cells referencing the same missing secondary texture.
    // Both cells must resolve `tex2 = None, tex3 = None` (never caching `Some(0)` `<white>`).
    let tmp = std::env::temp_dir().join("rbr_s5b_h3_btb_test");
    let _ = std::fs::remove_dir_all(&tmp);
    let track_dir = tmp.join("RX_CONTENT/Tracks/TestBtb");
    let objs_dir = track_dir.join("Objects");
    let tex_dir = track_dir.join("Textures");
    std::fs::create_dir_all(&objs_dir).unwrap();
    std::fs::create_dir_all(&tex_dir).unwrap();
    std::fs::write(
        track_dir.join("spawn.ini"),
        "[SPAWN]\nm12=0\nm13=0\nm14=0\nangleZ=0\n",
    )
    .unwrap();
    std::fs::write(
        track_dir.join("materials.ini"),
        "[MATERIALS]\n[mat_a]\neffectName=BTB_DiffuseMultiplyAdd\ntechniqueName=Default\ndiffuseTexture=missing_diff.dds\nmultiplierTexture=missing_mul.dds\nadditiveTexture=missing_add.dds\n",
    )
    .unwrap();
    std::fs::write(
        track_dir.join("objectlist.ini"),
        "[OBJECTS]\ncount=1\n[Object_0]\nfile=o_cells\nxform=o_cells\ncloneCount=2\nLODIn=0\nLODOut=1000\nVisible=1\nDrawInstanced=0\nShadowCaster=0\nCollisionModel=-1\n",
    )
    .unwrap();
    // Build minimal binary DirectX `.x` (`xof 0303bin 0032`) with 1 triangle using `mat_a`,
    // plus a 2-instance `.xform` placing clones in two distant spatial cells (`x = 0` and `x = 200`).
    fn push_x_name(buf: &mut Vec<u8>, s: &str) {
        buf.extend_from_slice(&1u16.to_le_bytes());
        buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
        buf.extend_from_slice(s.as_bytes());
    }
    fn push_x_str(buf: &mut Vec<u8>, s: &str) {
        buf.extend_from_slice(&2u16.to_le_bytes());
        buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
        buf.extend_from_slice(s.as_bytes());
    }
    fn push_x_ints(buf: &mut Vec<u8>, vals: &[u32]) {
        buf.extend_from_slice(&6u16.to_le_bytes());
        buf.extend_from_slice(&(vals.len() as u32).to_le_bytes());
        for &v in vals {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
    fn push_x_floats(buf: &mut Vec<u8>, vals: &[f32]) {
        buf.extend_from_slice(&7u16.to_le_bytes());
        buf.extend_from_slice(&(vals.len() as u32).to_le_bytes());
        for &v in vals {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
    let mut x_bin = Vec::new();
    x_bin.extend_from_slice(b"xof 0303bin 0032");
    push_x_name(&mut x_bin, "Mesh");
    x_bin.extend_from_slice(&10u16.to_le_bytes()); // {
    push_x_ints(&mut x_bin, &[3]); // 3 verts
    push_x_floats(&mut x_bin, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
    push_x_ints(&mut x_bin, &[1, 3, 0, 1, 2]); // 1 tri: 3 indices (0, 1, 2)
    push_x_name(&mut x_bin, "MeshMaterialList");
    x_bin.extend_from_slice(&10u16.to_le_bytes()); // {
    push_x_ints(&mut x_bin, &[1, 1, 0]); // 1 mat, 1 face -> mat 0
    push_x_name(&mut x_bin, "Material");
    x_bin.extend_from_slice(&10u16.to_le_bytes()); // {
    push_x_floats(&mut x_bin, &[1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    push_x_name(&mut x_bin, "TextureFilename");
    x_bin.extend_from_slice(&10u16.to_le_bytes()); // {
    push_x_str(&mut x_bin, "mat_a");
    x_bin.extend_from_slice(&11u16.to_le_bytes()); // } TextureFilename
    x_bin.extend_from_slice(&11u16.to_le_bytes()); // } Material
    x_bin.extend_from_slice(&11u16.to_le_bytes()); // } MeshMaterialList
    x_bin.extend_from_slice(&11u16.to_le_bytes()); // } Mesh
    std::fs::write(objs_dir.join("o_cells.x"), &x_bin).unwrap();
    let mut xform_bytes = Vec::with_capacity(128);
    for m in [
        Mat4::IDENTITY,
        Mat4::from_translation(Vec3::new(200.0, 0.0, 0.0)),
    ] {
        for f in m.to_cols_array() {
            xform_bytes.extend_from_slice(&f.to_le_bytes());
        }
    }
    std::fs::write(objs_dir.join("o_cells.xform"), &xform_bytes).unwrap();

    let synth = load_btb_stage(&track_dir).expect("load synthetic BTB");
    assert_eq!(synth.draws.len(), 2, "expected 2 spatial cell draws");
    for (i, d) in synth.draws.iter().enumerate() {
        assert_eq!(d.tex0, 0, "cell {i} missing diffuse falls back to 0");
        assert!(d.tex2.is_none(), "cell {i} missing multiplier must stay None (not Some(0))");
        assert!(d.tex3.is_none(), "cell {i} missing additive must stay None (not Some(0))");
        assert!(!d.has_second_tex);
    }
    let _ = std::fs::remove_dir_all(&tmp);

    // H4: Shipped `Bareyo` transparent road decals emit two-pass Cutout (200/255) + Transparent.
    if let Some(root) = game_root() {
        let bareyo = root.join("RX_CONTENT/Tracks/Bareyo");
        if bareyo.is_dir() {
            let scene = load_btb_stage(&bareyo).expect("load Bareyo");
            let skid_cutout = scene.draws.iter().any(|d| {
                d.layer == RenderLayer::Cutout
                    && d.alpha_cutout
                    && (d.alpha_ref - 200.0 / 255.0).abs() < 1e-3
                    && scene
                        .textures
                        .get(d.tex0)
                        .is_some_and(|t| t.name().to_ascii_lowercase().contains("skidmark01"))
            });
            let skid_trans = scene.draws.iter().any(|d| {
                d.layer == RenderLayer::Transparent
                    && !d.alpha_cutout
                    && scene
                        .textures
                        .get(d.tex0)
                        .is_some_and(|t| t.name().to_ascii_lowercase().contains("skidmark01"))
            });
            assert!(
                skid_cutout && skid_trans,
                "Bareyo Skidmark01 must emit both Cutout (200/255) and soft-alpha Transparent passes (cutout={skid_cutout}, trans={skid_trans})"
            );
        }
    }
}

#[test]
fn s5b_h5_dynamic_props_render_before_transparent_foreground() {
    let mut scene = SceneData::new();
    // Foreground translucent RED quad at z = 3.0 (`alpha = 0.5`).
    let (vb, ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-2.0, -2.0, 3.0),
            Vec3::new(2.0, -2.0, 3.0),
            Vec3::new(2.0, 2.0, 3.0),
            Vec3::new(-2.0, 2.0, 3.0),
        ],
        Vec3::NEG_Z,
        [1.0, 0.0, 0.0, 0.5],
    );
    let mut trans = make_draw(vb, ib, RenderLayer::Transparent, LodClass::Always);
    trans.base_color = [1.0, 0.0, 0.0, 0.5];
    scene.draws.push(trans);

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    // Background opaque GREEN dynamic prop box at z = 6.0 (physically behind the red glass).
    renderer.update_dynamic_props(&[DynamicPropRenderItem {
        model_matrix: Mat4::from_translation(Vec3::new(0.0, 0.0, 6.0)),
        half_extents: Vec3::new(2.0, 2.0, 0.5),
        color_rgb: [0.0, 1.0, 0.0],
    }]);

    let cam = Camera::look_at(Vec3::ZERO, Vec3::Z * 6.0, 60.0);
    let rgba = renderer.render_to_rgba8(128, 128, &cam).expect("render");
    let center = (64 * 128 + 64) * 4;
    let (r, g) = (rgba[center], rgba[center + 1]);
    assert!(
        r > 80 && g > 50,
        "foreground red transparent quad must blend over background green dynamic prop (got r={r}, g={g})"
    );
}

#[test]
fn s5b_h7_wgsl_fresnel_pow_and_antisolar_half_vector_produce_zero_nan_pixels() {
    let mut scene = SceneData::new();
    scene.atmosphere = Atmosphere {
        sun_to_dir: Vec3::Z, // Exact antisolar when camera looks along +Z (`v = -Z = -sun_to_dir`)
        ..Atmosphere::default()
    };
    let (vb, ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-3.0, -3.0, 4.0),
            Vec3::new(3.0, -3.0, 4.0),
            Vec3::new(3.0, 3.0, 4.0),
            Vec3::new(-3.0, 3.0, 4.0),
        ],
        Vec3::NEG_Z, // Exact `n == v` at center pixel
        [0.8, 0.8, 0.8, 1.0],
    );
    let mut car_quad = make_draw(vb, ib, RenderLayer::Opaque, LodClass::Always);
    car_quad.lit = true;
    car_quad.shininess = 92.0;
    scene.draws.push(car_quad);

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let rgba = renderer.render_to_rgba8(128, 128, &cam).expect("render antisolar");
    let mut black_px = 0usize;
    for y in 40..88 {
        for x in 40..88 {
            let i = (y * 128 + x) * 4;
            if rgba[i] == 0 && rgba[i + 1] == 0 && rgba[i + 2] == 0 {
                black_px += 1;
            }
        }
    }
    assert_eq!(
        black_px, 0,
        "lit car quad at n==v and antisolar sun_dir==-v must have zero NaN/black pixels"
    );
}

#[test]
fn s5b_h8_csm_shadows_and_mirror_rtt_skip_far_lod_terrain() {
    let mut scene = SceneData::new();
    // Near-LOD bright road quad at `y = 0`.
    let (g_vb, g_ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-20.0, 0.0, 10.0),
            Vec3::new(20.0, 0.0, 10.0),
            Vec3::new(20.0, 0.0, 50.0),
            Vec3::new(-20.0, 0.0, 50.0),
        ],
        Vec3::Y,
        [0.9, 0.9, 0.9, 1.0],
    );
    let mut ground = make_draw(g_vb, g_ib, RenderLayer::Opaque, LodClass::Near);
    ground.bounds_center = Vec3::new(0.0, 0.0, 30.0);
    scene.draws.push(ground);

    let mut renderer_clean = Renderer::new_headless(&scene).expect("clean renderer");
    let cam = Camera::look_at(Vec3::new(0.0, 6.0, 5.0), Vec3::new(0.0, 0.0, 30.0), 60.0);
    let clean_rgba = renderer_clean.render_to_rgba8(128, 128, &cam).expect("clean");

    // Add an overlapping `LodClass::Far` coarse blocker above the road at `y = 4.0`.
    let (f_vb, f_ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-15.0, 4.0, 15.0),
            Vec3::new(15.0, 4.0, 15.0),
            Vec3::new(15.0, 4.0, 45.0),
            Vec3::new(-15.0, 4.0, 45.0),
        ],
        Vec3::Y,
        [0.1, 0.1, 0.1, 1.0],
    );
    let mut far_blocker = make_draw(f_vb, f_ib, RenderLayer::Opaque, LodClass::Far);
    far_blocker.bounds_center = Vec3::new(0.0, 4.0, 30.0);
    scene.draws.push(far_blocker);

    let mut renderer_with_far = Renderer::new_headless(&scene).expect("with far");
    let with_far_rgba = renderer_with_far.render_to_rgba8(128, 128, &cam).expect("with far");

    let diff = clean_rgba
        .as_chunks::<4>()
        .0
        .iter()
        .zip(with_far_rgba.as_chunks::<4>().0.iter())
        .filter(|(a, b)| a[0].abs_diff(b[0]) > 2 || a[1].abs_diff(b[1]) > 2 || a[2].abs_diff(b[2]) > 2)
        .count();
    assert_eq!(
        diff, 0,
        "LodClass::Far coarse geometry must not cast phantom CSM shadows onto Near terrain (diff={diff})"
    );
}

#[test]
fn s5b_h9_start_clock_digits_bright_at_night_and_static_placeholder_omitted() {
    // 1. Dynamic 3D START_CLOCK digits must stay brightly self-illuminated at night.
    let mut scene = SceneData::new();
    scene.start_clock_matrix = Some(Mat4::IDENTITY);
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_night_dusk(1.0);
    renderer.set_start_clock_state(StartClockDisplayState::from_seconds(88.88, false));
    // Clock digits sit at local X=[-0.47..0.51], Y=[0.17..0.40], Z=-0.168 facing -Z.
    let cam = Camera::look_at(Vec3::new(0.0, 0.28, -1.3), Vec3::new(0.0, 0.28, -0.168), 45.0);
    let rgba = renderer.render_to_rgba8(256, 128, &cam).expect("render night clock");
    let max_luma = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .map(|p| (u32::from(p[0]) + u32::from(p[1]) + u32::from(p[2])) / 3)
        .max()
        .unwrap_or(0);
    assert!(
        max_luma > 140,
        "3D START_CLOCK LED digits must stay brightly self-lit at night (max_luma={max_luma})"
    );

    // 2. Shipped `track-10_O` must omit static `START_CLOCK_DIGITS_PLACEHOLDER` and gate red/green lamps.
    if let Some(root) = game_root()
        && root.join("Maps/track-10_O.lbs").is_file()
    {
        let stage = load_stage(&root, &StageLoadOptions::new("Maps/track-10_O")).expect("track-10_O");
        let has_placeholder = stage.draws.iter().any(|d| {
            stage
                .textures
                .get(d.tex0)
                .is_some_and(|t| t.name().to_ascii_lowercase().contains("digits_placeholder"))
        });
        assert!(!has_placeholder, "START_CLOCK_DIGITS_PLACEHOLDER must be omitted");
        let has_red = stage.draws.iter().any(|d| d.start_clock_lamp == Some(false));
        let has_green = stage.draws.iter().any(|d| d.start_clock_lamp == Some(true));
        assert!(
            has_red && has_green,
            "START_CLOCK static red/green lamps must be tagged for state gating (red={has_red}, green={has_green})"
        );
    }
}

#[test]
fn s5b_h10_car_light_flares_respect_hemisphere_normal_culling() {
    let mut scene = SceneData::new();
    scene.car_light_flares = vec![
        CarLightFlareDef {
            id: 0,
            car_part: "light_lf".to_string(),
            kind: CarLightKind::Headlight,
            pos: [0.55, 0.65, -2.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 0.96, 0.86],
            size: 0.30,
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        },
        CarLightFlareDef {
            id: 1,
            car_part: "brake_lb".to_string(),
            kind: CarLightKind::Brake,
            pos: [0.55, 0.70, 2.0],
            normal: [0.0, 0.0, 1.0],
            color_rgb: [1.0, 0.08, 0.04],
            size: 0.25,
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        },
    ];
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: true,
        reverse: false,
    });

    let front_cam = Camera::look_at(Vec3::new(0.0, 1.0, -6.0), Vec3::new(0.0, 0.65, 0.0), 60.0);
    let _ = renderer.render_to_rgba8(128, 128, &front_cam).expect("front");
    assert_eq!(
        renderer.last_flare_quad_count(),
        1,
        "front camera must see only forward-facing headlight flare, not rearward brake flare"
    );

    let rear_cam = Camera::look_at(Vec3::new(0.0, 1.0, 6.0), Vec3::new(0.0, 0.65, 0.0), 60.0);
    let _ = renderer.render_to_rgba8(128, 128, &rear_cam).expect("rear");
    assert_eq!(
        renderer.last_flare_quad_count(),
        1,
        "rear camera must see only rearward brake flare, not forward-facing headlight flare"
    );
}

#[test]
fn s5b_h11_animated_character_dynamic_aabb_tracks_root_motion() {
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("SGS/bird_03.sgs").is_file() || !root.join("SGA/anim_bird_01.sga").is_file() {
        return;
    }

    let mut scene = SceneData::new();
    load_animated_character_into_scene(
        &root,
        "SGS/bird_03.sgs",
        Some("SGA/anim_bird_01.sga"),
        Mat4::IDENTITY,
        0.0,
        &mut scene,
    )
    .expect("load flying bird");
    assert!(
        scene.draws.iter().all(|d| d.animated_char_idx == Some(0)),
        "animated character draws must record animated_char_idx"
    );

    // Find a sample timestamp where root motion moves the bird far past the old `±1.8 m` spawn AABB.
    let ch = &scene.animated_characters[0];
    let mut best_t = 1.0f32;
    let mut best_pos = Vec3::ZERO;
    for step in 1..=20 {
        let t = step as f32 * 0.5;
        let posed = ch
            .character
            .evaluate_pose(ch.animation.as_ref(), t, true, ch.unit_scale);
        let mut sum = Vec3::ZERO;
        let mut cnt = 0usize;
        for pm in &posed {
            for p in &pm.positions {
                sum += Vec3::from(*p);
                cnt += 1;
            }
        }
        let pos = sum / (cnt.max(1) as f32);
        if pos.length() > best_pos.length() {
            best_pos = pos;
            best_t = t;
        }
    }
    assert!(
        best_pos.length() > 8.0,
        "expected bird root motion > 8.0 m from spawn origin, got {best_pos:?} at t={best_t}"
    );

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.update_animated_characters(best_t);

    // Place camera near `best_pos` looking forward along `dir` so spawn origin `(0, 0, 0)` is
    // strictly behind the camera frustum.
    let dir = best_pos.normalize();
    let cam_eye = best_pos - dir * 3.0;
    let cam = Camera::look_at(cam_eye, best_pos, 55.0);
    let _ = renderer.render_to_rgba8(128, 128, &cam).expect("render moved bird");
    assert!(
        renderer.last_frame_stats().main_draws_submitted >= 1,
        "moved character must NOT be frustum-culled by stale spawn-origin AABB (best_pos={best_pos:?}, cam_eye={cam_eye:?})"
    );
}

#[test]
fn s5b_m7_effects_nan_dt_and_nan_wheel_do_not_poison_particles_or_precip() {
    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let preset = TrackWeatherPreset::default_for(WeatherPresetKind::HeavyRain, 1.0);
    renderer.set_weather_preset(&preset);

    let good_wheel = WheelEffectInput {
        grounded: true,
        contact_pos: Vec3::new(0.0, 0.0, 0.0),
        contact_normal: Vec3::Y,
        velocity: Vec3::new(0.0, 0.0, 22.0),
        normal_load: 3500.0,
        slip_ratio: 0.55,
        slip_angle: 0.25,
        tyre_width: 0.24,
        surface: EffectSurfaceKind::Gravel,
        water_depth_m: 0.0,
        spray_origin: Vec3::new(0.0, 0.2, 0.0),
        ..Default::default()
    };
    let mut wheels = [good_wheel; 4];
    for step in 0..5 {
        for (i, w) in wheels.iter_mut().enumerate() {
            w.contact_pos = Vec3::new(i as f32, 0.0, step as f32 * 0.8);
            w.spray_origin = w.contact_pos + Vec3::Y * 0.2;
        }
        renderer.update_effects(&wheels, 0.05);
    }
    let (_, initial_particles) = renderer.effect_counts();
    assert!(initial_particles > 0, "expected active particles before NaN injection");

    // Inject NaN dt and NaN wheel contact/load/slip + NaN precip dt.
    let mut bad_wheels = wheels;
    bad_wheels[0].contact_pos = Vec3::NAN;
    bad_wheels[0].normal_load = f32::NAN;
    bad_wheels[1].slip_ratio = f32::NAN;
    bad_wheels[2].velocity = Vec3::NAN;
    renderer.update_effects(&bad_wheels, f32::NAN);
    renderer.update_effects(&bad_wheels, 0.05);
    renderer.update_precipitation(f32::NAN, Vec3::NAN);
    renderer.update_precipitation(0.05, Vec3::new(0.0, 0.0, 15.0));

    let cam = Camera::look_at(Vec3::new(0.0, 1.5, -4.0), Vec3::new(0.0, 1.5, 4.0), 60.0);
    let _ = renderer.render_to_rgba8(128, 128, &cam).expect("render after NaN");
    assert!(
        renderer.active_precip_count() > 0 && renderer.active_precip_count() < 1200,
        "precipitation must continue normally without NaN 1200-quad saturation (got {})",
        renderer.active_precip_count()
    );

    // Step enough idle frames with airborne wheels so all pre-existing particles must expire cleanly.
    let idle = [WheelEffectInput::default(); 4];
    for _ in 0..80 {
        renderer.update_effects(&idle, 0.05);
    }
    let (_, remaining_particles) = renderer.effect_counts();
    assert_eq!(
        remaining_particles, 0,
        "NaN dt must not turn existing particles into immortal zombies"
    );
}

#[test]
fn s5b_m8_m9_m12_windscreen_nan_clear_snow_layer_and_micro_step_wiper_clearing() {
    // M9: Dedicated WS_Snow_add.dds layer in ShippedSpriteAtlases.
    if let Some(root) = game_root()
        && root.join("Textures/particles.dat").is_file()
    {
        let atlases = ShippedSpriteAtlases::load(Some(&root));
        assert_eq!(atlases.shipped_textures_loaded, 34);
        assert_ne!(
            atlases.windscreen_layers[WS_LAYER_SNOW_ADD as usize],
            atlases.windscreen_layers[WS_LAYER_WIPER_TRAIL as usize]
        );
    }

    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::ZERO, Vec3::Z * 5.0, 60.0);

    // M8: NaN dt & negative precip must not poison droplet spawning or expiry.
    renderer.update_windscreen(
        f32::NAN,
        WindscreenOverlayInput {
            visible: true,
            is_snow: false,
            precip_intensity: f32::NAN,
            speed_mps: f32::NAN,
            water_depth_m: f32::NAN,
            wipers_active: false,
            wiper_angle_rad: f32::NAN,
            crack_damage: f32::NAN,
        },
    );
    renderer.update_windscreen(
        0.5,
        WindscreenOverlayInput {
            visible: true,
            precip_intensity: -5.0,
            ..WindscreenOverlayInput::default()
        },
    );
    for _ in 0..15 {
        renderer.update_windscreen(
            0.05,
            WindscreenOverlayInput {
                visible: true,
                precip_intensity: 0.9,
                speed_mps: 12.0,
                wiper_angle_rad: 1.10,
                ..WindscreenOverlayInput::default()
            },
        );
    }
    assert!(
        renderer.windscreen_drop_count() > 5,
        "raindrops must spawn immediately after NaN/negative precip steps"
    );

    // M12: Micro-step park return (`d_ang = 0.00367 < 0.008`, `wipers_active = false`) must still wipe drops.
    let mut ang = 1.10f32;
    let wiped_before = renderer.windscreen_wiped_total();
    for _ in 0..300 {
        ang = (ang - 1.10 / 300.0).max(0.0);
        renderer.update_windscreen(
            0.005,
            WindscreenOverlayInput {
                visible: true,
                precip_intensity: 0.0,
                wipers_active: false,
                wiper_angle_rad: ang,
                ..WindscreenOverlayInput::default()
            },
        );
    }
    assert!(
        renderer.windscreen_wiped_total() > wiped_before,
        "high-FPS park-return wiper micro-steps with wipers_active=false must still clear droplets"
    );

    // M8 (clear): clear_windscreen() must also clear crack_damage / last_input so cracked glass disappears.
    let clean_rgba = {
        let mut r_clean = Renderer::new_headless(&scene).expect("clean");
        r_clean.render_to_rgba8(128, 128, &cam).expect("clean render")
    };
    renderer.update_windscreen(
        0.05,
        WindscreenOverlayInput {
            visible: true,
            crack_damage: 1.0,
            wiper_angle_rad: 1.0,
            ..WindscreenOverlayInput::default()
        },
    );
    renderer.clear_windscreen();
    let after_clear_rgba = renderer.render_to_rgba8(128, 128, &cam).expect("after clear");
    assert_eq!(
        clean_rgba, after_clear_rgba,
        "clear_windscreen() must reset last_input so WS_Broken.dds does not persist"
    );
}

#[test]
fn s5b_m10_m13_sgs_posed_unit_scale_and_wildlife_deer_priority() {
    let Some(root) = game_root() else {
        return;
    };

    // M10: Shipped SGS wildlife & marshal models must evaluate to physically plausible heights.
    let checks: &[(&str, f32, f32)] = &[
        ("SGS/cow_01.sgs", 1.1, 2.3),
        ("SGS/kangaroo_01.sgs", 0.8, 2.0),
        ("SGS/sheep_01_02.sgs", 0.5, 1.3),
        ("SGS/deer_01.sgs", 0.8, 2.2),
        ("SGS/rabbit_01.sgs", 0.15, 0.45),
        ("SGS/ar_marshal_00.sgs", 1.4, 2.1),
        ("SGS/bird_03.sgs", 0.10, 0.85),
    ];
    for &(rel, min_h, max_h) in checks {
        if !root.join(rel).is_file() {
            continue;
        }
        let mut scene = SceneData::new();
        load_animated_character_into_scene(&root, rel, None, Mat4::IDENTITY, 0.0, &mut scene)
            .expect("load sgs");
        let ch = &scene.animated_characters[0];
        let posed = ch.character.evaluate_pose(None, 0.0, false, ch.unit_scale);
        let mut mn_y = f32::INFINITY;
        let mut mx_y = f32::NEG_INFINITY;
        for pm in &posed {
            for p in &pm.positions {
                mn_y = mn_y.min(p[1]);
                mx_y = mx_y.max(p[1]);
            }
        }
        let h = mx_y - mn_y;
        assert!(
            h >= min_h && h <= max_h,
            "{rel} posed height {h:.3} m (scale={}) outside plausible [{min_h}, {max_h}] m",
            ch.unit_scale
        );
    }

    // M13 + RR-13: Stages with 60-100 ambient birds + `deer` `(2,15)` group (`min=1, max=6`, 3 deer)
    // must keep rolled ground deer hazards AND all `max_active == 0` start/marshal groups intact.
    for stem in ["Maps/track-53_O", "Maps/track-54_O"] {
        if !root.join(format!("{stem}.lbs")).is_file() {
            continue;
        }
        let mut scene = load_stage(&root, &StageLoadOptions::new(stem)).expect("load stage");
        let _ = spawn_stage_start_marshals(&root, &mut scene, |_, _, y| y);
        let deer_count = scene
            .animated_characters
            .iter()
            .filter(|c| c.name.to_ascii_lowercase().contains("deer"))
            .count();
        assert!(
            (1..=3).contains(&deer_count),
            "{stem} must roll ground deer hazards within (2,15) group [1..=3] without bird starvation (got {deer_count} deer)"
        );
        assert!(
            scene.animated_characters.len() >= 15,
            "{stem} must preserve marshals & rolled trackside actors across the stage (got {})",
            scene.animated_characters.len()
        );
    }
}

#[test]
fn s5b_m14_clear_effects_clears_dynamic_props_and_menu_suppresses_windscreen() {
    let scene = SceneData::new();
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    let cam = Camera::look_at(Vec3::ZERO, Vec3::Z * 5.0, 60.0);

    // 1. clear_effects() must also zero live_world_renderer dynamic props.
    renderer.update_dynamic_props(&[
        DynamicPropRenderItem {
            model_matrix: Mat4::from_translation(Vec3::new(0.0, 0.5, 4.0)),
            half_extents: Vec3::splat(0.5),
            color_rgb: [0.8, 0.2, 0.2],
        },
        DynamicPropRenderItem {
            model_matrix: Mat4::from_translation(Vec3::new(1.0, 0.5, 4.0)),
            half_extents: Vec3::splat(0.5),
            color_rgb: [0.2, 0.8, 0.2],
        },
    ]);
    assert!(renderer.live_world_stats().2 > 0);
    renderer.clear_effects();
    assert_eq!(
        renderer.live_world_stats().2,
        0,
        "clear_effects() must clear active dynamic tumbling props"
    );

    // 2. menu_state.is_some() must suppress 2D windscreen rain/crack overlay.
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
    let clean_menu = renderer.render_to_rgba8(256, 144, &cam).expect("clean menu");

    renderer.update_windscreen(
        0.1,
        WindscreenOverlayInput {
            visible: true,
            precip_intensity: 1.0,
            crack_damage: 1.0,
            ..WindscreenOverlayInput::default()
        },
    );
    renderer.set_menu(Some(menu));
    let menu_with_ws = renderer.render_to_rgba8(256, 144, &cam).expect("menu with ws");
    assert_eq!(
        clean_menu, menu_with_ws,
        "launcher menu must suppress 2D windscreen drops & cracked glass"
    );
}

#[test]
fn s5b_m15_m18_m20_car_wiper_reflection_extensionless_tex_and_embedded_crew() {
    let Some(root) = game_root() else {
        return;
    };

    // M15: `PORSCHE911_SCRS_GrpB.sgc` reflected wiper `NodeTM` (`det = -1`) must flip winding AND
    // preserve outward normals under `sign(det) * cof(M)` normal transform!
    let porsche = "Cars/PORSCHE911_SCRS_GrpB/PORSCHE911_SCRS_GrpB.sgc";
    if root.join(porsche).is_file() {
        let mut scene = SceneData::new();
        let mut opts = CarLoadOptions::new(porsche);
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut scene).expect("load Porsche 911 SCRS");
        let (node_l, _) = scene
            .car_wiper_left_node
            .expect("Porsche 911 SCRS left wiper node");
        assert!(
            node_l.determinant() < 0.0,
            "expected negative-det wiper NodeTM on Porsche 911 SCRS"
        );
        let wiper_draws: Vec<&DrawSurface> = scene
            .draws
            .iter()
            .filter(|d| d.transform_slot == WIPER_LEFT_SLOT || d.transform_slot == WIPER_RIGHT_SLOT)
            .collect();
        assert!(!wiper_draws.is_empty(), "expected Porsche wiper draws");
        let mut aligned = 0usize;
        let mut total = 0usize;
        for d in wiper_draws {
            let nm = if d.transform_slot == WIPER_LEFT_SLOT {
                node_l
            } else {
                scene.car_wiper_right_node.unwrap().0
            };
            let inv_t_d = Mat3::from_mat4(nm).inverse().transpose();
            let idxs = &scene.indices[d.first_index as usize..(d.first_index + d.index_count) as usize];
            for tri in idxs.as_chunks::<3>().0 {
                let v0 = scene.vertices[(d.vertex_offset + tri[0]) as usize];
                let v1 = scene.vertices[(d.vertex_offset + tri[1]) as usize];
                let v2 = scene.vertices[(d.vertex_offset + tri[2]) as usize];
                let p0 = nm.transform_point3(Vec3::from(v0.position));
                let p1 = nm.transform_point3(Vec3::from(v1.position));
                let p2 = nm.transform_point3(Vec3::from(v2.position));
                let geom_n = (p1 - p0).cross(p2 - p0);
                if geom_n.length_squared() < 1e-10 {
                    continue;
                }
                let wn = (inv_t_d * Vec3::from(v0.normal)).normalize_or(Vec3::Y);
                if wn.dot(geom_n) > 0.0 {
                    aligned += 1;
                }
                total += 1;
            }
        }
        assert!(
            total > 0 && aligned * 100 / total >= 90,
            "Porsche reflected wipers must align flipped winding with outward normals ({aligned}/{total})"
        );
    }

    // M18: `leon_cupra_grn` extensionless `Leon_Cupra_grn_transparent_dynamic` resolves (`tex0 != 0`).
    let leon = "Cars/leon_cupra_grn/leon_cupra_grn.sgc";
    if root.join(leon).is_file() {
        let mut scene = SceneData::new();
        let opts = CarLoadOptions::new(leon);
        load_car_into_scene(&root, &opts, &mut scene).expect("load leon_cupra_grn");
        let resolved_invisible = scene.textures.iter().any(|t| {
            t.name()
                .to_ascii_lowercase()
                .contains("transparent_dynamic")
        });
        assert!(
            resolved_invisible,
            "extensionless Leon_Cupra_grn_transparent_dynamic must resolve via by_stem"
        );
    }

    // M20: `fiesta_rally2_23` active embedded `e_drivers` gets `crew_role.is_some()` and skips richard/robert.
    let fiesta = "Cars/fiesta_rally2_23/fiesta_rally2.sgc";
    if root.join(fiesta).is_file() {
        let mut scene = SceneData::new();
        let opts = CarLoadOptions::new(fiesta);
        load_car_into_scene(&root, &opts, &mut scene).expect("load fiesta_rally2_23");
        assert!(
            scene.draws.iter().any(|d| d.crew_role.is_some()),
            "fiesta_rally2_23 active embedded e_drivers must be tagged with crew_role"
        );
        assert!(
            !scene
                .animated_characters
                .iter()
                .any(|c| c.name.eq_ignore_ascii_case("richard") || c.name.eq_ignore_ascii_case("robert")),
            "fiesta_rally2_23 must not duplicate animated richard/robert over embedded e_drivers"
        );
    }
}

#[test]
fn s5b_m16_headlight_damage_extinguishes_beam_and_lit_mesh_and_zero_rgb_fallback() {
    let mut scene = SceneData::new();
    scene.car_is_dynamic = true;
    scene.car_initial_body_matrix = Mat4::IDENTITY;
    // Zero-RGB headlight flare (matching `i20_wrc_21` / `Twingo_R1` / `PORSCHE_GT3_RGT`).
    scene.car_light_flares = vec![CarLightFlareDef {
        id: 0,
        car_part: "light_lf".to_string(),
        kind: CarLightKind::Headlight,
        pos: [0.55, 0.62, -1.95],
        normal: [0.0, 0.0, -1.0],
        color_rgb: [0.0, 0.0, 0.0],
        size: 0.30,
        texture: "Light.tga".to_string(),
        fade_in_time_s: 1.0,
        fade_out_time_s: 1.0,
    }];
    // Road quad in front of the car (`-Z`, y = 0, CW viewed from above).
    let (r_vb, r_ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-6.0, 0.0, -4.0),
            Vec3::new(-6.0, 0.0, -24.0),
            Vec3::new(6.0, 0.0, -24.0),
            Vec3::new(6.0, 0.0, -4.0),
        ],
        Vec3::Y,
        [0.8, 0.8, 0.8, 1.0],
    );
    scene.draws.push(make_draw(r_vb, r_ib, RenderLayer::Opaque, LodClass::Always));

    // `_lit` headlight mesh attached to dynamic chassis slot 1.
    let (l_vb, l_ib) = push_quad(
        &mut scene,
        [
            Vec3::new(0.2, 0.4, -2.0),
            Vec3::new(0.9, 0.4, -2.0),
            Vec3::new(0.9, 1.0, -2.0),
            Vec3::new(0.2, 1.0, -2.0),
        ],
        Vec3::NEG_Z,
        [1.0, 1.0, 1.0, 1.0],
    );
    let mut lit_mesh = make_draw(l_vb, l_ib, RenderLayer::Opaque, LodClass::Always);
    lit_mesh.lit = true;
    lit_mesh.emissive_boost = 1.65;
    lit_mesh.transform_slot = 1;
    lit_mesh.light_switch = Some((CarLightKind::Headlight, true));
    scene.draws.push(lit_mesh);

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_night_dusk(1.0);
    renderer.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);

    let cam = Camera::look_at(Vec3::new(0.0, 1.6, 0.5), Vec3::new(0.0, 0.2, -12.0), 60.0);

    // 1. Intact zero-RGB headlight must keep bright warm fallback beam on the night road.
    renderer.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    renderer.set_headlight_damage(0.0, 0.0);
    let intact_rgba = renderer.render_to_rgba8(128, 128, &cam).expect("intact");

    // 2. Fully smashed (`1.0, 1.0`) must be pixel-identical to headlights OFF (zero residual beam,
    // zero glowing `_lit` headlight mesh).
    renderer.set_headlight_damage(1.0, 1.0);
    let smashed_rgba = renderer.render_to_rgba8(128, 128, &cam).expect("smashed");

    renderer.set_vehicle_lights(VehicleLightState::default());
    renderer.set_headlight_damage(0.0, 0.0);
    let off_rgba = renderer.render_to_rgba8(128, 128, &cam).expect("off");

    assert_eq!(
        smashed_rgba, off_rgba,
        "100% smashed headlights must completely extinguish both spotlight beams and _lit meshes"
    );
    let intact_sum: u64 = intact_rgba.iter().map(|&b| u64::from(b)).sum();
    let off_sum: u64 = off_rgba.iter().map(|&b| u64::from(b)).sum();
    assert!(
        intact_sum > off_sum + 20_000,
        "zero-RGB headlight flare must retain bright warm fallback beam (intact={intact_sum}, off={off_sum})"
    );
}

#[test]
fn s5b_m17_render_to_rgba8_zero_dim_camera_nan_aabb_inverted_and_setter_nan_guards() {
    let mut scene = SceneData::new();
    // Degenerate 0x0 DDS texture must fall back cleanly instead of panicking in create_texture.
    scene.textures.push(TextureAsset::Dds {
        name: "zero.dds".to_string(),
        image: DdsImage {
            width: 0,
            height: 0,
            format: DdsFormat::Bc1,
            mips: vec![DdsMipLevel {
                width: 0,
                height: 0,
                data: Vec::new(),
            }],
        },
    });
    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer with 0x0 DDS");
    let cam = Camera::look_at(Vec3::ZERO, Vec3::Z * 5.0, 60.0);

    assert!(renderer.render_to_rgba8(0, 64, &cam).is_err());
    assert!(renderer.render_to_rgba8(64, 0, &cam).is_err());
    assert!(renderer.render_to_rgba8(u32::MAX, 64, &cam).is_err());

    // NaN setters must stay finite and safe.
    renderer.set_night_dusk(f32::NAN);
    assert_eq!(renderer.night_dusk(), 0.0);
    renderer.set_wiper_angle(f32::NAN);
    renderer.set_steering_wheel_angle(f32::NAN);
    let rgba = renderer.render_to_rgba8(64, 64, &cam).expect("valid render after NaN setters");
    assert_eq!(rgba.len(), 64 * 64 * 4);

    // Camera projection with degenerate FOV/aspect must stay finite.
    for bad_fov in [0.0, -45.0, 180.0, 270.0, f32::NAN, f32::INFINITY] {
        let bad_cam = Camera::look_at(Vec3::ZERO, Vec3::Z, bad_fov);
        for bad_aspect in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            let vp = bad_cam.view_projection(bad_aspect);
            assert!(
                vp.to_cols_array().iter().all(|v| v.is_finite()),
                "non-finite VP for fov={bad_fov}, aspect={bad_aspect}"
            );
        }
    }

    // Inverted / NaN AABB distance must never panic.
    let d_inv = aabb_distance_sq(Vec3::new(3.0, 0.0, 0.0), Vec3::ONE, Vec3::NEG_ONE);
    assert!((d_inv - 4.0).abs() < 1e-5, "inverted AABB distance^2 expected 4.0, got {d_inv}");
    assert_eq!(aabb_distance_sq(Vec3::ZERO, Vec3::NAN, Vec3::ONE), 0.0);
}

#[test]
fn s5b_m19_btb_mirrored_normals_and_is_terrain_batch_separation() {
    let tmp = std::env::temp_dir().join("rbr_s5b_m19_btb_test");
    let _ = std::fs::remove_dir_all(&tmp);
    let track_dir = tmp.join("RX_CONTENT/Tracks/TestBtbM19");
    let objs_dir = track_dir.join("Objects");
    let tex_dir = track_dir.join("Textures");
    std::fs::create_dir_all(&objs_dir).unwrap();
    std::fs::create_dir_all(&tex_dir).unwrap();
    std::fs::write(
        track_dir.join("spawn.ini"),
        "[SPAWN]\nm12=0\nm13=0\nm14=0\nangleZ=0\n",
    )
    .unwrap();
    std::fs::write(
        track_dir.join("materials.ini"),
        "[MATERIALS]\n[shared_m]\neffectName=BTB_Diffuse\ntechniqueName=Default\ndiffuseTexture=diff.dds\n",
    )
    .unwrap();
    std::fs::write(
        track_dir.join("objectlist.ini"),
        "[OBJECTS]\ncount=2\n\
         [Object_0]\nfile=t_ground\nxform=t_ground\ncloneCount=1\nLODIn=0\nLODOut=1000\nVisible=1\nDrawInstanced=0\nShadowCaster=0\nCollisionModel=-1\n\
         [Object_1]\nfile=o_wall\nxform=o_wall\ncloneCount=1\nLODIn=0\nLODOut=1000\nVisible=1\nDrawInstanced=0\nShadowCaster=0\nCollisionModel=-1\n",
    )
    .unwrap();

    fn push_x_name(buf: &mut Vec<u8>, s: &str) {
        buf.extend_from_slice(&1u16.to_le_bytes());
        buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
        buf.extend_from_slice(s.as_bytes());
    }
    fn push_x_str(buf: &mut Vec<u8>, s: &str) {
        buf.extend_from_slice(&2u16.to_le_bytes());
        buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
        buf.extend_from_slice(s.as_bytes());
    }
    fn push_x_ints(buf: &mut Vec<u8>, vals: &[u32]) {
        buf.extend_from_slice(&6u16.to_le_bytes());
        buf.extend_from_slice(&(vals.len() as u32).to_le_bytes());
        for &v in vals {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
    fn push_x_floats(buf: &mut Vec<u8>, vals: &[f32]) {
        buf.extend_from_slice(&7u16.to_le_bytes());
        buf.extend_from_slice(&(vals.len() as u32).to_le_bytes());
        for &v in vals {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
    // Single CW triangle in YZ plane at `x = +1` with outward LH normal `(+1, 0, 0)`.
    let mut x_bin = Vec::new();
    x_bin.extend_from_slice(b"xof 0303bin 0032");
    push_x_name(&mut x_bin, "Mesh");
    x_bin.extend_from_slice(&10u16.to_le_bytes());
    push_x_ints(&mut x_bin, &[3]);
    push_x_floats(&mut x_bin, &[1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 1.0]);
    push_x_ints(&mut x_bin, &[1, 3, 0, 1, 2]);
    push_x_name(&mut x_bin, "MeshNormals");
    x_bin.extend_from_slice(&10u16.to_le_bytes());
    push_x_ints(&mut x_bin, &[1]);
    push_x_floats(&mut x_bin, &[1.0, 0.0, 0.0]);
    push_x_ints(&mut x_bin, &[1, 3, 0, 0, 0]);
    x_bin.extend_from_slice(&11u16.to_le_bytes());
    push_x_name(&mut x_bin, "MeshMaterialList");
    x_bin.extend_from_slice(&10u16.to_le_bytes());
    push_x_ints(&mut x_bin, &[1, 1, 0]);
    push_x_name(&mut x_bin, "Material");
    x_bin.extend_from_slice(&10u16.to_le_bytes());
    push_x_floats(&mut x_bin, &[1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    push_x_name(&mut x_bin, "TextureFilename");
    x_bin.extend_from_slice(&10u16.to_le_bytes());
    push_x_str(&mut x_bin, "shared_m");
    x_bin.extend_from_slice(&11u16.to_le_bytes());
    x_bin.extend_from_slice(&11u16.to_le_bytes());
    x_bin.extend_from_slice(&11u16.to_le_bytes());
    x_bin.extend_from_slice(&11u16.to_le_bytes());

    std::fs::write(objs_dir.join("t_ground.x"), &x_bin).unwrap();
    std::fs::write(objs_dir.join("o_wall.x"), &x_bin).unwrap();
    let id_bytes: Vec<u8> = Mat4::IDENTITY
        .to_cols_array()
        .iter()
        .flat_map(|f| f.to_le_bytes())
        .collect();
    let mirror_x_bytes: Vec<u8> = Mat4::from_scale(Vec3::new(-1.0, 1.0, 1.0))
        .to_cols_array()
        .iter()
        .flat_map(|f| f.to_le_bytes())
        .collect();
    std::fs::write(objs_dir.join("t_ground.xform"), &id_bytes).unwrap();
    std::fs::write(objs_dir.join("o_wall.xform"), &mirror_x_bytes).unwrap();

    let scene = load_btb_stage(&track_dir).expect("load synthetic M19 BTB");
    let _ = std::fs::remove_dir_all(&tmp);

    // 1. `t_ground` (terrain) and `o_wall` (object) sharing `shared_m` must emit 2 distinct
    //    double-sided (`RenderLayer::Cutout, !alpha_cutout` matching `BTB_Diffuse*.fx` `CullMode=NONE`, `RR-5`) batches.
    assert_eq!(scene.draws.len(), 2, "terrain and non-terrain must not merge into one batch");
    assert!(
        scene
            .draws
            .iter()
            .all(|d| d.layer == RenderLayer::Cutout && !d.alpha_cutout),
        "BTB solid materials must use double-sided Cutout/!alpha_cutout pipeline (CullMode=NONE)"
    );
    let wall_draw = scene
        .draws
        .iter()
        .find(|d| {
            let i0 = scene.indices[d.first_index as usize];
            scene.vertices[(d.vertex_offset + i0) as usize].normal[0].abs() > 0.5
        })
        .expect("o_wall vertical draw");

    // 2. Mirrored `o_wall` (`diag(-1, 1, 1)`) must flip winding AND have `wn` aligned with
    // the flipped triangle's LH CW outward geometric normal (`-X`).
    let idx0 = scene.indices[wall_draw.first_index as usize];
    let idx1 = scene.indices[wall_draw.first_index as usize + 1];
    let idx2 = scene.indices[wall_draw.first_index as usize + 2];
    let v0 = scene.vertices[(wall_draw.vertex_offset + idx0) as usize];
    let v1 = scene.vertices[(wall_draw.vertex_offset + idx1) as usize];
    let v2 = scene.vertices[(wall_draw.vertex_offset + idx2) as usize];
    let geom_n = (Vec3::from(v1.position) - Vec3::from(v0.position))
        .cross(Vec3::from(v2.position) - Vec3::from(v0.position))
        .normalize();
    let wn = Vec3::from(v0.normal);
    assert!(
        wn.dot(geom_n) > 0.99 && wn.x < -0.99,
        "mirrored BTB normal must match flipped outward face normal (wn={wn:?}, geom_n={geom_n:?})"
    );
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
fn s5b_l11_l12_l14_l15_stage_wet_condition_ghost_zero_tex_and_nan_guards() {
    // 1. L14: StartClockDisplayState & Atmosphere NaN/Inf guards.
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -50.0, 999_999.0] {
        let st = StartClockDisplayState::from_seconds(bad, true);
        assert!(st.minutes <= 99 && st.seconds <= 59 && st.centiseconds <= 99);
    }
    let bad_preset = TrackWeatherPreset {
        kind: WeatherPresetKind::HeavyRain,
        fog_rgb: [f32::NAN, f32::INFINITY, f32::NEG_INFINITY],
        fog_start: f32::NAN,
        fog_end: f32::NEG_INFINITY,
        ambient_rgb: [f32::NAN; 3],
        diffuse_rgb: [f32::INFINITY; 3],
        sun_dir: [f32::NAN; 3],
        sun_intensity: f32::INFINITY,
        wetness: f32::NAN,
        precipitation_intensity: f32::NAN,
        ..TrackWeatherPreset::default_for(WeatherPresetKind::HeavyRain, 0.9)
    };
    let atm = Atmosphere::from_weather_preset(&bad_preset);
    assert!(
        atm.fog_start.is_finite()
            && atm.fog_end.is_finite()
            && atm.fog_end > atm.fog_start
            && atm.wetness.is_finite()
            && atm.precipitation_intensity.is_finite()
            && atm.sun_intensity.is_finite()
            && atm.fog_color.iter().all(|c| c.is_finite())
            && atm.sky_zenith.iter().all(|c| c.is_finite())
            && atm.sky_horizon.iter().all(|c| c.is_finite())
            && atm.ambient_color.iter().all(|c| c.is_finite())
    );

    let Some(root) = game_root() else {
        return;
    };

    // 2. L15c: StageLoadOptions::condition ("wet" / "damp" / "dry") reflects in atmosphere wetness.
    let dry_stage =
        load_stage(&root, &StageLoadOptions::new("Maps/track-41_M")).expect("load track-41_M dry");
    let mut damp_opts = StageLoadOptions::new("Maps/track-41_M");
    damp_opts.condition = "damp".to_string();
    let damp_stage = load_stage(&root, &damp_opts).expect("load track-41_M damp");
    let mut wet_opts = StageLoadOptions::new("Maps/track-41_M");
    wet_opts.condition = "wet".to_string();
    let wet_stage = load_stage(&root, &wet_opts).expect("load track-41_M wet");
    assert!(
        dry_stage.atmosphere.wetness < damp_stage.atmosphere.wetness
            && damp_stage.atmosphere.wetness < wet_stage.atmosphere.wetness
            && wet_stage.atmosphere.wetness >= 0.80,
        "stage condition wet/damp/dry must step atmosphere.wetness ({}, {}, {})",
        dry_stage.atmosphere.wetness,
        damp_stage.atmosphere.wetness,
        wet_stage.atmosphere.wetness
    );

    // 3. L12: Ghost car skips texture loading & stat inflation, and emits Transparent draws;
    //    L11-ren: hidden ghost (`set_ghost_pose(false, ...)`) renders 0 pixels!
    let mut ghost_scene = SceneData::new();
    let tex_before = ghost_scene.textures.len();
    let mut ghost_opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
    ghost_opts.as_ghost = true;
    load_car_into_scene(&root, &ghost_opts, &mut ghost_scene).expect("load ghost XSARA");
    assert!(
        ghost_scene.textures.len() == tex_before && ghost_scene.car_textures_total == 0,
        "as_ghost car must skip texture indexing/upload (textures={} vs before={tex_before}, stat={})",
        ghost_scene.textures.len(),
        ghost_scene.car_textures_total
    );
    assert!(
        !ghost_scene.draws.is_empty()
            && ghost_scene
                .draws
                .iter()
                .all(|d| d.layer == RenderLayer::Transparent),
        "all ghost draws must use RenderLayer::Transparent"
    );

    // Render with ghost disabled vs empty scene -> must match pixel-for-pixel (hidden slots skipped).
    let cam = Camera::look_at(Vec3::new(0.0, 1.5, -5.0), Vec3::new(0.0, 0.8, 0.0), 50.0);
    let mut r_empty = Renderer::new_headless(&SceneData::new()).expect("empty renderer");
    let img_empty = r_empty.render_to_rgba8(160, 120, &cam).expect("empty frame");

    let mut r_ghost = Renderer::new_headless(&ghost_scene).expect("ghost renderer");
    r_ghost.set_ghost_pose(false, Mat4::ZERO, [0.0; 4], [0.0; 4], [0.0; 4]);
    let img_hidden = r_ghost
        .render_to_rgba8(160, 120, &cam)
        .expect("hidden ghost frame");
    assert_eq!(
        count_diff_pixels(&img_empty, &img_hidden, 0),
        0,
        "disabled ghost slots (6..=10) must be skipped with zero rendered pixels"
    );
    r_ghost.set_ghost_pose(true, Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let img_visible = r_ghost
        .render_to_rgba8(160, 120, &cam)
        .expect("visible ghost frame");
    assert!(
        count_diff_pixels(&img_empty, &img_visible, 8) > 100,
        "enabled ghost must render visible translucent silhouette"
    );
}

#[test]
fn s5b_l13_l14_l15_l16_l17_l18_transparent_sort_skid_wrap_flares_and_start_marshal_sync() {
    // 1. L15-ren: RenderLayer::Transparent back-to-front draw sorting!
    //    Insert FRONT red translucent quad (z = -2) BEFORE BACK blue translucent quad (z = -4).
    //    Camera at z = +2 looking toward -Z. Proper back-to-front sort draws blue first, then red
    //    over blue -> center pixel must be red-dominant (R > B)!
    let mut sort_scene = SceneData::new();
    sort_scene.atmosphere = Atmosphere::default();
    let cam = Camera::look_at(Vec3::new(0.0, 0.0, 2.0), Vec3::new(0.0, 0.0, -3.0), 50.0);
    let front_corners = [
        Vec3::new(-1.5, -1.5, -2.0),
        Vec3::new(-1.5, 1.5, -2.0),
        Vec3::new(1.5, 1.5, -2.0),
        Vec3::new(1.5, -1.5, -2.0),
    ];
    let back_corners = [
        Vec3::new(-1.5, -1.5, -4.0),
        Vec3::new(-1.5, 1.5, -4.0),
        Vec3::new(1.5, 1.5, -4.0),
        Vec3::new(1.5, -1.5, -4.0),
    ];
    let (fv, fi) = push_quad(&mut sort_scene, front_corners, Vec3::Z, [1.0, 0.0, 0.0, 0.72]);
    let mut d_front = make_draw(fv, fi, RenderLayer::Transparent, LodClass::Near);
    d_front.bounds_center = Vec3::new(0.0, 0.0, -2.0);
    d_front.bounds_min = Vec3::new(-1.5, -1.5, -2.05);
    d_front.bounds_max = Vec3::new(1.5, 1.5, -1.95);
    d_front.emissive_boost = 1.0;

    let (bv, bi) = push_quad(&mut sort_scene, back_corners, Vec3::Z, [0.0, 0.0, 1.0, 0.72]);
    let mut d_back = make_draw(bv, bi, RenderLayer::Transparent, LodClass::Near);
    d_back.bounds_center = Vec3::new(0.0, 0.0, -4.0);
    d_back.bounds_min = Vec3::new(-1.5, -1.5, -4.05);
    d_back.bounds_max = Vec3::new(1.5, 1.5, -3.95);
    d_back.emissive_boost = 1.0;

    // Push FRONT before BACK intentionally!
    sort_scene.draws.push(d_front);
    sort_scene.draws.push(d_back);

    let mut renderer = Renderer::new_headless(&sort_scene).expect("sort renderer");
    let img = renderer.render_to_rgba8(64, 64, &cam).expect("render sort");
    let mid = (32 * 64 + 32) * 4;
    assert!(
        img[mid] > img[mid + 2] + 40,
        "front red quad must blend OVER back blue quad regardless of SceneData draw order (rgba={:?})",
        &img[mid..mid + 4]
    );

    // 2. L13-fx & L18b: Skid ring wrap (>2048 segments) + 180-deg reversal renders cleanly with
    //    zero NaN or visual corruption.
    for step in 0..2100usize {
        let dir = if step < 1050 { 1.0f32 } else { -1.0f32 };
        let z = if step < 1050 {
            -(step as f32) * 0.25
        } else {
            -(1050.0 * 0.25) + ((step - 1050) as f32) * 0.25
        };
        let w = WheelEffectInput {
            grounded: true,
            contact_pos: Vec3::new(0.0, 0.0, z),
            contact_normal: Vec3::Y,
            spray_origin: Vec3::new(0.0, 0.15, z),
            velocity: Vec3::new(0.0, 0.0, -dir * 12.0),
            slip_ratio: 0.75,
            slip_angle: 0.1,
            normal_load: 4000.0,
            tyre_width: 0.22,
            surface: EffectSurfaceKind::Tarmac,
            water_depth_m: 0.0,
            ..Default::default()
        };
        renderer.update_effects(&[w, w, w, w], 0.02);
    }
    let (skid_count, _) = renderer.effect_counts();
    assert_eq!(skid_count, 1600, "skid ring must wrap cleanly at MAX_SKID_SEGMENTS (1600)");

    // 3. L18a + V-Low3: Start-clock launch flare emitted BEFORE car flares even with >64 car flares,
    //    and wet reflection stays strictly above ground for a low-slung bumper camera.
    let mut flare_scene = SceneData::new();
    flare_scene.start_clock_matrix = Some(Mat4::from_translation(Vec3::new(0.0, 1.5, -6.0)));
    for i in 0..80u32 {
        flare_scene.car_light_flares.push(CarLightFlareDef {
            id: i,
            kind: CarLightKind::Headlight,
            car_part: format!("hl_{i}"),
            pos: [0.5, 0.6, -2.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 1.0, 1.0],
            size: 0.25,
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        });
    }
    let mut r_flare = Renderer::new_headless(&flare_scene).expect("flare renderer");
    r_flare.set_start_clock_state(StartClockDisplayState::from_seconds(0.0, true));
    r_flare.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    r_flare.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let low_cam = Camera::look_at(Vec3::new(0.0, 0.25, -10.0), Vec3::new(0.0, 1.5, -6.0), 60.0);
    let img_green = r_flare.render_to_rgba8(128, 96, &low_cam).expect("render green clock flare");
    assert_eq!(
        r_flare.last_flare_quad_count(),
        72,
        "start-clock flare + car flares must fill cleanly up to MAX_LIGHT_FLARES (72)"
    );
    r_flare.set_start_clock_state(StartClockDisplayState::from_seconds(3.0, false));
    let img_red = r_flare.render_to_rgba8(128, 96, &low_cam).expect("render red clock flare");
    assert!(
        count_diff_pixels(&img_green, &img_red, 20) > 10,
        "start-clock launch flare must still render visibly (green vs red) even when 80 car flares saturate MAX_LIGHT_FLARES"
    );

    // 4. Menu active renders cleanly with no panic.
    r_flare.set_menu(Some(MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        focus: MenuFocusPane::Stages,
        stages: Vec::new(),
        selected_stage: 0,
        cars: Vec::new(),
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
    }));
    let _ = r_flare
        .render_to_rgba8(160, 120, &low_cam)
        .expect("render menu overlay");

    // 5. L14-ws & L17-lw: StartMarshal gets `time_offset_s == 0.0` from `spawn_stage_start_marshals`
    //    and syncs pose cleanly to start-clock countdown vs green light (holding final pose)!
    let Some(root) = game_root() else {
        return;
    };
    let mut fallback_scene = SceneData::new();
    fallback_scene.start_pose = StageStartPose {
        position: Vec3::ZERO,
        forward: Vec3::NEG_Z,
    };
    let spawned = spawn_stage_start_marshals(&root, &mut fallback_scene, |_, _, y| y);
    if spawned > 0 {
        let sm = fallback_scene
            .animated_characters
            .iter()
            .find(|c| c.behavior == rbr_render::scene::CharacterBehaviorKind::StartMarshal)
            .expect("spawn_stage_start_marshals must spawn a StartMarshal");
        assert!(
            sm.time_offset_s.abs() < 1e-6,
            "StartMarshal must start with zero phase offset (got {})",
            sm.time_offset_s
        );

        let mut marshal_only = SceneData::new();
        load_animated_character_into_scene(
            &root,
            "SGS/ar_marshal_00.sgs",
            Some("SGA/anim_countdown.sga"),
            Mat4::IDENTITY,
            0.0,
            &mut marshal_only,
        )
        .expect("load StartMarshal alone");
        marshal_only.animated_characters[0].behavior =
            rbr_render::scene::CharacterBehaviorKind::StartMarshal;

        let mut r_m = Renderer::new_headless(&marshal_only).expect("marshal renderer");
        let m_cam = Camera::look_at(Vec3::new(0.0, 1.4, 4.0), Vec3::new(0.0, 0.9, 0.0), 50.0);
        r_m.set_start_clock_state(StartClockDisplayState::from_seconds(4.8, false));
        r_m.update_animated_characters(0.0);
        let f_start = r_m.render_to_rgba8(160, 120, &m_cam).expect("marshal 4.8s");

        r_m.set_start_clock_state(StartClockDisplayState::from_seconds(0.0, true));
        r_m.update_animated_characters(0.0);
        let f_green = r_m.render_to_rgba8(160, 120, &m_cam).expect("marshal green");

        // Changing elapsed_s while green_light stays true must hold the exact same final pose!
        r_m.update_animated_characters(25.0);
        let f_green_held = r_m
            .render_to_rgba8(160, 120, &m_cam)
            .expect("marshal green held");
        assert!(
            count_diff_pixels(&f_start, &f_green, 6) > 5,
            "StartMarshal must advance pose from countdown (4.8s) to green light"
        );
        assert_eq!(
            count_diff_pixels(&f_green, &f_green_held, 0),
            0,
            "StartMarshal must hold final launch pose after green_light (not loop away)"
        );
    }
}

#[test]
fn heldout_rerbr_wave5_render_parity_rr1_through_rr13() {
    let root = game_root();

    // 1. RR-6 (Superbowl pre-terrain depth-off pass): a `RenderLayer::Sky` quad positioned IN FRONT
    //    of an opaque terrain quad (`z = 2.0` vs `z = 6.0`) must NOT write depth, so the bright
    //    green terrain quad behind it renders cleanly on top (100% terrain wins).
    {
        let mut s = SceneData::new();
        let red_tex = s.push_texture(TextureAsset::solid_rgba("sb_red", [220, 30, 30, 255]));
        let green_tex = s.push_texture(TextureAsset::solid_rgba("terr_green", [30, 220, 40, 255]));
        let (sb_v, sb_i) = push_quad(
            &mut s,
            [
                Vec3::new(-4.0, -4.0, 2.0),
                Vec3::new(-4.0, 4.0, 2.0),
                Vec3::new(4.0, 4.0, 2.0),
                Vec3::new(4.0, -4.0, 2.0),
            ],
            Vec3::NEG_Z,
            [1.0; 4],
        );
        let mut sb_d = make_draw(sb_v, sb_i, RenderLayer::Sky, LodClass::Always);
        sb_d.tex0 = red_tex;
        sb_d.is_sky = true;
        s.draws.push(sb_d);

        let (t_v, t_i) = push_quad(
            &mut s,
            [
                Vec3::new(-3.0, -3.0, 6.0),
                Vec3::new(-3.0, 3.0, 6.0),
                Vec3::new(3.0, 3.0, 6.0),
                Vec3::new(3.0, -3.0, 6.0),
            ],
            Vec3::NEG_Z,
            [1.0; 4],
        );
        let mut t_d = make_draw(t_v, t_i, RenderLayer::Opaque, LodClass::Always);
        t_d.tex0 = green_tex;
        s.draws.push(t_d);

        let mut r = Renderer::new_headless(&s).expect("rr6 renderer");
        r.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), 50.0);
        let rgba = r.render_to_rgba8(64, 64, &cam).expect("rr6 render");
        let mid = ((32 * 64 + 32) * 4) as usize;
        assert!(
            rgba[mid + 1] > rgba[mid] + 40,
            "RR-6: Superbowl Sky quad at z=2 must not write depth or occlude terrain at z=6 (center={:?})",
            &rgba[mid..mid + 4]
        );
    }

    // 2. RR-5 (`LODIn` `min_draw_dist` culling): a draw with `min_draw_dist = 8.0` is culled at
    //    distance 3 m and rendered at distance 12 m.
    {
        let mut s = SceneData::new();
        let (v, i) = push_quad(
            &mut s,
            [
                Vec3::new(-2.0, -2.0, 0.0),
                Vec3::new(-2.0, 2.0, 0.0),
                Vec3::new(2.0, 2.0, 0.0),
                Vec3::new(2.0, -2.0, 0.0),
            ],
            Vec3::NEG_Z,
            [1.0; 4],
        );
        let mut d = make_draw(v, i, RenderLayer::Cutout, LodClass::Always);
        d.min_draw_dist = 8.0;
        s.draws.push(d);

        let mut r = Renderer::new_headless(&s).expect("rr5 renderer");
        r.set_shadows_enabled(false);
        let near_cam = Camera::look_at(Vec3::new(0.0, 0.0, -3.0), Vec3::ZERO, 50.0);
        let _ = r.render_to_rgba8(32, 32, &near_cam).expect("rr5 near");
        assert_eq!(
            r.last_frame_stats().main_draws_submitted,
            0,
            "RR-5: draw inside min_draw_dist (3 m < 8 m) must be culled"
        );
        let far_cam = Camera::look_at(Vec3::new(0.0, 0.0, -12.0), Vec3::ZERO, 50.0);
        let _ = r.render_to_rgba8(32, 32, &far_cam).expect("rr5 far");
        assert_eq!(
            r.last_frame_stats().main_draws_submitted,
            1,
            "RR-5: draw beyond min_draw_dist (12 m > 8 m) must render"
        );
    }

    // 3. RR-9 (`car_ambient_scale` / `car_diffuse_scale` must NOT leak into BTB `Bump` stage surfaces).
    {
        let render_btb_bump = |car_scale: f32| -> [u8; 4] {
            let mut s = SceneData::new();
            s.atmosphere.sun_to_dir = Vec3::new(0.3, 0.85, -0.4).normalize();
            s.atmosphere.car_ambient_scale = car_scale;
            s.atmosphere.car_diffuse_scale = car_scale;
            let diff_tex = s.push_texture(TextureAsset::solid_rgba("diff", [140, 140, 140, 255]));
            let norm_tex = s.push_linear_texture(TextureAsset::solid_rgba("norm", [128, 128, 255, 255]));
            let (v, i) = push_quad(
                &mut s,
                [
                    Vec3::new(-4.0, 0.0, -4.0),
                    Vec3::new(-4.0, 0.0, 4.0),
                    Vec3::new(4.0, 0.0, 4.0),
                    Vec3::new(4.0, 0.0, -4.0),
                ],
                Vec3::Y,
                [1.0; 4],
            );
            let mut d = make_draw(v, i, RenderLayer::Cutout, LodClass::Always);
            d.tex0 = diff_tex;
            d.tex2 = Some(norm_tex);
            d.btb_shader_mode = BtbShaderMode::Bump;
            d.lit = false;
            s.draws.push(d);
            let mut r = Renderer::new_headless(&s).expect("rr9 btb renderer");
            r.set_shadows_enabled(false);
            let cam = Camera::look_at(Vec3::new(0.0, 5.0, -4.0), Vec3::ZERO, 50.0);
            let rgba = r.render_to_rgba8(32, 32, &cam).expect("rr9 btb render");
            let o = ((16 * 32 + 16) * 4) as usize;
            [rgba[o], rgba[o + 1], rgba[o + 2], rgba[o + 3]]
        };
        let px_lo = render_btb_bump(0.6);
        let px_hi = render_btb_bump(1.9);
        assert_eq!(
            px_lo, px_hi,
            "RR-9: Car_Ambient/Diffuse_Lighting must not leak into BTB Bump stage surfaces"
        );
    }

    // 4. RR-12 (Per-lamp `CarLightDamageState`, `ExtraLightPod`, `LightGlass*`, and FrontBumper independence).
    {
        let mut s = SceneData::new();
        let (v_gl, i_gl) = push_quad(
            &mut s,
            [
                Vec3::new(-1.0, -1.0, 2.0),
                Vec3::new(-1.0, 1.0, 2.0),
                Vec3::new(1.0, 1.0, 2.0),
                Vec3::new(1.0, -1.0, 2.0),
            ],
            Vec3::NEG_Z,
            [1.0; 4],
        );
        let mut d_glass = make_draw(v_gl, i_gl, RenderLayer::Transparent, LodClass::Always);
        d_glass.lamp_role = Some(rbr_render::CarLampRole::LightGlassFrontLeft);
        d_glass.transform_slot = 1;
        s.draws.push(d_glass);

        let mut d_pod = make_draw(v_gl, i_gl, RenderLayer::Opaque, LodClass::Always);
        d_pod.lamp_role = Some(rbr_render::CarLampRole::ExtraLightPod);
        d_pod.transform_slot = 1;
        s.draws.push(d_pod);

        let mut r = Renderer::new_headless(&s).expect("rr12 renderer");
        r.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0), 50.0);

        // Daytime headlights on: lightglass_lf visible, ExtraLightPod hidden (`night_dusk < 0.35`).
        r.set_vehicle_lights(VehicleLightState {
            headlights: true,
            ..Default::default()
        });
        r.set_night_dusk(0.0);
        let _ = r.render_to_rgba8(32, 32, &cam).expect("rr12 day");
        assert_eq!(r.last_frame_stats().main_draws_submitted, 1);

        // Nighttime headlights on: BOTH lightglass_lf AND ExtraLightPod visible.
        r.set_night_dusk(0.8);
        let _ = r.render_to_rgba8(32, 32, &cam).expect("rr12 night");
        assert_eq!(r.last_frame_stats().main_draws_submitted, 2);

        // Shatter LF glass only: lightglass_lf hides while ExtraLightPod stays visible!
        let mut dmg = rbr_render::CarLightDamageState::default();
        dmg.headlight_glass_intact[0] = false;
        r.set_car_light_damage(dmg);
        let _ = r.render_to_rgba8(32, 32, &cam).expect("rr12 shattered lf glass");
        assert_eq!(r.last_frame_stats().main_draws_submitted, 1);
    }

    // 5. Shipped asset checks (RR-1, RR-2, RR-4, RR-8, RR-9, RR-10, RR-11, RR-13).
    let Some(root) = root else {
        return;
    };

    // RR-1: `Cars/126P/126P.sgc` (contains negative-det mirrored meshes like `e_window_f`) must
    // have outward CW geometric normals matching vertex normals (never flipped inside-out).
    let p126 = "Cars/126P/126P.sgc";
    if root.join(p126).is_file() {
        let mut sc = SceneData::new();
        let mut opts = CarLoadOptions::new(p126);
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut sc).expect("load 126P");
        let mut agree = 0usize;
        let mut total = 0usize;
        for d in &sc.draws {
            if d.transform_slot != 1 {
                continue;
            }
            let start = d.first_index as usize;
            let end = start + d.index_count as usize;
            for tri in sc.indices[start..end].as_chunks::<3>().0 {
                let v0 = sc.vertices[(d.vertex_offset + tri[0]) as usize];
                let v1 = sc.vertices[(d.vertex_offset + tri[1]) as usize];
                let v2 = sc.vertices[(d.vertex_offset + tri[2]) as usize];
                let gn = (Vec3::from(v1.position) - Vec3::from(v0.position))
                    .cross(Vec3::from(v2.position) - Vec3::from(v0.position));
                if gn.length_squared() > 1e-10 {
                    let vn = Vec3::from(v0.normal) + Vec3::from(v1.normal) + Vec3::from(v2.normal);
                    if gn.dot(vn) > 0.0 {
                        agree += 1;
                    }
                    total += 1;
                }
            }
        }
        assert!(
            total > 500 && agree * 100 / total >= 95,
            "RR-1: 126P body CW geometric normals must agree with outward vertex normals ({agree}/{total})"
        );
    }

    // RR-2: Stacked tarmac wheelset car (`DS3_WRC` / `POLO_R_WRC_2016`) + `e_brakedisc_*` slots 25..=28.
    for car_rel in [
        "Cars/DS3_WRC/DS3_WRC.sgc",
        "Cars/POLO_R_WRC_2016/POLO_R_WRC_2016.sgc",
        "Cars/208_T16_R5_evo/208_T16_R5_evo.sgc",
    ] {
        if !root.join(car_rel).is_file() {
            continue;
        }
        let mut sc = SceneData::new();
        let mut opts = CarLoadOptions::new(car_rel);
        opts.tyre = rbr_render::TyreKind::Tarmac;
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut sc).expect("load RR-2 car");
        assert!(sc.car_wheels_centered, "RR-2: dynamic wheels must be centered for {car_rel}");
        let [lf, rf, lb, rb] = sc.car_wheel_pivots;
        assert!(
            lf.x > 0.4
                && rf.x < -0.4
                && lb.x > 0.4
                && rb.x < -0.4
                && (lb.z - lf.z) > 1.5
                && (rb.z - rf.z) > 1.5
                && (lf.z - rf.z).abs() < 0.25
                && (lb.z - rb.z).abs() < 0.25,
            "RR-2: {car_rel} tarmac wheels must sit on 4 distinct corners, got {lf:?} {rf:?} {lb:?} {rb:?}"
        );
        let bd_draws = sc
            .draws
            .iter()
            .filter(|d| {
                d.transform_slot >= rbr_render::BRAKEDISC_SLOT_BASE
                    && d.transform_slot < rbr_render::BRAKEDISC_SLOT_BASE + 4
            })
            .count();
        assert!(
            bd_draws >= 4,
            "RR-2: {car_rel} must bind e_brakedisc_* to slots 25..=28 (got {bd_draws})"
        );
    }

    // RR-9: `XSARA_shader_settings_clear.ini` populates per-material lighting scales on XSARA.
    if root.join("Cars/XSARA/XSARA.sgc").is_file() {
        let mut sc = SceneData::new();
        let mut opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut sc).expect("load XSARA");
        assert!(
            sc.draws
                .iter()
                .any(|d| (d.specular_color[1] - 1.60).abs() < 0.05),
            "RR-9: XSARA must apply CarPaint Kd=1.60 from XSARA_shader_settings_clear.ini"
        );
    }

    // RR-4, RR-8, RR-10, RR-11: Classic `.lbs` water (`track-20_O`), `.fnc` fences, ShadowTexture,
    // InteractiveObjects instanced `source_prop_id` tumbling deltas, and `StageWear` differentiation.
    if root.join("Maps/track-20_O.lbs").is_file() {
        let sc20 = load_stage(&root, &StageLoadOptions::new("Maps/track-20_O")).expect("load track-20_O");
        assert!(
            sc20.draws
                .iter()
                .any(|d| d.btb_shader_mode == BtbShaderMode::LbsWater),
            "RR-4: Maps/track-20_O must emit BtbShaderMode::LbsWater draws for .lbs (1,8) water"
        );
    }
    if root.join("Maps/track-4_O.lbs").is_file() {
        let sc4 = load_stage(&root, &StageLoadOptions::new("Maps/track-4_O")).expect("load track-4_O");
        assert!(
            sc4.draws
                .iter()
                .any(|d| d.btb_shader_mode == BtbShaderMode::LbsShadowSpec && d.tex2.is_some()),
            "RR-8: Maps/track-4_O must emit LbsShadowSpec draws with ShadowTexture0 (shadow_0.dat) bound to tex2"
        );
        assert!(
            sc4.textures
                .iter()
                .zip(sc4.texture_is_linear.iter())
                .any(|(t, &lin)| lin && t.name().to_ascii_lowercase().contains("shadow")),
            "RR-8: Maps/track-4_O must decode shadow_0.dat and mark it linear in texture_is_linear"
        );
    }
    if root.join("Maps/track-10_O.lbs").is_file() {
        let mut opts_new = StageLoadOptions::new("Maps/track-10_O");
        opts_new.wear = rbr_render::StageWear::New;
        let sc_new = load_stage(&root, &opts_new).expect("load track-10_O new");
        assert!(
            sc_new
                .draws
                .iter()
                .any(|d| d.btb_shader_mode == BtbShaderMode::LbsShadowSpec && d.tex3.is_some()),
            "RR-8: Maps/track-10_O must emit LbsShadowSpec draws with SpecularTexture0 bound to tex3"
        );
        assert!(
            sc_new
                .textures
                .iter()
                .any(|t| t.name().to_ascii_lowercase().contains("fence")),
            "RR-4: Maps/track-10_O must load .fnc fence textures from Textures/fence.dat"
        );
        let authored_pid = sc_new
            .instanced_groups
            .iter()
            .flat_map(|g| g.instances.iter())
            .find_map(|inst| inst.source_prop_id)
            .expect("RR-10: Maps/track-10_O must tag .lbs (1,6) InteractiveObjects with source_prop_id");
        let mut r10 = Renderer::new_headless(&sc_new).expect("track-10_O renderer");
        assert!(
            r10.has_authored_prop_id(authored_pid),
            "RR-10: Renderer must register authored .lbs (1,6) prop id {authored_pid:#x}"
        );
        r10.set_knocked_prop_deltas(&[(authored_pid, Mat4::from_translation(Vec3::new(0.0, 2.0, 0.0)))]);
        let cam = Camera::from_preset(rbr_render::CameraPreset::Start, sc_new.start_pose);
        let _ = r10.render_to_rgba8(64, 64, &cam).expect("render with knocked prop delta");
    }

    // RR-13: `.dls` `AnimationTrigger` velocity-lead dispatch triggers matching `node_id` earlier
    // at higher speed (`distance_m - lead_s * speed_mps`).
    if root.join("Maps/track-53_O.lbs").is_file() {
        let mut sc53 = load_stage(&root, &StageLoadOptions::new("Maps/track-53_O")).expect("load track-53_O");
        let _ = spawn_stage_start_marshals(&root, &mut sc53, |_, _, y| y);
        assert!(
            !sc53.stage_animation_triggers.is_empty(),
            "RR-13: Maps/track-53_O must populate stage_animation_triggers from .dls"
        );
        if let Some(ch_nid) = sc53.animated_characters.iter().find_map(|c| c.node_id) {
            sc53.stage_animation_triggers.push(rbr_formats::dls::DlsAnimationTrigger {
                object_id: ch_nid,
                kind: 1,
                distance_m: 1000.0,
                lead_s: 3.0,
            });
            let mut r53 = Renderer::new_headless(&sc53).expect("track-53_O renderer");
            assert_eq!(r53.triggered_character_count(), 0);
            // At 10 m/s, trigger_at = 1000 - 30 = 970 m -> distance 950 m must NOT trigger yet.
            r53.evaluate_stage_animation_triggers(950.0, 10.0, 5.0);
            assert_eq!(r53.triggered_character_count(), 0);
            // At 25 m/s, trigger_at = 1000 - 75 = 925 m -> distance 950 m MUST trigger!
            r53.evaluate_stage_animation_triggers(950.0, 25.0, 5.5);
            assert!(
                r53.triggered_character_count() >= 1,
                "RR-13: velocity-lead .dls AnimationTrigger must fire matching node_id at higher speed"
            );
        }
    }
}

#[test]
fn heldout_rerbr_wave6_low_render_rr14_rr15() {
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Cars/XSARA/XSARA.sgc").is_file() {
        return;
    }

    // 1. RR-14: `Cars/GhostCarSettings.ini` parsed, `ghost_*` mesh preferred, and distance^2 fadeout
    //    makes overlapping ghost nearly invisible while distant ghost renders clearly.
    let g_ini = rbr_formats::ini::IniDoc::parse_bytes(
        &std::fs::read(root.join("Cars/GhostCarSettings.ini")).expect("read GhostCarSettings.ini"),
    );
    let gs = rbr_formats::ini::parse_ghost_car_settings(&g_ini);
    assert!((gs.ambient[0] - 0.5).abs() < 1e-4 && (gs.ambient[2] - 0.7).abs() < 1e-4);
    assert!((gs.fade_distance - 100.0).abs() < 1e-4);
    assert!((gs.max_opacity - 0.7).abs() < 1e-4);

    let mut full_car = SceneData::new();
    load_car_into_scene(&root, &CarLoadOptions::new("Cars/XSARA/XSARA.sgc"), &mut full_car)
        .expect("load full XSARA");
    let mut ghost_car = SceneData::new();
    let mut g_opts = CarLoadOptions::new("Cars/XSARA/XSARA.sgc");
    g_opts.as_ghost = true;
    load_car_into_scene(&root, &g_opts, &mut ghost_car).expect("load ghost XSARA");
    assert!(
        !ghost_car.draws.is_empty() && ghost_car.draws.len() < full_car.draws.len() / 2,
        "RR-14: ghost XSARA must prefer shipped ghost_* mesh over full exterior parts (ghost={} vs full={})",
        ghost_car.draws.len(),
        full_car.draws.len()
    );
    assert!(
        ghost_car.draws.iter().all(|d| (d.specular_color[0] - 100.0).abs() < 1e-3
            && (d.base_color[3] - 0.7).abs() < 1e-3),
        "RR-14: ghost draws must carry GhostCarSettings.ini FadeDistance=100 & MaxOpacity=0.7"
    );

    let mut r_empty = Renderer::new_headless(&SceneData::new()).expect("empty renderer");
    let mut r_ghost = Renderer::new_headless(&ghost_car).expect("ghost renderer");
    r_ghost.set_ghost_pose(true, Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    // Close camera (0.8 m from ghost origin -> alpha ≈ 0.64 / 100 = 0.0064) vs far (7.5 m -> alpha ≈ 0.56)
    let cam_close = Camera::look_at(Vec3::new(0.0, 0.8, 0.1), Vec3::new(0.0, 0.8, -2.0), 60.0);
    let cam_far = Camera::look_at(Vec3::new(0.0, 1.8, -7.5), Vec3::new(0.0, 0.8, 0.0), 50.0);
    let e_close = r_empty.render_to_rgba8(120, 90, &cam_close).expect("empty close");
    let g_close = r_ghost.render_to_rgba8(120, 90, &cam_close).expect("ghost close");
    let e_far = r_empty.render_to_rgba8(120, 90, &cam_far).expect("empty far");
    let g_far = r_ghost.render_to_rgba8(120, 90, &cam_far).expect("ghost far");
    let close_diff = count_diff_pixels(&e_close, &g_close, 12);
    let far_diff = count_diff_pixels(&e_far, &g_far, 12);
    assert!(
        far_diff > 100 && close_diff < 20,
        "RR-14: ghost must fade out near camera (close_diff={close_diff}, far_diff={far_diff})"
    );

    // 2. RR-15: Car window crack UVs center on `0.375`/`0.625` (never seam `0.5` on side windows).
    let mut found_front_window = false;
    let mut found_side_window = false;
    for d in &full_car.draws {
        if (d.car_wear_flags & 4) == 0 {
            continue;
        }
        let slot = (d.car_wear_flags >> 3) & 7;
        let start = d.first_index as usize;
        let end = start + d.index_count as usize;
        let mut sum_u1 = 0.0f64;
        let mut sum_u2 = 0.0f64;
        let mut n = 0usize;
        for &idx in &full_car.indices[start..end] {
            let v = full_car.vertices[(d.vertex_offset + idx) as usize];
            sum_u1 += f64::from(v.uv1[0]);
            sum_u2 += f64::from(v.uv2[0]);
            n += 1;
        }
        if n == 0 {
            continue;
        }
        let avg_u1 = (sum_u1 / n as f64) as f32;
        let avg_u2 = (sum_u2 / n as f64) as f32;
        if slot == 0 || slot == 5 {
            found_front_window = true;
            assert!(
                (avg_u1 - 0.375).abs() < 0.08 && (avg_u2 - 0.625).abs() < 0.08,
                "RR-15: front/rear crack UVs must center on 0.375/0.625, got uv1={avg_u1:.3}, uv2={avg_u2:.3}"
            );
        } else if (1..=4).contains(&slot) {
            found_side_window = true;
            let expected = if slot % 2 == 1 { 0.375 } else { 0.625 };
            assert!(
                (avg_u1 - expected).abs() < 0.08,
                "RR-15: side window slot {slot} must center on {expected}, got {avg_u1:.3}"
            );
        }
    }
    assert!(
        found_front_window && found_side_window,
        "RR-15: XSARA must exercise both front/rear and side window crack UV slots"
    );
}

#[test]
fn heldout_rerbr_round2_render_rr2_2_to_rr2_4() {
    use rbr_formats::lbs::LbsUvAddressMode;
    use rbr_render::{CarLoadOptions, StageLoadOptions, TyreKind, load_car_into_scene, load_stage};

    let Some(root) = game_root() else {
        return;
    };

    // 1. RR2-2 & RR2-3 on real classic stage `Maps/track-10_O`:
    //    - `.fnc` fences use retail `0.074 m` / `0.900 m` band heights, `uv_address_v == Repeat`,
    //      and post height `1.1 m` with narrow `0.015 m` half-width and post UV sub-rect.
    //    - `LbsShadowSpec` specular draws forward dedicated `v.uv3 != v.uv0` (`uv_spec`) AND
    //      non-zero `v.weights[1]` (`spec_strength`).
    if root.join("Maps/track-10_O.lbs").is_file() {
        let stage = load_stage(&root, &StageLoadOptions::new("Maps/track-10_O"))
            .expect("load Maps/track-10_O");

        let mut saw_tape_span = false;
        let mut saw_post_subrect = false;
        for d in &stage.draws {
            if d.layer != RenderLayer::Cutout || d.max_draw_dist < 210.0 || d.max_draw_dist > 270.0
            {
                continue;
            }
            let start = d.first_index as usize;
            let end = start + d.index_count as usize;
            if (d.max_draw_dist - 260.0).abs() < 1.0 {
                // Span draw: retail rally tape has `dy == 0.074 m` and `u1 >= 14.0`, `uv_address_v == Repeat`.
                let v0 = stage.vertices[(d.vertex_offset + stage.indices[start]) as usize];
                let v1 = stage.vertices[(d.vertex_offset + stage.indices[start + 1]) as usize];
                let dy = (v1.position[1] - v0.position[1]).abs();
                if (dy - 0.074).abs() < 0.005 {
                    saw_tape_span = true;
                    assert_eq!(
                        d.uv_address_v,
                        LbsUvAddressMode::Repeat,
                        "RR2-2: fence span draws must use Repeat on V"
                    );
                }
            } else if (d.max_draw_dist - 220.0).abs() < 1.0 && end >= start + 2 {
                let v0 = stage.vertices[(d.vertex_offset + stage.indices[start]) as usize];
                let v1 = stage.vertices[(d.vertex_offset + stage.indices[start + 1]) as usize];
                let h = (v1.position[1] - v0.position[1]).abs();
                assert!(
                    (h - 1.1).abs() < 0.005,
                    "RR2-2: fence post height must be retail 1.1 m, got {h:.4}"
                );
                if v0.uv0[0] > 0.5 && v0.uv0[0] < 1.0 && v1.uv0[1] > 0.01 && v0.uv0[1] < 0.8 {
                    saw_post_subrect = true;
                }
            }
        }
        assert!(
            saw_tape_span && saw_post_subrect,
            "RR2-2: track-10_O must emit retail 0.074 m rally tape spans and atlas-subrect 1.1 m posts (tape={saw_tape_span}, post={saw_post_subrect})"
        );

        let mut spec_distinct_uv = 0usize;
        let mut spec_total = 0usize;
        for d in &stage.draws {
            if d.btb_shader_mode == BtbShaderMode::LbsShadowSpec && d.tex3.is_some() {
                let start = d.first_index as usize;
                let end = start + d.index_count as usize;
                for &idx in &stage.indices[start..end] {
                    let v = stage.vertices[(d.vertex_offset + idx) as usize];
                    if v.weights[1] > 0.01 {
                        spec_total += 1;
                        if (v.uv3[0] - v.uv0[0]).abs() > 1e-4 || (v.uv3[1] - v.uv0[1]).abs() > 1e-4
                        {
                            spec_distinct_uv += 1;
                        }
                    }
                }
            }
        }
        assert!(
            spec_total > 1000 && spec_distinct_uv * 2 > spec_total,
            "RR2-3: LbsShadowSpec vertices must carry distinct uv_spec in uv3 + spec_strength in weights.y (distinct={spec_distinct_uv}/{spec_total})"
        );
    }

    // 2. RR2-3 GPU shader proof: `LbsShadowSpec` samples `tex3` strictly at `in.uv3` (`uv_spec`), NOT `in.uv0`.
    {
        // Split 2x1 specular texture: left half (u=0.25) = BLACK, right half (u=0.75) = BRIGHT WHITE.
        let make_spec_scene = |uv_spec_u: f32| {
            let mut s = SceneData::new();
            s.atmosphere.sun_to_dir = Vec3::new(0.0, 0.707, -0.707);
            s.atmosphere.sun_intensity = 1.0;
            s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
            s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
            s.atmosphere.specular_alpha = 1.0;
            s.atmosphere.specular_glossiness = 8.0;
            let dark_tex = s.textures.len();
            s.textures.push(TextureAsset::Rgba8 {
                name: "dark_base".to_string(),
                width: 1,
                height: 1,
                data: vec![16, 16, 16, 255],
            });
            let spec_tex = s.textures.len();
            s.textures.push(TextureAsset::Rgba8 {
                name: "split_spec".to_string(),
                width: 2,
                height: 1,
                data: vec![0, 0, 0, 255, 255, 255, 255, 255],
            });
            let vb = s.vertices.len() as u32;
            let ib = s.indices.len() as u32;
            for p in [
                [-4.0, -4.0, 4.0],
                [4.0, -4.0, 4.0],
                [4.0, 4.0, 4.0],
                [-4.0, 4.0, 4.0],
            ] {
                s.vertices.push(GpuVertex {
                    position: p,
                    normal: [0.0, 0.45, -0.89],
                    color: [1.0; 4],
                    uv0: [0.25, 0.5],     // ALWAYS points to BLACK half of split_spec!
                    uv1: [0.25, 0.5],
                    uv2: [0.5, 0.5],
                    uv3: [uv_spec_u, 0.5], // Switches between BLACK (0.25) and WHITE (0.75)!
                    weights: [0.0, 1.0],
                });
            }
            s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
            let mut d = make_draw(vb, ib, RenderLayer::Cutout, LodClass::Always);
            d.index_count = 6;
            d.tex0 = dark_tex;
            d.tex3 = Some(spec_tex);
            d.btb_shader_mode = BtbShaderMode::LbsShadowSpec;
            s.draws.push(d);
            s
        };
        let cam = Camera::look_at(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 4.0), 60.0);
        let mut r0 = Renderer::new_headless(&make_spec_scene(0.25)).expect("spec dark");
        let mut r1 = Renderer::new_headless(&make_spec_scene(0.75)).expect("spec bright");
        r0.set_shadows_enabled(false);
        r1.set_shadows_enabled(false);
        let img0 = r0.render_to_rgba8(64, 64, &cam).expect("render dark");
        let img1 = r1.render_to_rgba8(64, 64, &cam).expect("render bright");
        let c = ((32 * 64 + 32) * 4) as usize;
        assert!(
            img1[c] > img0[c].saturating_add(30),
            "RR2-3: LbsShadowSpec shader must sample tex3 at uv3 (uv_spec), not uv0 (dark_px={}, bright_px={})",
            img0[c],
            img1[c]
        );
    }

    // 3. RR2-4: `i20_WRC_20` swapped gravel wheelset keeps outer ±0.84 m wheel track (never falls
    //    back to ±0.616 inner brake pins) and tarmac `car_ground_offset_y` ignores dropped stacked
    //    `rb`/`rf` raw Y (`-0.369`) so tyres sit flush without ~9.8 cm hover!
    let i20 = "Cars/i20_WRC_20/i20_WRC_20.sgc";
    if root.join(i20).is_file() {
        let mut g_scene = SceneData::new();
        let mut g_opts = CarLoadOptions::new(i20);
        g_opts.tyre = TyreKind::Gravel;
        g_opts.dynamic_car = true;
        load_car_into_scene(&root, &g_opts, &mut g_scene).expect("load i20 gravel");
        let [lf, rf, lb, rb] = g_scene.car_wheel_pivots;
        assert!(
            lf.x > 0.78 && lb.x > 0.78 && rf.x < -0.78 && rb.x < -0.78,
            "RR2-4: i20_WRC_20 gravel hubs must remap to outer ±0.84 m corners, not ±0.616 inner pins: {:?}",
            g_scene.car_wheel_pivots
        );

        let mut t_scene = SceneData::new();
        let mut t_opts = CarLoadOptions::new(i20);
        t_opts.tyre = TyreKind::Tarmac;
        t_opts.dynamic_car = true;
        load_car_into_scene(&root, &t_opts, &mut t_scene).expect("load i20 tarmac");
        assert!(
            (t_scene.car_ground_offset_y - g_scene.car_ground_offset_y).abs() < 0.04,
            "RR2-4: i20_WRC_20 tarmac ground_offset_y ({:.4}) must not be lifted ~9.8 cm by dropped raw rb/rf (gravel={:.4})",
            t_scene.car_ground_offset_y,
            g_scene.car_ground_offset_y
        );
    }
}

#[test]
fn outer_r4_a5_o4_2_4_5_discontinuity_reset_particle_fog_and_flare_gating_gpu() {
    // 1. `A5-O4-2`: `Renderer::break_skid_anchors()` purges airborne particles while preserving
    //    ground skidmarks and cleanly resetting temporal post-process/sun-flare/shadow caches.
    let mut fx_scene = SceneData::new();
    fx_scene.atmosphere = Atmosphere::default();
    let mut r_fx = Renderer::new_headless(&fx_scene).expect("fx renderer");
    let w0 = WheelEffectInput {
        grounded: true,
        contact_pos: Vec3::new(0.0, 0.0, -2.0),
        contact_normal: Vec3::Y,
        spray_origin: Vec3::new(0.0, 0.2, -2.0),
        velocity: Vec3::new(0.0, 0.0, -15.0),
        slip_ratio: 0.8,
        slip_angle: 0.2,
        normal_load: 4000.0,
        tyre_width: 0.22,
        surface: EffectSurfaceKind::Gravel,
        water_depth_m: 0.0,
        ..Default::default()
    };
    let mut w1 = w0;
    w1.contact_pos.z = -2.6;
    w1.spray_origin.z = -2.6;
    r_fx.update_effects(&[w0, w0, w0, w0], 0.05);
    r_fx.update_effects(&[w1, w1, w1, w1], 0.05);
    let (skids_before, parts_before) = r_fx.effect_counts();
    assert!(skids_before > 0 && parts_before > 0);
    r_fx.break_skid_anchors();
    let (skids_after, parts_after) = r_fx.effect_counts();
    assert_eq!(parts_after, 0, "A5-O4-2: break_skid_anchors must purge airborne particles");
    assert_eq!(skids_after, skids_before, "A5-O4-2: break_skid_anchors must keep ground skidmarks");

    // 2. `A5-O4-4`: `effects.wgsl` particle scattering applies retail `UseFog` (`scatter_mode = 1`
    //    Hoffman-Preetham & `scatter_mode = 2` BTB) along camera view-Z. Render a bright dust puff
    //    at `z = -80 m` under `UseFog = true` (black-free bright magenta fog) vs `UseFog = false`.
    let make_fog_img = |use_fog: bool, btb_mode: bool| -> Vec<u8> {
        let mut s = SceneData::new();
        s.atmosphere = Atmosphere::default();
        s.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
        s.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
        s.atmosphere.ambient_color = [0.1, 0.1, 0.1];
        s.atmosphere.diffuse_color = [0.1, 0.1, 0.1];
        s.atmosphere.fog_color = [0.95, 0.1, 0.95];
        s.atmosphere.fog_start = 1.0;
        s.atmosphere.fog_end = 25.0;
        s.atmosphere.use_fog = use_fog;
        s.atmosphere.scatter_mode = if btb_mode { 2 } else { 1 };
        s.atmosphere.scattering = rbr_render::RetailScatteringConstants {
            sun_dir_c41: [0.0, 1.0, 0.0],
            sun_trans_c55: [1.0, 1.0, 1.0, 1.0],
            terr_refl_c56: [1.0, 1.0, 1.0],
            extinction: 1.0,
            raw_fog_start: 1.0,
            raw_fog_end: 25.0,
            raw_fog_rgb: [0.95, 0.1, 0.95],
            raw_use_fog: use_fog,
            ..rbr_render::RetailScatteringConstants::default()
        };
        let mut r = Renderer::new_headless(&s).expect("fog renderer");
        let w = WheelEffectInput {
            grounded: true,
            contact_pos: Vec3::new(0.0, 0.0, -40.0),
            contact_normal: Vec3::Y,
            spray_origin: Vec3::new(0.0, 0.5, -40.0),
            velocity: Vec3::new(0.0, 0.0, -25.0),
            slip_ratio: 0.9,
            slip_angle: 0.3,
            normal_load: 4500.0,
            tyre_width: 0.25,
            surface: EffectSurfaceKind::Gravel,
            water_depth_m: 0.0,
            ..Default::default()
        };
        for _ in 0..8 {
            r.update_effects(&[w, w, w, w], 0.04);
        }
        let cam = Camera::look_at(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 1.0, -40.0), 30.0);
        r.render_to_rgba8(64, 64, &cam).expect("render fogged particle")
    };
    let img_hp_nofog = make_fog_img(false, false);
    let img_hp_fog = make_fog_img(true, false);
    assert!(
        count_diff_pixels(&img_hp_nofog, &img_hp_fog, 5) > 10,
        "A5-O4-4: scatter_mode=1 UseFog=true must visibly fog distant particles in effects.wgsl"
    );
    let img_btb_nofog = make_fog_img(false, true);
    let img_btb_fog = make_fog_img(true, true);
    assert!(
        count_diff_pixels(&img_btb_nofog, &img_btb_fog, 5) > 10,
        "A5-O4-4: scatter_mode=2 BTB UseFog=true must visibly fog distant particles in effects.wgsl"
    );

    // 2b. `A5-R4-4`: Rayleigh/Mie scattering, `Particle.vso` `cos_theta = min(dot, 0.0)` clamp
    //     when sun is behind the camera (`dot > 0`), and night darkening in BOTH `scatter_mode = 1`
    //     and `scatter_mode = 0`.
    let make_scatter_img = |scatter_mode: u32, use_fog: bool, sun_c41: [f32; 3], night: f32| -> (Vec<u8>, Vec<u8>) {
        let mut s = SceneData::new();
        s.atmosphere = Atmosphere::default();
        s.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
        s.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
        s.atmosphere.ambient_color = [0.1, 0.1, 0.1];
        s.atmosphere.diffuse_color = [0.1, 0.1, 0.1];
        s.atmosphere.fog_color = [0.95, 0.1, 0.95];
        s.atmosphere.fog_start = 1.0;
        s.atmosphere.fog_end = 25.0;
        s.atmosphere.fog_density = 1.0;
        s.atmosphere.use_fog = use_fog;
        s.atmosphere.night_dusk_factor = night;
        s.atmosphere.scatter_mode = scatter_mode;
        s.atmosphere.scattering = rbr_render::RetailScatteringConstants {
            sun_dir_c41: sun_c41,
            sun_trans_c55: [1.0, 1.0, 1.0, 1.0],
            terr_refl_c56: [1.0, 1.0, 1.0],
            extinction: 1.0,
            inscattering: 1.0,
            beta_dr_c59: [0.02, 0.02, 0.02],
            beta_dm_c60: [0.015, 0.015, 0.015],
            brm_c61: [0.03, 0.03, 0.03],
            hg_c63: [0.5, 1.25, 1.0],
            raw_fog_start: 1.0,
            raw_fog_end: 25.0,
            raw_fog_rgb: [0.95, 0.1, 0.95],
            raw_use_fog: use_fog,
            ..rbr_render::RetailScatteringConstants::default()
        };
        let mut r = Renderer::new_headless(&s).expect("scatter renderer");
        let cam = Camera::look_at(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 1.0, -40.0), 30.0);
        let bg = r.render_to_rgba8(64, 64, &cam).expect("render bg");
        let w = WheelEffectInput {
            grounded: true,
            contact_pos: Vec3::new(0.0, 0.0, -40.0),
            contact_normal: Vec3::Y,
            spray_origin: Vec3::new(0.0, 0.5, -40.0),
            velocity: Vec3::new(0.0, 0.0, -25.0),
            slip_ratio: 0.9,
            slip_angle: 0.3,
            normal_load: 4500.0,
            tyre_width: 0.25,
            surface: EffectSurfaceKind::Gravel,
            water_depth_m: 0.0,
            ..Default::default()
        };
        for _ in 0..8 {
            r.update_effects(&[w, w, w, w], 0.04);
        }
        let fg = r.render_to_rgba8(64, 64, &cam).expect("render scatter particle");
        (fg, bg)
    };
    // `view_v` points from particle (z=-40) to eye (z=0) -> `+Z` (within 15 deg across 30 deg FOV).
    // Two distinct back-hemisphere sun dirs (`+Z` dot≈+1.0 and `(0, 0.707, 0.707)` dot≈+0.71 > 0 for
    // every pixel in view) MUST both clamp `cos_theta = min(dot, 0.0) == 0.0` identically (`0` diff
    // pixels), whereas sun in front (`-Z`, dot≈-1.0) differs visibly via forward Rayleigh/Mie scatter!
    let (img_sun_behind, _) = make_scatter_img(1, false, [0.0, 0.0, 1.0], 0.0);
    let (img_sun_behind_diag, _) = make_scatter_img(1, false, [0.0, 0.707_106_77, 0.707_106_77], 0.0);
    let (img_sun_front, _) = make_scatter_img(1, false, [0.0, 0.0, -1.0], 0.0);
    assert_eq!(
        count_diff_pixels(&img_sun_behind, &img_sun_behind_diag, 2),
        0,
        "A5-R4-4: Particle.vso cos_theta=min(dot, 0.0) must clamp all dot>0 directions identically to 0.0"
    );
    assert!(
        count_diff_pixels(&img_sun_front, &img_sun_behind, 5) > 10,
        "A5-R4-4: forward Rayleigh/Mie inscatter (dot<0) must visibly brighten particles vs clamped dot>0"
    );
    // Night darkening in BOTH `scatter_mode = 1` (Hoffman-Preetham `o_d1` + `retail_fog_color`)
    // and `scatter_mode = 0` (`fog_lin` darkened at night): identify exact particle-covered pixel
    // indices from the `m0_clear_fg`/`m0_clear_bg` diff so sky background pixels never drown out
    // the particle cloud's fogged red channel (`magenta fog R = 0.95`).
    let sum_rgb = |img: &[u8]| -> u64 {
        img.as_chunks::<4>()
            .0
            .iter()
            .map(|px| u64::from(px[0]) + u64::from(px[1]) + u64::from(px[2]))
            .sum()
    };
    let (m0_clear_fg, m0_clear_bg) = make_scatter_img(0, false, [0.0, 1.0, 0.0], 0.0);
    let particle_px_indices: Vec<usize> = m0_clear_fg
        .as_chunks::<4>()
        .0
        .iter()
        .zip(m0_clear_bg.as_chunks::<4>().0.iter())
        .enumerate()
        .filter_map(|(idx, (f, b))| {
            let dr = f[0].abs_diff(b[0]);
            let dg = f[1].abs_diff(b[1]);
            let db = f[2].abs_diff(b[2]);
            (dr > 2 || dg > 2 || db > 2).then_some(idx)
        })
        .collect();
    assert!(
        particle_px_indices.len() > 10 && particle_px_indices.len() < 1500,
        "precondition: dust cloud mask must isolate particle pixels (got {})",
        particle_px_indices.len()
    );
    let sum_particle_red = |img: &[u8]| -> u64 {
        particle_px_indices
            .iter()
            .map(|&idx| u64::from(img[idx * 4]))
            .sum()
    };
    let (m1_nofog_night, _) = make_scatter_img(1, false, [0.0, 0.0, -1.0], 1.0);
    let r_m1_nofog_day = sum_particle_red(&img_sun_front);
    let r_m1_nofog_night = sum_particle_red(&m1_nofog_night);
    let max_m1_nofog_night_r = particle_px_indices
        .iter()
        .map(|&idx| m1_nofog_night[idx * 4])
        .max()
        .unwrap_or(0);
    assert!(
        r_m1_nofog_day > 500
            && r_m1_nofog_night * 4 < r_m1_nofog_day
            && max_m1_nofog_night_r < 120,
        "A5-R4-4-TEST: scatter_mode=1 use_fog=false must darken o_d1 by day_scale_srgb at night (day_r={r_m1_nofog_day}, night_r={r_m1_nofog_night}, max_night_r={max_m1_nofog_night_r})"
    );
    let (m1_day, _) = make_scatter_img(1, true, [0.0, 0.0, -1.0], 0.0);
    let (m1_night, _) = make_scatter_img(1, true, [0.0, 0.0, -1.0], 1.0);
    let r_m1_day = sum_particle_red(&m1_day);
    let r_m1_night = sum_particle_red(&m1_night);
    assert!(
        r_m1_day > 500 && r_m1_night * 3 < r_m1_day,
        "A5-R4-4: scatter_mode=1 use_fog=true must darken retail_fog_color at night (day_r={r_m1_day}, night_r={r_m1_night})"
    );
    let (m0_day, _) = make_scatter_img(0, true, [0.0, 1.0, 0.0], 0.0);
    let (m0_night, _) = make_scatter_img(0, true, [0.0, 1.0, 0.0], 1.0);
    let r_m0_day = sum_particle_red(&m0_day);
    let r_m0_night = sum_particle_red(&m0_night);
    assert!(
        r_m0_day > 500 && r_m0_night * 3 < r_m0_day,
        "A5-R4-4: scatter_mode=0 must darken fog_color at night (day_r={r_m0_day}, night_r={r_m0_night})"
    );

    // 3. `A5-O4-5` / `A5-R4-2` / `A5-R4-3`:
    //    - `fs_flare` multiplies `s_sun.a` so alpha-masked per-car `Light*.tga` renders a circular/centered
    //      glow instead of a glowing square (`A5-R4-2`)
    //    - distinct per-car flare texture batching renders two different textures in one frame (`A5-R4-2`)
    //    - dual facing gate checks BOTH `dot(n, to_cam) > 0` AND `dot(-cam_fwd, n) > 0` independently
    //    - `dt == 0.0` HOLDS an initialized mid-fade value across pause while snapping uninitialized flares,
    //      and `dt = 0.75` is NOT clamped to `0.25` (`A5-R4-3`).
    let write_rgba_tga = |path: &std::path::Path, w: u16, h: u16, px_fn: &dyn Fn(u16, u16) -> [u8; 4]| {
        let mut hdr = [0u8; 18];
        hdr[2] = 2; // uncompressed true-color
        hdr[12] = (w & 0xFF) as u8;
        hdr[13] = (w >> 8) as u8;
        hdr[14] = (h & 0xFF) as u8;
        hdr[15] = (h >> 8) as u8;
        hdr[16] = 32; // 32-bit BGRA
        hdr[17] = 0x28; // top-left origin, 8-bit alpha
        let mut buf = Vec::with_capacity(18 + usize::from(w) * usize::from(h) * 4);
        buf.extend_from_slice(&hdr);
        for y in 0..h {
            for x in 0..w {
                let [r, g, b, a] = px_fn(x, y);
                buf.extend_from_slice(&[b, g, r, a]);
            }
        }
        std::fs::write(path, &buf).expect("write synthetic TGA");
    };
    let tmp_flare_dir = std::env::temp_dir().join(format!(
        "rbr_outer_r4_a5_flares_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp_flare_dir);
    std::fs::create_dir_all(&tmp_flare_dir).expect("create flare temp dir");
    // White RGB everywhere (`255,255,255`), alpha=255 strictly in center 4x4, alpha=0 on outer ring!
    write_rgba_tga(&tmp_flare_dir.join("LightAlpha.tga"), 16, 16, &|x, y| {
        let a = if (6..10).contains(&x) && (6..10).contains(&y) { 255 } else { 0 };
        [255, 255, 255, a]
    });
    // Distinct cyan-tinted alpha-masked flare to prove multi-texture batching:
    write_rgba_tga(&tmp_flare_dir.join("LightCyan.tga"), 16, 16, &|x, y| {
        let a = if (6..10).contains(&x) && (6..10).contains(&y) { 255 } else { 0 };
        [0, 255, 255, a]
    });

    let mut fl_scene = SceneData::new();
    fl_scene.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
    fl_scene.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
    fl_scene.car_is_dynamic = true;
    fl_scene.car_initial_body_matrix = Mat4::IDENTITY;
    fl_scene.car_light_flare_dir = Some(tmp_flare_dir.clone());
    fl_scene.car_light_flares = vec![CarLightFlareDef {
        id: 1,
        car_part: "light_lf".to_string(),
        kind: CarLightKind::Headlight,
        pos: [0.0, 0.6, -2.0],
        normal: [0.0, 0.0, -1.0],
        color_rgb: [1.0, 1.0, 1.0],
        size: 1.5,
        texture: "LightAlpha.tga".to_string(),
        fade_in_time_s: 1.0,
        fade_out_time_s: 1.0,
    }];
    let mut r_fl = Renderer::new_headless(&fl_scene).expect("flare gate renderer");
    r_fl.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    r_fl.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    // Gate 1: Camera BEHIND light (`z = +2`, looking `-Z`, `dot(n=-Z, to_cam=+Z) < 0`): 0 flares!
    let rear_cam = Camera::look_at(Vec3::new(0.0, 0.6, 2.0), Vec3::new(0.0, 0.6, -2.0), 60.0);
    let _ = r_fl.render_to_rgba8(64, 64, &rear_cam).expect("rear render");
    assert_eq!(
        r_fl.last_flare_quad_count(),
        0,
        "A5-O4-5: camera behind headlight normal must emit 0 flare quads"
    );
    // Gate 2 (`A5-R4-2`): Camera IN FRONT of light (`z = -6`, so `dot(to_cam, n) = +1 > 0`),
    // but LOOKING AWAY (`target = (0, 0.6, -12)` -> `cam_fwd = -Z`, `dot(-cam_fwd, n) = -1 <= 0`): 0 flares!
    let away_cam = Camera::look_at(Vec3::new(0.0, 0.6, -6.0), Vec3::new(0.0, 0.6, -12.0), 60.0);
    let _ = r_fl.render_to_rgba8(64, 64, &away_cam).expect("away render");
    assert_eq!(
        r_fl.last_flare_quad_count(),
        0,
        "A5-R4-2: dot(-cam_fwd, world_n) <= 0 must reject flare even when dot(to_cam, world_n) > 0"
    );

    // Camera IN FRONT facing light (`z = -5`, looking `+Z`, `size = 1.5` covers billboard corners):
    // 1. Initialize OFF at `dt = 0.0` (snaps `None -> Some(0.0)`).
    let front_cam = Camera::look_at(Vec3::new(0.0, 0.6, -5.0), Vec3::new(0.0, 0.6, -2.0), 60.0);
    r_fl.break_skid_anchors(); // clears car_flare_fades back to empty
    r_fl.set_vehicle_lights(VehicleLightState::default());
    r_fl.set_light_flare_dt(0.0);
    let _ = r_fl.render_to_rgba8(64, 64, &front_cam).expect("off snap");
    assert_eq!(r_fl.last_flare_quad_count(), 0);

    // 2. Turn ON and step `dt = 0.25` (`fade = 0.25`).
    r_fl.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    r_fl.set_light_flare_dt(0.25);
    let img_partial = r_fl.render_to_rgba8(64, 64, &front_cam).expect("partial fade-in");
    assert_eq!(r_fl.last_flare_quad_count(), 1);
    let sum_partial = sum_rgb(&img_partial);

    // 3. `A5-R4-3`: Pause (`dt = 0.0`) MUST HOLD `fade = 0.25` (NEVER snap to `1.0`)!
    r_fl.set_light_flare_dt(0.0);
    let img_paused = r_fl.render_to_rgba8(64, 64, &front_cam).expect("paused mid-fade");
    assert_eq!(
        sum_rgb(&img_paused),
        sum_partial,
        "A5-R4-3: dt=0.0 (pause/camera editor) must HOLD initialized mid-fade flare instead of snapping"
    );

    // 4. `A5-R4-3`: Step `dt = 0.75` (`0.25 + 0.75 = 1.0`, must NOT be clamped to `0.25 -> 0.50`!):
    //    stepping another `dt = 1.0` must produce identical intensity because fade ALREADY reached `1.0`!
    r_fl.set_light_flare_dt(0.75);
    let img_full = r_fl.render_to_rgba8(64, 64, &front_cam).expect("full fade-in after dt=0.75");
    r_fl.set_light_flare_dt(1.0);
    let img_full2 = r_fl.render_to_rgba8(64, 64, &front_cam).expect("steady full fade-in");
    let sum_full = sum_rgb(&img_full);
    let sum_full2 = sum_rgb(&img_full2);
    assert!(
        sum_full > sum_partial + 500 && sum_full == sum_full2,
        "A5-R4-3: dt=0.75 must advance 0.25->1.0 without 0.25s cap (partial={sum_partial}, full={sum_full}, full2={sum_full2})"
    );
    // 5. `A5-R4-2`: `LightAlpha.tga` center pixel `(32, 32)` is bright white while outer billboard pixels
    //    `(16, 16)` (inside the `size=1.5` billboard where RGB=255 but A=0!) MUST stay black!
    let center_px = &img_full[((32 * 64 + 32) * 4) as usize..((32 * 64 + 32) * 4 + 4) as usize];
    let outer_px = &img_full[((20 * 64 + 20) * 4) as usize..((20 * 64 + 20) * 4 + 4) as usize];
    assert!(
        center_px[0] > 140 && outer_px[0] < 10 && outer_px[1] < 10 && outer_px[2] < 10,
        "A5-R4-2: fs_flare must multiply s_sun.a so alpha-masked Light.tga renders center glow ({center_px:?}) with dark outer billboard ({outer_px:?})"
    );

    // 6. `A5-R4-2`: Multi-texture batching: left headlight (`LightAlpha.tga`, white) and right headlight
    //    (`LightCyan.tga`, cyan `R=0,G=255,B=255`) render distinctly in a single frame!
    let mut fl_multi = fl_scene;
    fl_multi.car_light_flares = vec![
        CarLightFlareDef {
            id: 1,
            car_part: "light_lf".to_string(),
            kind: CarLightKind::Headlight,
            pos: [-1.0, 0.6, -2.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 1.0, 1.0],
            size: 1.2,
            texture: "LightAlpha.tga".to_string(),
            fade_in_time_s: 0.0,
            fade_out_time_s: 0.0,
        },
        CarLightFlareDef {
            id: 2,
            car_part: "light_rf".to_string(),
            kind: CarLightKind::Headlight,
            pos: [1.0, 0.6, -2.0],
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 1.0, 1.0],
            size: 1.2,
            texture: "LightCyan.tga".to_string(),
            fade_in_time_s: 0.0,
            fade_out_time_s: 0.0,
        },
    ];
    let mut r_multi = Renderer::new_headless(&fl_multi).expect("multi-tex flare renderer");
    r_multi.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    r_multi.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    let img_multi = r_multi.render_to_rgba8(64, 64, &front_cam).expect("multi-tex render");
    assert_eq!(r_multi.last_flare_quad_count(), 2);
    // Camera at z=-5 looking +Z projects x=-1 (`LightAlpha.tga` white) to left half (x < 32)
    // and x=+1 (`LightCyan.tga` cyan R=0,G=255,B=255) to right half (x >= 32).
    let (mut left_r, mut left_g, mut right_r, mut right_g) = (0u64, 0u64, 0u64, 0u64);
    for y in 0..64 {
        for x in 0..64 {
            let i = ((y * 64 + x) * 4) as usize;
            if x < 32 {
                left_r += u64::from(img_multi[i]);
                left_g += u64::from(img_multi[i + 1]);
            } else {
                right_r += u64::from(img_multi[i]);
                right_g += u64::from(img_multi[i + 1]);
            }
        }
    }
    assert!(
        left_r > 400 && left_g > 400 && right_g > 400 && right_r < 20,
        "A5-R4-2: multi-texture flare batching must render white left (r={left_r},g={left_g}) and cyan right (r={right_r},g={right_g})"
    );

    // 7. Parked Triples multi-view flare visibility & spherical billboard basis (`renderer.rs:5028-5055`,
    //    `live_world.rs:2450,2636-2639`): in LH Y-up (`center_fwd = -Z`, `left = +X`), a flare at
    //    `(+3.0, 0.6, -1.732)` with normal `(-0.98, 0, -0.2)` viewed from `(0, 0.6, 0)` has
    //    `dot(-center_fwd, normal) = -0.2 < 0` so single-screen culls it (`0` quads), whereas Triples
    //    (`±60°` side screens) has `dot(-left_fwd, normal) ≈ +0.75 > 0` and renders it on the left monitor!
    let mut fl_triples = fl_multi;
    fl_triples.car_light_flares = vec![CarLightFlareDef {
        id: 9,
        car_part: "light_lf".to_string(),
        kind: CarLightKind::Headlight,
        pos: [3.0, 0.6, -1.732],
        normal: [-0.98, 0.0, -0.2],
        color_rgb: [1.0, 1.0, 1.0],
        size: 2.0,
        texture: "LightAlpha.tga".to_string(),
        fade_in_time_s: 0.0,
        fade_out_time_s: 0.0,
    }];
    let mut r_triples = Renderer::new_headless(&fl_triples).expect("triples flare renderer");
    r_triples.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    r_triples.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    let center_cam = Camera::look_at(Vec3::new(0.0, 0.6, 0.0), Vec3::new(0.0, 0.6, -5.0), 60.0);
    let _ = r_triples
        .render_to_rgba8(64, 64, &center_cam)
        .expect("single-screen side-normal flare");
    assert_eq!(
        r_triples.last_flare_quad_count(),
        0,
        "single-screen Gate 2 must cull flare with dot(-center_fwd, normal) = -0.2 < 0"
    );
    let mut t_state = rbr_render::TriplesRenderState {
        enabled: true,
        config: rbr_formats::triples::TriplesConfig::default_triple(64, 64),
        ..Default::default()
    };
    t_state
        .config
        .set_half_hz_mode(rbr_formats::triples::TriplesHalfHzMode::Off);
    r_triples.set_triples_state(t_state);
    r_triples.set_vehicle_lights(VehicleLightState::default());
    r_triples.set_light_flare_dt(0.1);
    let bg_triples = r_triples
        .render_to_rgba8(192, 64, &center_cam)
        .expect("triples bg without headlights");
    assert_eq!(r_triples.last_flare_quad_count(), 0);
    r_triples.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    r_triples.set_light_flare_dt(0.1);
    let img_triples = r_triples
        .render_to_rgba8(192, 64, &center_cam)
        .expect("triples side-normal flare");
    assert_eq!(
        r_triples.last_flare_quad_count(),
        1,
        "Triples multi-view Gate 2 must emit flare facing the angled left monitor"
    );
    let mut left_panel_diff = 0u64;
    for y in 0..64 {
        for x in 0..64 {
            let i = ((y * 192 + x) * 4) as usize;
            left_panel_diff += u64::from(img_triples[i].saturating_sub(bg_triples[i]))
                + u64::from(img_triples[i + 1].saturating_sub(bg_triples[i + 1]))
                + u64::from(img_triples[i + 2].saturating_sub(bg_triples[i + 2]));
        }
    }
    let horiz_span = (0..64)
        .filter(|&x| {
            let i = ((32 * 192 + x) * 4) as usize;
            img_triples[i].saturating_sub(bg_triples[i]) > 30
        })
        .count();
    let vert_span = (0..64)
        .filter(|&y| {
            let i = ((y * 192 + 32) * 4) as usize;
            img_triples[i].saturating_sub(bg_triples[i]) > 30
        })
        .count();
    assert!(
        left_panel_diff > 5000 && vert_span >= 12 && horiz_span * 5 >= vert_span * 4,
        "Triples left monitor must visibly render a round (non-foreshortened) spherical flare (diff={left_panel_diff}, horiz={horiz_span}, vert={vert_span})"
    );

    // 8. `dt > 0` broken taillight (`!lamp_works`) MUST extinguish immediately on the next frame,
    //    bypassing `fade_out_time_s = 2.0` (`live_world.rs:2597-2601`).
    let mut fl_tail = fl_triples;
    fl_tail.car_light_flares = vec![CarLightFlareDef {
        id: 10,
        car_part: "light_lb".to_string(),
        kind: CarLightKind::Taillight,
        pos: [0.0, 0.6, -2.0],
        normal: [0.0, 0.0, -1.0],
        color_rgb: [1.0, 0.1, 0.1],
        size: 1.5,
        texture: "LightAlpha.tga".to_string(),
        fade_in_time_s: 0.0,
        fade_out_time_s: 2.0,
    }];
    let mut r_tail = Renderer::new_headless(&fl_tail).expect("broken taillight flare renderer");
    r_tail.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    r_tail.set_vehicle_lights(VehicleLightState {
        headlights: true,
        brake: false,
        reverse: false,
    });
    r_tail.set_light_flare_dt(0.1);
    let _ = r_tail
        .render_to_rgba8(64, 64, &front_cam)
        .expect("intact taillight on");
    assert_eq!(r_tail.last_flare_quad_count(), 1);
    r_tail.set_car_light_damage(rbr_render::CarLightDamageState {
        taillight_works: [false, true],
        ..Default::default()
    });
    r_tail.set_light_flare_dt(0.1);
    let _ = r_tail
        .render_to_rgba8(64, 64, &front_cam)
        .expect("broken taillight immediate extinguish");
    assert_eq!(
        r_tail.last_flare_quad_count(),
        0,
        "broken taillight (!lamp_works) at dt=0.1 must extinguish immediately, bypassing fade_out_time_s=2.0"
    );
    let _ = std::fs::remove_dir_all(&tmp_flare_dir);
}
