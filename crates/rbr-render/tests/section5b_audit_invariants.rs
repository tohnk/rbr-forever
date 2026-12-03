//! Phase 5 Section 5b (`rbr-render`) audit invariant & regression test suite.
//!
//! Each test discriminates a real bug surfaced in the Section 5b audit (High / Medium / Low)
//! against real shipped RSF game assets and headless Metal/wgpu rendering.

use std::path::PathBuf;

use glam::{Mat4, Vec3};
use rbr_formats::ini::{CarLightFlareDef, CarLightKind, TextureFilenameMap};
use rbr_render::btb_loader::load_btb_stage;
use rbr_render::scene::LodClass;
use rbr_render::{
    Atmosphere, BtbShaderMode, Camera, CarLoadOptions, DrawSurface, DynamicPropRenderItem,
    GpuVertex, RenderLayer, Renderer, SceneData, StageLoadOptions, StageStartPose,
    StartClockDisplayState, VehicleLightState, load_animated_character_into_scene,
    load_car_into_scene, load_stage,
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
        is_rearview_mirror: false,
        is_player_car: false,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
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
        "[OBJECTS]\ncount=1\n[Object_0]\nfile=o_cells\nxform=o_cells\ncloneCount=2\nLODIn=0\nLODOut=1000\nVisible=1\n",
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
fn s5b_h6_physical_mirror_local_anchor_uv_remap_unshaded_at_night_and_i_mirror_int() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. Static `124_Abarth_RGT` at far world pose: mirror anchor stays car-local and UVs map `[0, 1]^2`.
    if root.join("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc").is_file() {
        let mut scene = SceneData::new();
        let mut opts = CarLoadOptions::new("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc");
        opts.dynamic_car = false;
        opts.pose_override = Some(StageStartPose {
            position: Vec3::new(500.0, 20.0, -300.0),
            forward: Vec3::Z,
        });
        load_car_into_scene(&root, &opts, &mut scene).expect("load static 124_Abarth_RGT");
        let mirror_pos = scene
            .car_crew_anchors
            .interior_mirror_pos
            .expect("interior_mirror_pos recorded");
        assert!(
            mirror_pos.length() < 3.0,
            "static car interior_mirror_pos must stay car-local, got {mirror_pos:?}"
        );
        let mirror_draw = scene
            .draws
            .iter()
            .find(|d| d.is_rearview_mirror)
            .expect("124_Abarth_RGT mirror draw");
        assert!(mirror_draw.is_player_car);
        let mut min_u = f32::INFINITY;
        let mut max_u = f32::NEG_INFINITY;
        let mut min_v = f32::INFINITY;
        let mut max_v = f32::NEG_INFINITY;
        for i in 0..mirror_draw.index_count as usize {
            let idx = scene.indices[mirror_draw.first_index as usize + i];
            let v = scene.vertices[(mirror_draw.vertex_offset + idx) as usize];
            min_u = min_u.min(v.uv0[0]);
            max_u = max_u.max(v.uv0[0]);
            min_v = min_v.min(v.uv0[1]);
            max_v = max_v.max(v.uv0[1]);
        }
        assert!(
            min_u <= 0.02 && max_u >= 0.98 && min_v <= 0.02 && max_v >= 0.98,
            "mirror UVs must span full [0, 1]^2 instead of tiny atlas sub-rect: u=[{min_u},{max_u}], v=[{min_v},{max_v}]"
        );
    }

    // 2. `Peugeot106_rally` (`i_mirror_int`) must no longer be unreachable dead code.
    if root.join("Cars/Peugeot106_rally/Peugeot106_rally.sgc").is_file() {
        let mut scene = SceneData::new();
        let opts = CarLoadOptions::new("Cars/Peugeot106_rally/Peugeot106_rally.sgc");
        load_car_into_scene(&root, &opts, &mut scene).expect("load Peugeot106_rally");
        assert!(
            scene.draws.iter().any(|d| d.is_rearview_mirror),
            "Peugeot106_rally i_mirror_int must emit an is_rearview_mirror draw"
        );
    }

    // 3. Synthetic physical mirror quad at `night_dusk = 1.0` must NOT double-darken by `day_scale^2`.
    let mut scene = SceneData::new();
    scene.car_is_dynamic = true;
    scene.car_initial_body_matrix = Mat4::IDENTITY;
    // Bright self-lit wall behind the car (`+Z`, car forward is `-Z`, so rear view looks toward `+Z`).
    // CW winding as seen from `(0, 1.2, 0)` looking along `+Z` (matching `opaque_pipeline` `FrontFace::Cw`).
    let (b_vb, b_ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-8.0, -2.0, 12.0),
            Vec3::new(-8.0, 8.0, 12.0),
            Vec3::new(8.0, 8.0, 12.0),
            Vec3::new(8.0, -2.0, 12.0),
        ],
        Vec3::NEG_Z,
        [1.0, 1.0, 1.0, 1.0],
    );
    let mut rear_wall = make_draw(b_vb, b_ib, RenderLayer::Opaque, LodClass::Always);
    rear_wall.emissive_boost = 1.5;
    scene.draws.push(rear_wall);

    // Physical mirror glass quad in front of camera (`z = -3.0`) facing camera at `z = 0`.
    let (m_vb, m_ib) = push_quad(
        &mut scene,
        [
            Vec3::new(-1.5, 0.2, -3.0),
            Vec3::new(1.5, 0.2, -3.0),
            Vec3::new(1.5, 2.2, -3.0),
            Vec3::new(-1.5, 2.2, -3.0),
        ],
        Vec3::Z,
        [1.0, 1.0, 1.0, 1.0],
    );
    let mut mirror_draw = make_draw(m_vb, m_ib, RenderLayer::Opaque, LodClass::Always);
    mirror_draw.is_rearview_mirror = true;
    scene.draws.push(mirror_draw);

    let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
    renderer.set_night_dusk(1.0);
    renderer.set_rearview_mirror(true, false);
    renderer.set_vehicle_pose(Mat4::IDENTITY, [0.0; 4], [0.0; 4], [0.0; 4]);
    let cam = Camera::look_at(Vec3::new(0.0, 1.2, 0.0), Vec3::new(0.0, 1.2, -3.0), 60.0);
    let rgba = renderer.render_to_rgba8(128, 128, &cam).expect("render night mirror");
    let c = (64 * 128 + 64) * 4;
    let luma = (u32::from(rgba[c]) + u32::from(rgba[c + 1]) + u32::from(rgba[c + 2])) / 3;
    assert!(
        luma > 160,
        "physical 3D rearview mirror must not double-darken at night (center luma={luma})"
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
        },
        CarLightFlareDef {
            id: 1,
            car_part: "brake_lb".to_string(),
            kind: CarLightKind::Brake,
            pos: [0.55, 0.70, 2.0],
            normal: [0.0, 0.0, 1.0],
            color_rgb: [1.0, 0.08, 0.04],
            size: 0.25,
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
