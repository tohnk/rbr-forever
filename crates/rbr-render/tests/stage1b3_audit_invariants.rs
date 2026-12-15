//! Stage 1B Slice 1B-3 (`rbr-render`) discriminating binary-parity regression tests.
//!
//! Every test below is verified to FAIL against pre-fix code and PASS after the corresponding
//! `RichardBurnsRally_SSE.exe` / `HedgeHog3D.dll` / `LocoMotion.dll` / `rbr_rx.dll` / `RBRHUD.dll`
//! parity fix.

use glam::{Mat4, Vec3};
use rbr_formats::ini::{TrackWeatherPreset, WeatherPresetKind};
use rbr_render::scene::{
    Atmosphere, BtbShaderMode, CAR_SHADER_CLASS_GLASS, CAR_SHADER_CLASS_PAINT,
    CAR_SHADER_CLASS_RIM_LIGHT, CAR_SHADER_CLASS_SHIFT, CAR_WEAR_FLAG_GLOSS, CAR_WEAR_FLAG_MUD,
    DrawSurface, GpuVertex, LodClass, RenderLayer, RetailScatteringConstants, SceneData,
    TextureAsset,
};
use rbr_render::{Camera, Renderer, load_btb_stage};

fn push_facing_quad(s: &mut SceneData, z: f32, half: f32, normal: Vec3, weights: [f32; 2]) -> (u32, u32) {
    let v0 = s.vertices.len() as u32;
    let n = normal.normalize().to_array();
    // Front-facing CW toward -Z eye looking at +Z
    for (p, uv) in [
        ([-half, -half, z], [0.0, 1.0]),
        ([-half, half, z], [0.0, 0.0]),
        ([half, half, z], [1.0, 0.0]),
        ([half, -half, z], [1.0, 1.0]),
    ] {
        s.vertices.push(GpuVertex {
            position: p,
            normal: n,
            color: [1.0; 4],
            uv0: uv,
            uv1: uv,
            uv2: uv,
            uv3: uv,
            weights,
        });
    }
    let i0 = s.indices.len() as u32;
    s.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    (v0, i0)
}

fn retail_unit_scatter(use_fog: bool) -> RetailScatteringConstants {
    RetailScatteringConstants {
        sun_dir_c41: [0.0, 0.0, -1.0],
        sun_trans_c55: [1.0, 1.0, 1.0, 1.0],
        terr_refl_c56: [1.0, 1.0, 1.0],
        beta_dr_c59: [0.0, 0.0, 0.0],
        beta_dm_c60: [0.0, 0.0, 0.0],
        brm_c61: [0.0, 0.0, 0.0],
        hg_c63: [0.36, 1.8, 1.6],
        extinction: 1.0,
        inscattering: 0.0,
        skybox_scale: 90.0,
        cloud_scale: 8.0,
        superbowl_scale: 0.2,
        superbowl_fog_start: 100.0,
        superbowl_fog_end: 5000.0,
        raw_fog_start: 100.0,
        raw_fog_end: 5000.0,
        raw_fog_rgb: [0.5, 0.5, 0.5],
        raw_use_fog: use_fog,
        raw_skybox_saturation: 0.0,
    }
}

/// Stage 1B-3 H1 (`shader.wgsl:1165-1169`): `LbsShadowSpec` multiplies diffuse directly by
/// `ShadowTexture` (`s2.rgb`) without lerping by `.lbs` `shadow_strength` (`in.weights.x`),
/// matching vanilla + RBRHUD `RL*Shadow*.pso`.
#[test]
fn stage1b3_h1_lbs_shadow_ignores_shadow_strength_lerp() {
    for &shadow_strength in &[0.0f32, 0.5f32] {
        let mut s = SceneData::new();
        s.atmosphere.scatter_mode = 1;
        s.atmosphere.scattering = retail_unit_scatter(false);
        s.atmosphere.wetness = 0.0;
        let white_tex = s.push_texture(TextureAsset::solid_rgba("white", [255, 255, 255, 255]));
        let black_shadow = s.push_texture(TextureAsset::solid_rgba("shadow_black", [0, 0, 0, 255]));
        let (v0, i0) = push_facing_quad(&mut s, 4.0, 3.0, Vec3::NEG_Z, [shadow_strength, 0.0]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            vertex_offset: v0,
            first_index: i0,
            index_count: 6,
            tex0: white_tex,
            tex2: Some(black_shadow),
            btb_shader_mode: BtbShaderMode::LbsShadowSpec,
            lit: false,
            ..DrawSurface::default()
        });
        let mut r = Renderer::new_headless(&s).expect("h1 renderer");
        r.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
        let rgba = r.render_to_rgba8(32, 32, &cam).expect("h1 render");
        let o = (16 * 32 + 16) * 4;
        assert!(
            rgba[o] <= 2 && rgba[o + 1] <= 2 && rgba[o + 2] <= 2,
            "H1: black ShadowTexture must darken LbsShadowSpec fully even at shadow_strength={shadow_strength}, got rgb={:?}",
            &rgba[o..o + 3]
        );
    }
}

/// Stage 1B-3 H2 (`shader.wgsl:1180-1184`): `RL*Specular*` applies DX8 `mul_sat_x4`
/// (`clamp(t2 * sat(v1.w) * 4.0, 0, 1)`) instead of clamping `v1.w * 4.0` to `1.0` before `* t2`.
#[test]
fn stage1b3_h2_lbs_specular_uses_mul_sat_x4_after_texture() {
    let mut s = SceneData::new();
    s.atmosphere.scatter_mode = 1;
    s.atmosphere.scattering = retail_unit_scatter(false);
    s.atmosphere.sun_to_dir = Vec3::NEG_Z;
    s.atmosphere.specular_alpha = 0.8;
    s.atmosphere.specular_glossiness = 4.0;
    s.atmosphere.wetness = 0.0;
    let black_tex = s.push_texture(TextureAsset::solid_rgba("black", [0, 0, 0, 255]));
    let white_shadow = s.push_texture(TextureAsset::solid_rgba("shadow_w", [255, 255, 255, 255]));
    // Specular texture sRGB 0.25 (64/255): with v1.w = 0.8 -> retail mul_sat_x4 = 0.25 * 0.8 * 4 = 0.80 (~204/255);
    // buggy pre-clamp gives min(0.8*4, 1.0) * 0.25 = 0.25 (~64/255).
    let spec_tex = s.push_texture(TextureAsset::solid_rgba("spec_qtr", [64, 64, 64, 255]));
    let (v0, i0) = push_facing_quad(&mut s, 4.0, 3.0, Vec3::NEG_Z, [1.0, 1.0]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        vertex_offset: v0,
        first_index: i0,
        index_count: 6,
        tex0: black_tex,
        tex2: Some(white_shadow),
        tex3: Some(spec_tex),
        btb_shader_mode: BtbShaderMode::LbsShadowSpec,
        lit: false,
        ..DrawSurface::default()
    });
    let mut r = Renderer::new_headless(&s).expect("h2 renderer");
    r.set_shadows_enabled(false);
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let rgba = r.render_to_rgba8(32, 32, &cam).expect("h2 render");
    let o = (16 * 32 + 16) * 4;
    assert!(
        rgba[o] >= 175,
        "H2: mul_sat_x4(t2=0.25, v1.w=0.8) must yield ~204/255 sRGB (pre-fix caps at ~64), got {}",
        rgba[o]
    );
}

/// Stage 1B-3 H3 (`shader.wgsl:951-956`): Car Fresnel uses clamp-bound
/// `clamp(0.04 + 0.96 * (1 - N.V)^p, FresnelMin, FresnelMax) * Kf` without `0.025 + 0.32*curve`.
#[test]
fn stage1b3_h3_car_fresnel_clamp_bound_without_032_attenuation() {
    let mut s = SceneData::new();
    s.atmosphere.sun_to_dir = Vec3::new(0.0, 1.0, 0.0);
    s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    s.atmosphere.sky_horizon = [1.0, 1.0, 1.0];
    s.atmosphere.sky_zenith = [1.0, 1.0, 1.0];
    s.atmosphere.wetness = 0.0;
    let black_gloss = s.push_texture(TextureAsset::solid_rgba("black_gloss", [0, 0, 0, 255]));
    // Normal tilted 60 deg upward from view (-Z): ndv = 0.5, refl_dir.y = +0.866 (pure white sky).
    // Clamp-bound Fresnel: 0.04 + 0.96 * sqrt(0.5) = 0.719 -> clamped to fmax=0.50 -> * Kf(0.5) = 0.25 linear (~136 sRGB).
    // Pre-fix 0.025 + 0.32 * 0.482 = 0.179 * 0.5 = 0.089 linear (~85 sRGB).
    let n_60 = Vec3::new(0.0, 0.866_025_4, -0.5);
    let (v0, i0) = push_facing_quad(&mut s, 4.0, 3.0, n_60, [0.0, 0.0]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        vertex_offset: v0,
        first_index: i0,
        index_count: 6,
        tex0: black_gloss,
        lit: true,
        specular_color: [0.0, 0.0, 0.5], // Ka=0, Kd=0, Kf=0.5
        car_shader_params: [0.44, 0.50, 0.5, 0.0], // FresnelMin, FresnelMax, FresnelPower, Ks=0
        car_cook_torrance_bm: [0.0, 35.0],
        car_wear_flags: CAR_SHADER_CLASS_PAINT << CAR_SHADER_CLASS_SHIFT,
        ..DrawSurface::default()
    });
    let mut r = Renderer::new_headless(&s).expect("h3 renderer");
    r.set_shadows_enabled(false);
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let rgba = r.render_to_rgba8(32, 32, &cam).expect("h3 render");
    let o = (16 * 32 + 16) * 4;
    assert!(
        rgba[o] >= 115,
        "H3: clamp-bound CarPaint Fresnel (fmax=0.50 * Kf=0.50 = 0.25) must render bright reflection (pre-fix ~75-85), got {}",
        rgba[o]
    );
}

/// Stage 1B-3 M3 (`shader.wgsl:950, 1464-1466`): `CarPaint1` clearcoat mask multiplies by
/// `(1.0 - dirt.b)` (`t2.z`), matching vanilla + RBRHUD `CarPaint1.pso`.
#[test]
fn stage1b3_m3_car_paint_clearcoat_respects_dirt_blue_channel() {
    let render_with_dirt_b = |dirt_b: u8| -> u8 {
        let mut s = SceneData::new();
        s.atmosphere.sun_to_dir = Vec3::new(0.0, 1.0, 0.0);
        s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
        s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
        s.atmosphere.sky_horizon = [1.0, 1.0, 1.0];
        s.atmosphere.sky_zenith = [1.0, 1.0, 1.0];
        let black_gloss = s.push_texture(TextureAsset::solid_rgba("black_gloss", [0, 0, 0, 255]));
        // mud alpha = 0 (clean car), only blue channel toggles clearcoat mask!
        let dirt_tex = s.push_texture(TextureAsset::solid_rgba("dirt", [0, 0, dirt_b, 0]));
        let (v0, i0) = push_facing_quad(&mut s, 4.0, 3.0, Vec3::NEG_Z, [0.0, 0.0]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            vertex_offset: v0,
            first_index: i0,
            index_count: 6,
            tex0: black_gloss,
            tex1: Some(dirt_tex),
            lit: true,
            specular_color: [0.0, 0.0, 1.0],
            car_shader_params: [0.6, 1.0, 1.0, 0.0],
            car_cook_torrance_bm: [0.0, 35.0],
            car_wear_flags: (CAR_SHADER_CLASS_PAINT << CAR_SHADER_CLASS_SHIFT) | CAR_WEAR_FLAG_MUD,
            ..DrawSurface::default()
        });
        let mut r = Renderer::new_headless(&s).expect("m3 renderer");
        r.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
        let rgba = r.render_to_rgba8(32, 32, &cam).expect("m3 render");
        rgba[(16 * 32 + 16) * 4]
    };
    let unmasked = render_with_dirt_b(0);
    let masked = render_with_dirt_b(255);
    assert!(
        unmasked > 80 && masked <= 4,
        "M3: dirt.b=255 must mask out CarPaint1 clearcoat reflection (unmasked={unmasked}, masked={masked})"
    );
}

/// Stage 1B-3 M4 (`shader.wgsl:996-998`): Exterior `CarGlass` grazing alpha boost scales by
/// `mat_kf` (`tex0.a + 0.5 * fresnel * Kf`), so `Kf = 0.0` adds zero opacity boost.
#[test]
fn stage1b3_m4_car_glass_alpha_boost_scales_by_kf() {
    let mut s = SceneData::new();
    s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    s.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
    s.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
    let green_bg = s.push_texture(TextureAsset::solid_rgba("bg_green", [0, 255, 0, 255]));
    let glass_tex = s.push_texture(TextureAsset::solid_rgba("glass_20", [0, 0, 0, 51])); // alpha=0.20
    let (bv0, bi0) = push_facing_quad(&mut s, 6.0, 5.0, Vec3::NEG_Z, [0.0, 0.0]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        vertex_offset: bv0,
        first_index: bi0,
        index_count: 6,
        tex0: green_bg,
        emissive_boost: 1.0,
        ..DrawSurface::default()
    });
    // Grazing glass with Kf = 0.0 -> output alpha must stay ~0.20, leaving green bg at ~80% (~226 sRGB),
    // whereas pre-fix adds +0.5 * 1.0 = 0.70 alpha, crushing green bg to ~30% (~148 sRGB).
    let (gv0, gi0) = push_facing_quad(&mut s, 4.0, 4.0, Vec3::new(0.99, 0.0, -0.14), [0.0, 0.0]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Transparent,
        vertex_offset: gv0,
        first_index: gi0,
        index_count: 6,
        tex0: glass_tex,
        lit: true,
        specular_color: [0.0, 0.0, 0.0], // Kf = 0.0!
        car_shader_params: [0.2, 1.0, 1.0, 0.0],
        car_cook_torrance_bm: [0.0, 35.0],
        car_wear_flags: CAR_SHADER_CLASS_GLASS << CAR_SHADER_CLASS_SHIFT,
        ..DrawSurface::default()
    });
    let mut r = Renderer::new_headless(&s).expect("m4 renderer");
    r.set_shadows_enabled(false);
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let rgba = r.render_to_rgba8(32, 32, &cam).expect("m4 render");
    let g = rgba[(16 * 32 + 16) * 4 + 1];
    assert!(
        g >= 210,
        "M4: CarGlass with Kf=0 must not boost grazing alpha (expected green >= 210, got {g})"
    );
}

/// Stage 1B-3 M5 (`shader.wgsl:909-918`): `CarRim` must not attenuate specular by mud (`mud_w`).
#[test]
fn stage1b3_m5_car_rim_ignores_mud_attenuation() {
    let render_rim = |mud_amt: f32| -> u8 {
        let mut s = SceneData::new();
        s.atmosphere.sun_to_dir = Vec3::NEG_Z;
        s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
        s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
        let black_tex = s.push_texture(TextureAsset::solid_rgba("rim_blk", [0, 0, 0, 255]));
        let mud_tex = s.push_texture(TextureAsset::solid_rgba("mud_full", [255, 255, 255, 255]));
        let (v0, i0) = push_facing_quad(&mut s, 4.0, 3.0, Vec3::NEG_Z, [0.0, 0.0]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            vertex_offset: v0,
            first_index: i0,
            index_count: 6,
            tex0: black_tex,
            tex1: Some(mud_tex),
            lit: true,
            specular_color: [0.0, 0.0, 0.0],
            car_shader_params: [0.0, 1.0, 3.0, 1.0],
            car_cook_torrance_bm: [1.3, 35.0],
            car_wear_flags: (CAR_SHADER_CLASS_RIM_LIGHT << CAR_SHADER_CLASS_SHIFT) | CAR_WEAR_FLAG_MUD,
            ..DrawSurface::default()
        });
        let mut r = Renderer::new_headless(&s).expect("m5 renderer");
        r.set_shadows_enabled(false);
        r.set_car_wear(mud_amt, [0.4, 0.3, 0.2], [0.0; 4]);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
        let rgba = r.render_to_rgba8(32, 32, &cam).expect("m5 render");
        rgba[(16 * 32 + 16) * 4]
    };
    let clean = render_rim(0.0);
    let muddy = render_rim(1.0);
    assert!(
        clean > 80 && clean.abs_diff(muddy) <= 2,
        "M5: CarRim specular must not be attenuated by mud_w (clean={clean}, muddy={muddy})"
    );
}

/// Stage 1B-3 M5b (`shader.wgsl:909-918`): `CarRim` `Gloss` texture alpha (`CAR_WEAR_FLAG_GLOSS`)
/// masks Cook-Torrance specular (`CarRim.pso`: `mad r0, r1, t2.w, r0`).
#[test]
fn stage1b3_m5_car_rim_gloss_alpha_masks_specular() {
    let render_gloss = |gloss_a: u8| -> u8 {
        let mut s = SceneData::new();
        s.atmosphere.sun_to_dir = Vec3::NEG_Z;
        s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
        s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
        let black_tex = s.push_texture(TextureAsset::solid_rgba("rim_blk", [0, 0, 0, 255]));
        let gloss_tex = s.push_texture(TextureAsset::solid_rgba("rim_gloss", [255, 255, 255, gloss_a]));
        let (v0, i0) = push_facing_quad(&mut s, 4.0, 3.0, Vec3::NEG_Z, [0.0, 0.0]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Opaque,
            vertex_offset: v0,
            first_index: i0,
            index_count: 6,
            tex0: black_tex,
            tex1: Some(gloss_tex),
            lit: true,
            specular_color: [0.0, 0.0, 0.0],
            car_shader_params: [0.0, 1.0, 3.0, 1.0],
            car_cook_torrance_bm: [1.3, 35.0],
            car_wear_flags: (CAR_SHADER_CLASS_RIM_LIGHT << CAR_SHADER_CLASS_SHIFT) | CAR_WEAR_FLAG_GLOSS,
            ..DrawSurface::default()
        });
        let mut r = Renderer::new_headless(&s).expect("m5 gloss renderer");
        r.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
        let rgba = r.render_to_rgba8(32, 32, &cam).expect("m5 gloss render");
        rgba[(16 * 32 + 16) * 4]
    };
    let dark = render_gloss(0);
    let bright = render_gloss(255);
    assert!(
        dark <= 2 && bright > 80,
        "M5: CarRim Gloss alpha=0 must zero specular while alpha=255 keeps full specular (dark={dark}, bright={bright})"
    );
}

/// Stage 1B-3 M2b (`renderer.rs` `car_transparent_pipeline`): `cull_backface: true` culls
/// back-facing transparent car glass while `cull_backface: false` renders both sides.
#[test]
fn stage1b3_m2_car_transparent_backface_culling() {
    let render_backfacing = |cull_backface: bool| -> u8 {
        let mut s = SceneData::new();
        s.atmosphere.sky_horizon = [0.0, 0.0, 0.0];
        s.atmosphere.sky_zenith = [0.0, 0.0, 0.0];
        let red = s.push_texture(TextureAsset::solid_rgba("red_glass", [255, 0, 0, 200]));
        let (v0, _) = push_facing_quad(&mut s, 4.0, 3.0, Vec3::Z, [0.0, 0.0]);
        let i0 = s.indices.len() as u32;
        // Reversed (CCW) winding -> back-facing under FrontFace::Cw.
        s.indices.extend_from_slice(&[0, 2, 1, 0, 3, 2]);
        s.draws.push(DrawSurface {
            layer: RenderLayer::Transparent,
            vertex_offset: v0,
            first_index: i0,
            index_count: 6,
            tex0: red,
            emissive_boost: 1.0,
            cull_backface,
            ..DrawSurface::default()
        });
        let mut r = Renderer::new_headless(&s).expect("m2 cull renderer");
        r.set_shadows_enabled(false);
        let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
        let rgba = r.render_to_rgba8(32, 32, &cam).expect("m2 cull render");
        rgba[(16 * 32 + 16) * 4]
    };
    let unculled = render_backfacing(false);
    let culled = render_backfacing(true);
    assert!(
        unculled > 150 && culled <= 2,
        "M2: cull_backface=true must cull back-facing car glass (unculled={unculled}, culled={culled})"
    );
}

/// Stage 1B-3 M6 (`scene.rs:1508-1520` + `shader.wgsl:838-850`): preserve `Car_Ambient_Lighting` /
/// `Car_Diffuse_Lighting` without `[0.15, 2.2]` distortion and apply per-car Hoffman-Preetham
/// `c68` extinction + `c67` inscatter at distance under `scatter_mode == 1`.
#[test]
fn stage1b3_m6_car_lighting_and_per_car_hoffman_preetham_scattering() {
    let mut wp = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
    wp.car_ambient_lighting = 2.8;
    wp.car_diffuse_lighting = 2.5;
    wp.use_fog = false;
    let atmo = Atmosphere::from_weather_preset(&wp);
    assert!(
        (atmo.car_ambient_scale - 2.8).abs() < 1e-4 && (atmo.car_diffuse_scale - 2.5).abs() < 1e-4,
        "M6: Atmosphere::from_weather_preset must preserve Car_Ambient/Diffuse_Lighting without [0.15,2.2] clamp (got {}, {})",
        atmo.car_ambient_scale,
        atmo.car_diffuse_scale
    );

    // Per-car Hoffman-Preetham inscatter (c67) at 300 m under scatter_mode == 1 with UseFog=false:
    let mut s = SceneData::new();
    s.atmosphere.scatter_mode = 1;
    let mut sc = retail_unit_scatter(false);
    sc.brm_c61 = [0.002, 0.002, 0.002];
    sc.beta_dr_c59 = [0.001, 0.0015, 0.0025];
    sc.inscattering = 1.0;
    s.atmosphere.scattering = sc;
    s.atmosphere.ambient_color = [0.0, 0.0, 0.0];
    s.atmosphere.diffuse_color = [0.0, 0.0, 0.0];
    let black = s.push_texture(TextureAsset::solid_rgba("car_blk", [0, 0, 0, 255]));
    let (v0, i0) = push_facing_quad(&mut s, 300.0, 120.0, Vec3::NEG_Z, [0.0, 0.0]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        vertex_offset: v0,
        first_index: i0,
        index_count: 6,
        tex0: black,
        lit: true,
        specular_color: [0.0, 0.0, 0.0],
        car_shader_params: [0.0, 0.0, 1.0, 0.0],
        car_cook_torrance_bm: [0.0, 35.0],
        car_wear_flags: CAR_SHADER_CLASS_PAINT << CAR_SHADER_CLASS_SHIFT,
        ..DrawSurface::default()
    });
    let mut r = Renderer::new_headless(&s).expect("m6 renderer");
    r.set_shadows_enabled(false);
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 300.0), 60.0);
    let rgba = r.render_to_rgba8(32, 32, &cam).expect("m6 render");
    let b = rgba[(16 * 32 + 16) * 4 + 2];
    assert!(
        b >= 40,
        "M6: car at 300 m under retail scattering must receive per-car c67 inscatter (expected blue >= 40, got {b})"
    );
}

/// Stage 1B-3 L1 (`btb_loader.rs:442-463, 552, 742`): emit `BTB_Sky` materials (`is_sky = true`)
/// instead of discarding them, and preserve authored `LODIn`/`LODOut` on `t_*` terrain objects
/// matching `rbr_rx.dll!0x100205b0` / `0x100168a6`.
#[test]
fn stage1b3_l1_btb_sky_emitted_and_terrain_preserves_lod() {
    let tmp = std::env::temp_dir().join("rbr_stage1b3_l1_btb_test");
    let _ = std::fs::remove_dir_all(&tmp);
    let track_dir = tmp.join("RX_CONTENT/Tracks/TestBtbL1");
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
        "[MATERIALS]\n\
         [sky_mat]\neffectName=BTB_Sky\ntechniqueName=Default\ndiffuseTexture=sky.dds\n\
         [terr_mat]\neffectName=BTB_Diffuse\ntechniqueName=Default\ndiffuseTexture=terr.dds\n",
    )
    .unwrap();
    std::fs::write(
        track_dir.join("objectlist.ini"),
        "[OBJECTS]\ncount=2\n\
         [Object_0]\nfile=o_sky\nxform=o_sky\ncloneCount=1\nLODIn=0\nLODOut=10000\nVisible=1\nDrawInstanced=0\nShadowCaster=0\nCollisionModel=-1\n\
         [Object_1]\nfile=t_far\nxform=t_far\ncloneCount=1\nLODIn=100\nLODOut=500\nVisible=1\nDrawInstanced=0\nShadowCaster=0\nCollisionModel=-1\n",
    )
    .unwrap();

    fn build_x(mat_name: &str) -> Vec<u8> {
        fn push_name(buf: &mut Vec<u8>, s: &str) {
            buf.extend_from_slice(&1u16.to_le_bytes());
            buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
            buf.extend_from_slice(s.as_bytes());
        }
        fn push_str(buf: &mut Vec<u8>, s: &str) {
            buf.extend_from_slice(&2u16.to_le_bytes());
            buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
            buf.extend_from_slice(s.as_bytes());
        }
        fn push_ints(buf: &mut Vec<u8>, vals: &[u32]) {
            buf.extend_from_slice(&6u16.to_le_bytes());
            buf.extend_from_slice(&(vals.len() as u32).to_le_bytes());
            for &v in vals {
                buf.extend_from_slice(&v.to_le_bytes());
            }
        }
        fn push_floats(buf: &mut Vec<u8>, vals: &[f32]) {
            buf.extend_from_slice(&7u16.to_le_bytes());
            buf.extend_from_slice(&(vals.len() as u32).to_le_bytes());
            for &v in vals {
                buf.extend_from_slice(&v.to_le_bytes());
            }
        }
        let mut x_bin = Vec::new();
        x_bin.extend_from_slice(b"xof 0303bin 0032");
        push_name(&mut x_bin, "Mesh");
        x_bin.extend_from_slice(&10u16.to_le_bytes());
        push_ints(&mut x_bin, &[3]);
        push_floats(&mut x_bin, &[0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 1.0]);
        push_ints(&mut x_bin, &[1, 3, 0, 1, 2]);
        push_name(&mut x_bin, "MeshMaterialList");
        x_bin.extend_from_slice(&10u16.to_le_bytes());
        push_ints(&mut x_bin, &[1, 1, 0]);
        push_name(&mut x_bin, "Material");
        x_bin.extend_from_slice(&10u16.to_le_bytes());
        push_floats(&mut x_bin, &[1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        push_name(&mut x_bin, "TextureFilename");
        x_bin.extend_from_slice(&10u16.to_le_bytes());
        push_str(&mut x_bin, mat_name);
        x_bin.extend_from_slice(&11u16.to_le_bytes());
        x_bin.extend_from_slice(&11u16.to_le_bytes());
        x_bin.extend_from_slice(&11u16.to_le_bytes());
        x_bin.extend_from_slice(&11u16.to_le_bytes());
        x_bin
    }

    std::fs::write(objs_dir.join("o_sky.x"), build_x("sky_mat")).unwrap();
    std::fs::write(objs_dir.join("t_far.x"), build_x("terr_mat")).unwrap();
    let id_bytes: Vec<u8> = Mat4::IDENTITY
        .to_cols_array()
        .iter()
        .flat_map(|f| f.to_le_bytes())
        .collect();
    std::fs::write(objs_dir.join("o_sky.xform"), &id_bytes).unwrap();
    std::fs::write(objs_dir.join("t_far.xform"), &id_bytes).unwrap();

    let scene = load_btb_stage(&track_dir).expect("load synthetic L1 BTB");
    let _ = std::fs::remove_dir_all(&tmp);

    assert!(
        scene.draws.iter().any(|d| d.is_sky && d.layer == RenderLayer::Sky),
        "L1: BTB_Sky draw must be emitted with is_sky=true (pre-fix discards it)"
    );
    let terr = scene
        .draws
        .iter()
        .find(|d| !d.is_sky)
        .expect("t_far terrain draw");
    assert!(
        (terr.min_draw_dist - 100.0).abs() < 1e-3 && (terr.max_draw_dist - 500.0).abs() < 1e-3,
        "L1: t_far must preserve authored LODIn=100, LODOut=500 (pre-fix zeroes both), got min={} max={}",
        terr.min_draw_dist,
        terr.max_draw_dist
    );
}

/// Stage 1B-3 L5 (`shader.wgsl:228-232`): `eval_retail_scattering` must not substitute `vec3(2.0)`
/// when `Terrain_Reflectance == 0` (`HedgeHog3D.dll!0x1007a130`, shipped `[01m_crisp_clear]`).
#[test]
fn stage1b3_l5_retail_scattering_zero_terrain_reflectance_no_2x_fallback() {
    let mut s = SceneData::new();
    s.atmosphere.scatter_mode = 1;
    let mut sc = retail_unit_scatter(false);
    sc.terr_refl_c56 = [0.0, 0.0, 0.0];
    sc.inscattering = 0.0;
    s.atmosphere.scattering = sc;
    let white = s.push_texture(TextureAsset::solid_rgba("w", [255, 255, 255, 255]));
    let (v0, i0) = push_facing_quad(&mut s, 4.0, 4.0, Vec3::NEG_Z, [0.0, 0.0]);
    s.draws.push(DrawSurface {
        layer: RenderLayer::Opaque,
        lod: LodClass::Always,
        vertex_offset: v0,
        first_index: i0,
        index_count: 6,
        tex0: white,
        ..DrawSurface::default()
    });
    let mut r = Renderer::new_headless(&s).expect("l5 renderer");
    r.set_shadows_enabled(false);
    let cam = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0), 60.0);
    let rgba = r.render_to_rgba8(32, 32, &cam).expect("l5 render");
    let px = rgba[(16 * 32 + 16) * 4];
    assert!(
        px <= 2,
        "L5: Terrain_Reflectance=0 must yield 0 extinction (black), not 2x fallback (got {px})"
    );
}
