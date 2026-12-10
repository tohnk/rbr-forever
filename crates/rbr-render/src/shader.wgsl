// Provenance: hedgehog3d_dll:0x1007a130, hedgehog3d_dll:0x1002e9f0, hedgehog3d_dll:0x10029bf0, hedgehog3d_dll:0x1002f0c0, hedgehog3d_dll:0x1002f600, hedgehog3d_dll:0x100553b0, hedgehog3d_dll:0x10057080, hedgehog3d_dll:0x100671c0, hedgehog3d_dll:0x100706c0, hedgehog3d_dll:0x1007b3e0, hedgehog3d_dll:0x1007b930, hedgehog3d_dll:0x1007bc60, hedgehog3d_dll:0x1007d380, hedgehog3d_dll:0x1007df00, hedgehog3d_dll:0x10017f50, hedgehog3d_dll:0x100165d0, hedgehog3d_dll:0x10001230, rbr_rx_dll:0x100198b0, rbr_rx_dll:0x10019c70, rbr_rx_dll:0x10015600, rbr_rx_dll:0x10015890, rbr_rx_dll:0x1001d510, rbr_rx_dll:0x1001d7e0, rbrhud_dll:0x10366540, rbrhud_dll:0x103698e0

struct FrameUniform {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    cascade_view_proj: array<mat4x4<f32>, 3>,
    // x,y,z: cascade half-extents (m); w: cascade count (3.0)
    cascade_splits: vec4<f32>,
    eye_pos: vec4<f32>,
    sun_dir: vec4<f32>,
    ambient_color: vec4<f32>,
    diffuse_color: vec4<f32>,
    fog_color: vec4<f32>,
    fog_params: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    // x: shadow_enabled (0/1), y: inv_shadow_res (1/2048), z: stage_shadow_strength, w: normal_bias
    shadow_params: vec4<f32>,
    // x: wetness (0..1), y: specular_alpha, z: specular_glossiness, w: terrain_reflectance
    weather_params: vec4<f32>,
    // Dual dynamic car headlight spotlight cones (`RBRHUD.dll!0x103698e0`, RSF `RL*.pso` extension).
    // xyz: world bulb position, w: intensity (0..1, 0 when off or detached/smashed)
    headlight_pos_l: vec4<f32>,
    // xyz: world unit beam aim direction, w: beam range (m)
    headlight_dir_l: vec4<f32>,
    headlight_pos_r: vec4<f32>,
    headlight_dir_r: vec4<f32>,
    // rgb: warm rally headlamp beam color, w: cos(outer_cone_angle)
    headlight_color: vec4<f32>,
    // x: cos(inner_cone_angle), y: night_dusk_factor (0..1), z: wet_flare_strength, w: mirror_rtt_active
    headlight_params: vec4<f32>,
    // Progressive car mud tint & amount (`HedgeHog3D.dll!0x10001230`, `0x1007d3de`):
    // rgb: linear mud albedo tint, w: mud_amount (0.0..=0.9).
    car_wear_mud: vec4<f32>,
    // 3D window crack intensities (`HedgeHog3D.dll!0x10017f50`): x=front, y=rear, z=left, w=right (0..1).
    car_window_cracks: vec4<f32>,
    // Dynamic 128×128 HDR car environment cubemap (`HedgeHog3D.dll!0x10047c70..0x1006a2a0`):
    // x: enabled (1.0 when live cubemap is populated), y: max_mip (5.0), z: reflection intensity, w: elapsed time (s) for water scroll.
    env_params: vec4<f32>,
    // Model transforms: 0=world, 1=car body, 2..5=car wheels, 6..10=ghost, 11=e_steeringwheel,
    // 12..18=detachable panels, 19=camera-follow cloud dome, 20=e_wiper_l, 21=e_wiper_r,
    // 22=i_steeringwheel, 23=i_wiper_l, 24=i_wiper_r, 25..28=e_brakedisc_{lf,rf,lb,rb}
    models: array<mat4x4<f32>, 64>,
    // ---- Extended retail scattering & windscreen registers (strictly AFTER `models` for prefix ABI) ----
    // xyz: unit camera forward, w: scatter_mode (0=Legacy/Synthetic, 1=RetailClassicLbs, 2=BtbRx)
    cam_fwd: vec4<f32>,
    // xyz: c41 unit sun_dir (after SunOffset), w: Extinction
    scatter_sun_c41: vec4<f32>,
    // rgb: c55 solar transmittance, w: Sun_Intensity
    scatter_sun_c55: vec4<f32>,
    // rgb: c56 Terrain_Reflectance_RGB * Terrain_Reflectance, w: Inscattering
    scatter_terr_c56: vec4<f32>,
    // rgb: c59 beta_dR, w: Skybox_Scale
    scatter_beta_dr_c59: vec4<f32>,
    // rgb: c60 beta_dM, w: Cloud_Scale
    scatter_beta_dm_c60: vec4<f32>,
    // rgb: c61 brm = beta_R + beta_M, w: Superbowl_Scale
    scatter_brm_c61: vec4<f32>,
    // xyz: c63 Henyey-Greenstein [1-g^2, 1+g, 2*g], w: raw SkyboxSaturation
    scatter_hg_c63: vec4<f32>,
    // rgb: raw TrackSettings FogRGB, w: raw FogStart
    retail_fog_color: vec4<f32>,
    // x: raw FogEnd, y: SuperbowlFogStart, z: SuperbowlFogEnd, w: raw UseFog (0/1)
    retail_fog_params: vec4<f32>,
    // RSF RBRHUD CarGlassInternal.pso (`RBRHUD.dll!0x10362c6f`):
    // x: opacity (0..1), y: transparency_threshold (0..1), z: transparent_regions_only (0/1), w: is_internal_cam (0/1)
    windscreen_params: vec4<f32>,
    // Retail `CHH_CarObject::PushShadowSample` + `CHH_ShaderCarPaint::UploadConstants` (`HedgeHog3D.dll!0x10001510`, `0x1007b930`):
    // x: conditioned car ground shadow factor `s` (0..1, 1.0 sunlit), yzw: reserved.
    car_shadow_params: vec4<f32>,
};

struct ShadowCascadeUniform {
    light_view_proj: mat4x4<f32>,
    cascade_info: vec4<u32>,
};

struct DrawUniform {
    base_color: vec4<f32>,
    // x: second_tex_mode (0=none, 1=RLDoubleTexture, 2=BTB_VertLerp), y: alpha_cutout, z: alpha_ref, w: lit
    flags: vec4<f32>,
    // x: is_sky (0=normal, 1=superbowl sky, 2=rearview mirror, 3=cloud dome), y: shininess / SpecularPower,
    // z: transform_slot (0..28), w: btb_shader_mode (0..7)
    extra: vec4<f32>,
    // rgb: SpecularColor (BTB materials.ini) or car (Ka, Kd, Kf), w: emissive_boost (>= 0.0 for active `_lit` car light meshes)
    spec_color: vec4<f32>,
    // x: use_instance_matrix (1=slot-1 GpuInstance, 0=frame.models[slot]),
    // y: btb_up_normal (1=force world_n=(0,1,0)), z: btb_vertex_shade (1=bake sun+hemi shade into color.rgb),
    // w: car_wear_flags bitmask (bit0=mud, bit1=scrape, bit2=glass, bits3..5=win_slot, bit6=emmask, bit7=no_fog, bits8..10=shader_class, bit11=hemi)
    inst_flags: vec4<f32>,
    // Linear UV scroll rates (units/s) for `GeomBlocks` `RL*Anim.vso` (`HedgeHog3D.dll!0x10035013`): xy=uv0, zw=uv1
    uv_scroll_01: vec4<f32>,
    // xy: uv3 (specular) scroll rate (units/s), z: CookTorranceB (default 1.3), w: CookTorranceM (default 35.0)
    uv_scroll_spec: vec4<f32>,
    // Retail `CShaderCarBase` per-material constants `[FresnelMin, FresnelMax, FresnelPower, CookTorranceKs]`.
    car_shader_params: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> frame: FrameUniform;
@group(0) @binding(1)
var shadow_map: texture_depth_2d_array;
@group(0) @binding(2)
var shadow_sampler: sampler_comparison;
@group(0) @binding(3)
var<uniform> shadow_cascade: ShadowCascadeUniform;
@group(0) @binding(4)
var env_cube: texture_cube<f32>;
@group(0) @binding(5)
var env_sampler: sampler;

@group(1) @binding(0)
var tex0: texture_2d<f32>;
@group(1) @binding(1)
var tex1: texture_2d<f32>;
@group(1) @binding(2)
var tex2: texture_2d<f32>;
@group(1) @binding(3)
var tex3: texture_2d<f32>;
@group(1) @binding(4)
var tex_sampler: sampler;

@group(2) @binding(0)
var<uniform> draw: DrawUniform;

// ---- Directional Shadow Map Depth Pass ----

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv0: vec2<f32>,
    @location(4) uv1: vec2<f32>,
    @location(5) uv2: vec2<f32>,
    @location(6) uv3: vec2<f32>,
    @location(11) weights: vec2<f32>,
};

struct InstIn {
    @location(7) inst_col0: vec4<f32>,
    @location(8) inst_col1: vec4<f32>,
    @location(9) inst_col2: vec4<f32>,
    @location(10) inst_col3: vec4<f32>,
};

struct ShadowCutoutOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv0: vec2<f32>,
};

fn resolve_model_matrix(inst: InstIn) -> mat4x4<f32> {
    if (draw.inst_flags.x > 0.5) {
        return mat4x4<f32>(inst.inst_col0, inst.inst_col1, inst.inst_col2, inst.inst_col3);
    }
    let slot = min(u32(draw.extra.z + 0.5), 63u);
    return frame.models[slot];
}

// Retail `RLSingleTextureSway.vso` (`HedgeHog3D.dll!0x100671c0..0x100674c4`):
// `pos' = pos + (0.075 * amp * cos(freq * t_s + phase), 0.0, 0.0)`.
// Rigid vertices (`amp <= 0.0`) bypass `cos(...)` strictly so uninitialized exporter garbage never NaNs.
fn apply_foliage_sway(pos: vec3<f32>, uv2: vec2<f32>, uv3: vec2<f32>) -> vec3<f32> {
    let btb_mode = u32(draw.extra.w + 0.5);
    if (btb_mode != 7u) {
        return pos;
    }
    let amp = uv2.x;
    if (amp <= 0.0) {
        return pos;
    }
    let dx = 0.075 * amp * cos(uv2.y * frame.env_params.w + uv3.x);
    return vec3<f32>(pos.x + dx, pos.y, pos.z);
}

@vertex
fn vs_shadow(in: VsIn, inst: InstIn) -> @builtin(position) vec4<f32> {
    let model = resolve_model_matrix(inst);
    let local_p = apply_foliage_sway(in.position, in.uv2, in.uv3);
    let world_p = (model * vec4<f32>(local_p, 1.0)).xyz;
    return shadow_cascade.light_view_proj * vec4<f32>(world_p, 1.0);
}

@vertex
fn vs_shadow_cutout(in: VsIn, inst: InstIn) -> ShadowCutoutOut {
    let model = resolve_model_matrix(inst);
    let local_p = apply_foliage_sway(in.position, in.uv2, in.uv3);
    let world_p = (model * vec4<f32>(local_p, 1.0)).xyz;
    var out: ShadowCutoutOut;
    out.clip_pos = shadow_cascade.light_view_proj * vec4<f32>(world_p, 1.0);
    out.uv0 = in.uv0 + draw.uv_scroll_01.xy * frame.env_params.w;
    return out;
}

@fragment
fn fs_shadow_cutout(in: ShadowCutoutOut) {
    let a = textureSample(tex0, tex_sampler, in.uv0).a * draw.base_color.a;
    if (draw.flags.y > 0.5 && a < draw.flags.z) {
        discard;
    }
}

// ---- Retail Hoffman-Preetham Atmospheric Scattering (`HedgeHog3D.dll!0x1007a130..0x1007a487`) ----

struct RetailScatterResult {
    ext: vec3<f32>,
    inscatter: vec3<f32>,
};

// Evaluates exact D3D8 Hoffman-Preetham extinction & inscattering in gamma-encoded sRGB space
// with IEEE-754 NaN guards for `Greenstein_Value >= 1.0` (`517/672` sections) and `brm <= 0` (`7/672`).
// `v_to_cam`: unit vector pointing TOWARD the camera (`normalize(cam_pos - world_pos)`).
fn eval_retail_scattering(v_to_cam: vec3<f32>, view_z: f32, scale_c66x: f32) -> RetailScatterResult {
    let cos_theta = min(dot(v_to_cam, frame.scatter_sun_c41.xyz), 0.0);
    let phase1 = cos_theta * cos_theta + 1.0;
    let denom = frame.scatter_hg_c63.z * cos_theta + frame.scatter_hg_c63.y;
    let phase2 = select(
        frame.scatter_hg_c63.x * pow(max(denom, 1e-5), -1.5),
        0.0,
        abs(frame.scatter_hg_c63.x) < 1e-6 || denom <= 1e-5,
    );
    let s = max(view_z, 0.0) * max(scale_c66x, 0.0);
    let brm = frame.scatter_brm_c61.xyz;
    let ex = clamp(brm * s, vec3<f32>(-4.0), vec3<f32>(40.0));
    let fex = exp(-ex);
    let safe_brm = select(brm, vec3<f32>(1.0), abs(brm) < vec3<f32>(1e-10));
    let one_minus_fex_over_brm = select(
        (vec3<f32>(1.0) - fex) / safe_brm,
        vec3<f32>(s),
        abs(brm) < vec3<f32>(1e-10),
    );
    let sun_term = frame.scatter_sun_c55.rgb * frame.scatter_sun_c55.w;
    // Exact `HedgeHog3D.dll!0x1007a130` (`RLSingleTexture.vso`: `mul r3, r1, c56`):
    // no zero-reflectance fallback (preserves shipped `[01m_crisp_clear]` `Terrain_Reflectance = 0`).
    let eff_ext = fex * frame.scatter_terr_c56.rgb * (frame.scatter_sun_c41.w * sun_term);
    let inscatter = (frame.scatter_beta_dr_c59.rgb * phase1 + frame.scatter_beta_dm_c60.rgb * phase2)
        * one_minus_fex_over_brm
        * (frame.scatter_terr_c56.w * sun_term);
    var res: RetailScatterResult;
    res.ext = eff_ext;
    res.inscatter = inscatter;
    return res;
}

// Exact `rbr_rx.dll!0x100198b0` / `0x10019c70` / `RX_CONTENT/COMMON/FX/scattering.h:16-47`
// atmospheric scattering & linear fog evaluated in gamma-encoded sRGB space (`scatter_mode == 2u`).
fn eval_btb_rx_scattering(
    world_pos: vec3<f32>,
    sun_l: vec3<f32>,
    lit_rgb_linear: vec3<f32>,
    day_scale: f32,
    night: f32,
) -> vec3<f32> {
    let v_eye_vert = frame.eye_pos.xyz - world_pos;
    let dist = length(v_eye_vert);
    let eye_dir = select(vec3<f32>(0.0, 1.0, 0.0), v_eye_vert / dist, dist > 1e-5);
    let cos_theta = max(0.0, dot(sun_l, eye_dir));
    let phase1 = cos_theta * cos_theta + 1.0;

    let brm = frame.scatter_brm_c61.xyz;
    // `scattering.h:23-24`: `extinction = -vBetaRayleighMie * dist * (1/ln 2); extinction = exp(-extinction)`
    let ex_arg = clamp(brm * dist * 1.44269504, vec3<f32>(0.0), vec3<f32>(20.0));
    let ext_exp = exp(ex_arg);

    let denom = frame.scatter_hg_c63.z * cos_theta + frame.scatter_hg_c63.y;
    let phase2 = select(
        frame.scatter_hg_c63.x * pow(max(denom, 1e-5), -1.5),
        0.0,
        abs(frame.scatter_hg_c63.x) < 1e-6 || denom <= 1e-5,
    );
    // Exact `rbr_rx.dll!0x10019e53..0x10019ed0` (`D4-11`): `CScattering::Apply` computes
    // `vOneOverBetaRM = 1.0 / vBetaRayleigh` (not `1.0 / vBetaRayleighMie`), recovered cleanly
    // from `beta_dr_c59 = beta_r * (3 / (16 * pi))` (`3 / (16 * pi) = 0.059683104`) without
    // changing the frame uniform layout.
    let beta_r = frame.scatter_beta_dr_c59.rgb / 0.059683104;
    let safe_br = select(beta_r, vec3<f32>(1.0), abs(beta_r) < vec3<f32>(1e-10));
    let sun_term = frame.scatter_sun_c55.rgb * frame.scatter_sun_c55.w;
    // `scattering.h:33-38, 45`: `temp = 1 - ext_exp` -> `-inscatter = (mie+rayleigh)*(ext_exp-1)/beta_r * insc_mult * sun`
    let neg_inscatter = select(
        (frame.scatter_beta_dr_c59.rgb * phase1 + frame.scatter_beta_dm_c60.rgb * phase2)
            * ((ext_exp - vec3<f32>(1.0)) / safe_br)
            * (frame.scatter_terr_c56.w * sun_term),
        vec3<f32>(0.0),
        abs(beta_r) < vec3<f32>(1e-10),
    );
    let ext_sat = clamp(ext_exp * sun_term, vec3<f32>(0.0), vec3<f32>(1.0));

    let fog_start = frame.retail_fog_color.w;
    let fog_end2 = frame.retail_fog_params.x * 2.0;
    let fog = clamp((fog_end2 - dist) / max(fog_end2 - fog_start, 1.0), 0.0, 1.0);
    let fog_day_srgb = frame.retail_fog_color.rgb * pow(day_scale, 1.0 / 2.2);
    let fog_col_srgb = mix(fog_day_srgb, vec3<f32>(0.06, 0.07, 0.11), smoothstep(0.0, 1.0, night));

    var res_srgb = pow(max(lit_rgb_linear, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
    res_srgb = mix(fog_col_srgb, res_srgb, fog);
    res_srgb *= ext_sat;
    res_srgb += clamp(neg_inscatter * pow(day_scale, 1.0 / 2.2), vec3<f32>(0.0), vec3<f32>(0.25));
    res_srgb = clamp(res_srgb, vec3<f32>(0.0), vec3<f32>(1.0));
    return pow(res_srgb, vec3<f32>(2.2));
}

// ---- Procedural Sky Pass (fullscreen triangle) ----

struct SkyOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_sky(@builtin(vertex_index) vid: u32) -> SkyOut {
    var pos = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 3.0, -1.0),
        vec2<f32>(-1.0,  3.0),
    );
    var out: SkyOut;
    let p = pos[vid];
    out.clip_pos = vec4<f32>(p, 0.0, 1.0);
    out.ndc = p;
    return out;
}

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

fn finish_ldr_output(rgb_in: vec3<f32>, alpha: f32) -> vec4<f32> {
    var rgb = clamp(rgb_in, vec3<f32>(0.0), vec3<f32>(1.0));
    // `frame.sun_dir.w > 0.5` signals a non-sRGB LDR target (`Rgba8Unorm`/`Bgra8Unorm`),
    // where software sRGB encoding replaces hardware sRGB conversion (`Audit C M9b`).
    if (frame.sun_dir.w > 0.5) {
        rgb = vec3<f32>(
            linear_to_srgb_1d(rgb.r),
            linear_to_srgb_1d(rgb.g),
            linear_to_srgb_1d(rgb.b),
        );
    }
    return vec4<f32>(rgb, alpha);
}

@fragment
fn fs_sky(in: SkyOut) -> @location(0) vec4<f32> {
    // Reconstruct world-space view ray from reversed-Z NDC (z=0.9 near -> z=0.1 far).
    let near_w = frame.inv_view_proj * vec4<f32>(in.ndc, 0.9, 1.0);
    let far_w = frame.inv_view_proj * vec4<f32>(in.ndc, 0.1, 1.0);
    let dir = normalize((far_w.xyz / far_w.w) - (near_w.xyz / near_w.w));
    let night = clamp(frame.headlight_params.y, 0.0, 1.0);

    // Retail `CHH_KSkyBox` / `SkyDome.vso` (`HedgeHog3D.dll!0x1002e9f0`): pure Hoffman-Preetham
    // inscattering on `R = 100.0` sphere mixed with `FogRGB` by `clamp(SkyboxSaturation, 0, 1)` when `UseFog`.
    if (frame.cam_fwd.w >= 0.5) {
        let cf_len2 = dot(frame.cam_fwd.xyz, frame.cam_fwd.xyz);
        let cf = select(vec3<f32>(0.0, 0.0, 1.0), frame.cam_fwd.xyz * inverseSqrt(cf_len2), cf_len2 > 1e-8);
        let view_z = 100.0 * max(dot(dir, cf), 0.0);
        let sc = eval_retail_scattering(-dir, view_z, frame.scatter_beta_dr_c59.w);
        var sky_srgb = clamp(sc.inscatter, vec3<f32>(0.0), vec3<f32>(1.0));
        if (frame.retail_fog_params.w > 0.5) {
            let sky_sat = clamp(frame.scatter_hg_c63.w, 0.0, 1.0);
            sky_srgb = mix(frame.retail_fog_color.rgb, sky_srgb, sky_sat);
        }
        var col = pow(clamp(sky_srgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
        if (night > 0.001) {
            let elev = clamp(dir.y, 0.0, 1.0);
            let t = pow(elev, 0.55);
            let dusk_bell = clamp(sin(night * 3.14159265), 0.0, 1.0);
            let night_sky = mix(vec3<f32>(0.007, 0.010, 0.019), vec3<f32>(0.0018, 0.0028, 0.0075), t);
            col = mix(col, night_sky, smoothstep(0.0, 1.0, night))
                + vec3<f32>(0.11, 0.045, 0.015) * dusk_bell * (1.0 - t);
        }
        return finish_ldr_output(col, 1.0);
    }

    let elev = clamp(dir.y, 0.0, 1.0);
    let t = pow(elev, 0.55);
    let dusk_bell = clamp(sin(night * 3.14159265), 0.0, 1.0);
    let horiz_day = pow(frame.sky_horizon.rgb, vec3<f32>(2.2));
    let zenith_day = pow(frame.sky_zenith.rgb, vec3<f32>(2.2));
    let horiz = mix(horiz_day, vec3<f32>(0.007, 0.010, 0.019), smoothstep(0.0, 1.0, night))
        + vec3<f32>(0.11, 0.045, 0.015) * dusk_bell * (1.0 - t);
    let zenith = mix(zenith_day, vec3<f32>(0.0018, 0.0028, 0.0075), smoothstep(0.0, 1.0, night));
    var col = mix(horiz, zenith, t);

    // Subtle warm sun halo + crisp disc attenuated under overcast/rain/fog/night cover.
    let sun = normalize(frame.sun_dir.xyz);
    let sun_dot = max(dot(dir, sun), 0.0);
    let sun_vis = max(1.0 - frame.fog_params.z * 0.88, 0.06)
        * clamp(frame.fog_params.w, 0.25, 1.35)
        * (1.0 - smoothstep(0.15, 0.70, night));
    col += vec3<f32>(1.0, 0.92, 0.78) * sun_vis * (pow(sun_dot, 24.0) * 0.25 + pow(sun_dot, 512.0) * 1.4);

    return finish_ldr_output(col, 1.0);
}

// ---- Main Stage & Car Geometry Pass ----

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv0: vec2<f32>,
    @location(4) uv1: vec2<f32>,
    @location(5) uv2: vec2<f32>,
    @location(6) uv3: vec2<f32>,
    @location(7) weights: vec2<f32>,
};

@vertex
fn vs_main(in: VsIn, inst: InstIn) -> VsOut {
    let model = resolve_model_matrix(inst);
    let local_p = apply_foliage_sway(in.position, in.uv2, in.uv3);
    let world_p = (model * vec4<f32>(local_p, 1.0)).xyz;
    // Transform normals by `sign(det(M)) * cof(M) = |det(M)| * M^{-T}` so reflected (`det < 0`,
    // e.g. `PORSCHE911_SCRS_GrpB.sgc` wipers or mirrored BTB instances) and non-uniformly scaled
    // slots keep accurate outward normals without NaN on zeroed hidden slots.
    let m0 = model[0].xyz;
    let m1 = model[1].xyz;
    let m2 = model[2].xyz;
    let c0 = cross(m1, m2);
    let c1 = cross(m2, m0);
    let c2 = cross(m0, m1);
    let det = dot(m0, c0);
    let cof = mat3x3<f32>(c0, c1, c2);
    let n_raw = (cof * in.normal) * select(1.0, -1.0, det < 0.0);
    let n_len2 = dot(n_raw, n_raw);
    var world_n = select(vec3<f32>(0.0, 1.0, 0.0), n_raw * inverseSqrt(n_len2), n_len2 > 1e-12);
    if (draw.inst_flags.y > 0.5) {
        world_n = vec3<f32>(0.0, 1.0, 0.0);
    }

    var v_color = in.color;
    if (draw.inst_flags.z > 0.5) {
        let sun_l = normalize(frame.sun_dir.xyz);
        let ndl = max(dot(world_n, sun_l), 0.0);
        if (frame.cam_fwd.w > 1.5) {
            // Exact `BTB_Diffuse*.fx` per-material ambient + sun (`rbr_rx.dll!0x10015890`, `D4-9`):
            // no premature `<= 1.0` saturate (`scattering.h:46` saturates at the end).
            let btb_shade = max(draw.spec_color.rgb + vec3<f32>(ndl), vec3<f32>(0.0));
            v_color = vec4<f32>(btb_shade, in.color.a);
        } else {
            let hemi = world_n.y * 0.5 + 0.5;
            let shade = clamp(0.42 + 0.42 * ndl + 0.20 * hemi, 0.32, 1.0);
            v_color = vec4<f32>(shade, shade, shade, in.color.a);
        }
    }

    let anim_t = frame.env_params.w;
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(world_p, 1.0);
    out.world_pos = world_p;
    out.world_normal = world_n;
    out.color = v_color;
    out.uv0 = in.uv0 + draw.uv_scroll_01.xy * anim_t;
    out.uv1 = in.uv1 + draw.uv_scroll_01.zw * anim_t;
    out.uv2 = in.uv2;
    out.uv3 = in.uv3 + draw.uv_scroll_spec.xy * anim_t;
    out.weights = in.weights;
    return out;
}

// Single-cascade 3x3 hardware-PCF sample via `textureSampleCompareLevel` (explicit mip 0,
// valid in non-uniform control flow). Returns `vec2(pcf_visibility, coverage_weight)`.
fn sample_cascade_pcf(
    world_pos: vec3<f32>,
    world_n: vec3<f32>,
    sun_dir: vec3<f32>,
    cascade_idx: i32,
    bias_scale: f32,
) -> vec2<f32> {
    // Match `renderer.rs` lifted `shadow_sun_dir` so CSM normal/sun bias aligns with the actual
    // shadow-caster direction on low-elevation Arctic winter stages (`sun_dir.y < 0.25`).
    let shadow_dir = select(
        sun_dir,
        normalize(vec3<f32>(sun_dir.x, 0.45, sun_dir.z)),
        sun_dir.y < 0.25,
    );
    let ndl = max(dot(world_n, shadow_dir), 0.0);
    let bias = frame.shadow_params.w * bias_scale * (1.0 - 0.5 * ndl);
    let biased_p = world_pos + world_n * bias + shadow_dir * (0.025 * bias_scale);
    let light_clip = frame.cascade_view_proj[cascade_idx] * vec4<f32>(biased_p, 1.0);
    let ndc = light_clip.xyz / max(light_clip.w, 1e-5);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    let in_xy = step(0.002, uv.x) * step(uv.x, 0.998) * step(0.002, uv.y) * step(uv.y, 0.998);
    let in_z = step(0.0005, ndc.z) * step(ndc.z, 0.9995);
    if (in_xy * in_z < 0.5) {
        return vec2<f32>(1.0, 0.0);
    }

    let texel = frame.shadow_params.y;
    let z_ref = clamp(ndc.z - 0.00035 * bias_scale, 0.0, 1.0);
    let uv_c = clamp(uv, vec2<f32>(0.001), vec2<f32>(0.999));

    var sum = 0.0;
    for (var dy: i32 = -1; dy <= 1; dy = dy + 1) {
        for (var dx: i32 = -1; dx <= 1; dx = dx + 1) {
            let off = vec2<f32>(f32(dx), f32(dy)) * texel;
            sum += textureSampleCompareLevel(
                shadow_map,
                shadow_sampler,
                uv_c + off,
                cascade_idx,
                z_ref,
            );
        }
    }
    let pcf = sum * (1.0 / 9.0);
    let edge = max(abs(uv.x - 0.5), abs(uv.y - 0.5));
    let fade = 1.0 - smoothstep(0.41, 0.495, edge);
    return vec2<f32>(pcf, fade);
}

// 3-cascade directional CSM shadow map lookup with smooth cascade-border cross-fading.
// In `ShadowMode::RetailClassic` (`cascade_splits.w < 1.5`), samples ONLY cascade 0 (car-only).
fn sample_shadow_pcf(world_pos: vec3<f32>, world_n: vec3<f32>, sun_dir: vec3<f32>) -> f32 {
    if (frame.shadow_params.x < 0.5) {
        return 1.0;
    }
    // Cascade 0: near crisp car/road shadows (~20 m half-extent, ~2 cm/texel).
    let c0 = sample_cascade_pcf(world_pos, world_n, sun_dir, 0, 1.0);
    if (frame.cascade_splits.w < 1.5) {
        return mix(1.0, c0.x, c0.y);
    }
    if (c0.y > 0.99) {
        return c0.x;
    }
    // Cascade 1: mid-range roadside trees/buildings/road ahead (~80 m half-extent).
    let c1 = sample_cascade_pcf(world_pos, world_n, sun_dir, 1, 2.8);
    if (c0.y > 0.001) {
        return mix(mix(1.0, c1.x, c1.y), c0.x, c0.y);
    }
    if (c1.y > 0.99) {
        return c1.x;
    }
    // Cascade 2: far forest canopy and hills (~240 m half-extent) with smooth outer fade.
    let c2 = sample_cascade_pcf(world_pos, world_n, sun_dir, 2, 6.2);
    let far_vis = mix(1.0, c2.x, c2.y);
    if (c1.y > 0.001) {
        return mix(far_vis, c1.x, c1.y);
    }
    return far_vis;
}

// Cotangent-frame tangent-space normal perturbation (`BTB_DiffuseBump.fx` / `BTB_DiffuseBumpSpecular.fx`).
fn perturb_normal_tbn(
    n_geom: vec3<f32>,
    dp1: vec3<f32>,
    dp2: vec3<f32>,
    duv1: vec2<f32>,
    duv2: vec2<f32>,
    map_rgb: vec3<f32>,
) -> vec3<f32> {
    let dp2perp = cross(dp2, n_geom);
    let dp1perp = cross(n_geom, dp1);
    let t_raw = dp2perp * duv1.x + dp1perp * duv2.x;
    let b_raw = dp2perp * duv1.y + dp1perp * duv2.y;
    let max_len2 = max(dot(t_raw, t_raw), dot(b_raw, b_raw));
    if (max_len2 < 1e-8) {
        return n_geom;
    }
    let inv_max = inverseSqrt(max_len2);
    let t = t_raw * inv_max;
    let b = b_raw * inv_max;
    // BTB normal maps are uploaded in linear UNORM space (`BTB_DiffuseBump*.fx`, `RR-5`):
    // remap xy to [-1, 1] and preserve z directly in [0, 1].
    let ts_n = normalize(vec3<f32>(map_rgb.xy * 2.0 - vec2<f32>(1.0), max(map_rgb.z, 0.05)));
    return normalize(t * ts_n.x + b * ts_n.y + n_geom * ts_n.z);
}

// Procedural sky-hemisphere + horizon treeline + ground-bounce + sun-lobe environment reflection
// for metallic car paint, chrome, and glass (`HedgeHog3D.dll` clearcoat / cubemap reflection).
fn sample_env_reflection(
    refl_dir: vec3<f32>,
    sun_l: vec3<f32>,
    sky_horiz_lin: vec3<f32>,
    sky_zenith_lin: vec3<f32>,
    shadow_vis: f32,
    night: f32,
) -> vec3<f32> {
    let ry = refl_dir.y;
    let day_scale = pow(clamp(1.0 - 0.84 * night, 0.12, 1.0), 2.2);
    // Upper sky gradient (desaturated to avoid blue cast on clear days).
    let upper_raw = mix(sky_horiz_lin, sky_zenith_lin, pow(clamp(ry, 0.0, 1.0), 0.65));
    let upper_luma = dot(upper_raw, vec3<f32>(0.299, 0.587, 0.114));
    let upper = mix(vec3<f32>(upper_luma), upper_raw, 0.36) * day_scale;

    // Subtle treeline / hillside band right at the horizon so curved fenders read like clearcoat.
    let horizon_band = exp(-abs(ry - 0.04) * 14.0);
    let tree_col = vec3<f32>(0.11, 0.125, 0.105) * day_scale;

    // Lower hemisphere warm road / gravel bounce.
    let ground_col = vec3<f32>(0.10, 0.095, 0.088) * day_scale;
    var env_col = mix(ground_col, upper, smoothstep(-0.14, 0.12, ry));
    env_col = mix(env_col, tree_col, horizon_band * 0.42);

    // Crisp sun specular reflection disc attenuated by cloud cover, shadow, and night.
    let sun_dot = max(dot(refl_dir, sun_l), 0.0);
    let sun_vis = max(1.0 - frame.fog_params.z * 0.85, 0.08) * (1.0 - smoothstep(0.15, 0.70, night)) * shadow_vis;
    env_col += vec3<f32>(1.0, 0.96, 0.88) * sun_vis * (pow(sun_dot, 36.0) * 0.32 + pow(sun_dot, 256.0) * 1.15);
    return env_col;
}

// Evaluates a single car headlamp spotlight cone onto world geometry (`RBRHUD.dll!0x103698e0`).
fn eval_one_headlight(
    light_pos: vec3<f32>,
    intensity: f32,
    light_dir: vec3<f32>,
    range: f32,
    world_pos: vec3<f32>,
    world_n: vec3<f32>,
    v: vec3<f32>,
    surface: vec3<f32>,
    wetness: f32,
) -> vec3<f32> {
    if (intensity <= 0.001 || range <= 0.5) {
        return vec3<f32>(0.0);
    }
    let to_frag = world_pos - light_pos;
    let dist_sq = dot(to_frag, to_frag);
    // Skip very close self-fragments (< 0.38 m from bulb) and beyond beam range.
    if (dist_sq < 0.144 || dist_sq > range * range) {
        return vec3<f32>(0.0);
    }
    let dist = sqrt(dist_sq);
    let frag_from_light = to_frag / dist;
    let l_dir = -frag_from_light;

    let spot_cos = dot(frag_from_light, normalize(light_dir));
    let outer_cos = frame.headlight_color.w;
    let inner_cos = frame.headlight_params.x;
    // Focused high-intensity rally core + subtle peripheral reflector spill.
    let core_cone = smoothstep(outer_cos, inner_cos, spot_cos);
    let spill_cone = smoothstep(max(outer_cos - 0.11, 0.65), outer_cos, spot_cos) * 0.055;
    let cone = core_cone + spill_cone;
    if (cone <= 0.001) {
        return vec3<f32>(0.0);
    }

    let range_fade = 1.0 - smoothstep(range * 0.52, range, dist);
    let atten = range_fade / (1.0 + 0.016 * dist + 0.0018 * dist_sq);
    // Wrap diffuse slightly so low-angle gravel road & roadside trees catch rich beam illumination.
    let ndl = clamp(dot(world_n, l_dir) * 0.85 + 0.15, 0.0, 1.0);
    let beam_col = pow(max(frame.headlight_color.rgb, vec3<f32>(0.0)), vec3<f32>(2.2))
        * (intensity * cone * atten);

    // Forward specular glint on wet asphalt/gravel road ahead (`RBRHUD.dll!0x103698e0` spotlight beam).
    let hl_h_raw = l_dir + v;
    let hl_h = select(world_n, normalize(hl_h_raw), dot(hl_h_raw, hl_h_raw) > 1e-8);
    let hl_spec_pow = mix(20.0, 68.0, wetness);
    let hl_spec = pow(clamp(dot(world_n, hl_h), 0.0, 1.0), hl_spec_pow)
        * (0.08 + wetness * 0.55)
        * smoothstep(0.65, 0.96, world_n.y);

    return (surface * (ndl * 2.35) + vec3<f32>(hl_spec)) * beam_col;
}

fn evaluate_headlights(
    world_pos: vec3<f32>,
    world_n: vec3<f32>,
    v: vec3<f32>,
    surface: vec3<f32>,
    wetness: f32,
) -> vec3<f32> {
    let hl_l = eval_one_headlight(
        frame.headlight_pos_l.xyz,
        frame.headlight_pos_l.w,
        frame.headlight_dir_l.xyz,
        frame.headlight_dir_l.w,
        world_pos,
        world_n,
        v,
        surface,
        wetness,
    );
    let hl_r = eval_one_headlight(
        frame.headlight_pos_r.xyz,
        frame.headlight_pos_r.w,
        frame.headlight_dir_r.xyz,
        frame.headlight_dir_r.w,
        world_pos,
        world_n,
        v,
        surface,
        wetness,
    );
    return hl_l + hl_r;
}

// Shared linear HDR surface lighting, shadows, wetness, headlights, and fog — strictly free of
// `discard` so `fs_main_opaque` retains Early-Z / Apple TBDR HSR while `fs_main_cutout` evaluates
// 27-tap CSM shadows strictly AFTER alpha-cutout `discard` (`textureSampleCompareLevel` is valid
// in non-uniform control flow).
fn shade_surface(
    in: VsOut,
    is_front: bool,
    s0: vec4<f32>,
    s2: vec4<f32>,
    s3: vec4<f32>,
    surface_in: vec3<f32>,
    alpha_in: f32,
    dpx: vec3<f32>,
    dpy: vec3<f32>,
    duvx: vec2<f32>,
    duvy: vec2<f32>,
    wear_flags: u32,
    wear_mud_a: f32,
    wear_mud_b: f32,
    wear_gloss_a: f32,
    wear_scrape: vec4<f32>,
    wear_glass: vec4<f32>,
) -> vec4<f32> {
    // Retail `CHH_KClouds` camera-following cloud dome (`draw.extra.x > 2.5`, `HedgeHog3D.dll!0x10029bf0`):
    // evaluates Hoffman-Preetham `Clouds*.vso` in D3D8 sRGB space with `Cloud_Scale`, `UseFog` +
    // `SkyboxSaturation` fog blend, and horizon-fade `vcol.a * tex0.a` alpha.
    if (draw.extra.x > 2.5) {
        let to_eye_c = frame.eye_pos.xyz - in.world_pos;
        let v_c = select(vec3<f32>(0.0, -1.0, 0.0), normalize(to_eye_c), dot(to_eye_c, to_eye_c) > 1e-10);
        let cf_len2 = dot(frame.cam_fwd.xyz, frame.cam_fwd.xyz);
        let cf = select(vec3<f32>(0.0, 0.0, 1.0), frame.cam_fwd.xyz * inverseSqrt(cf_len2), cf_len2 > 1e-8);
        let view_z_c = max(dot(in.world_pos - frame.eye_pos.xyz, cf), 0.0);
        let sc_c = eval_retail_scattering(v_c, view_z_c, frame.scatter_beta_dm_c60.w);
        let o_d0_c = clamp(in.color.rgb * sc_c.ext, vec3<f32>(0.0), vec3<f32>(1.0));
        let o_d1_c = clamp(sc_c.inscatter, vec3<f32>(0.0), vec3<f32>(1.0));
        let tex_srgb_c = pow(max(surface_in, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
        var cloud_srgb = clamp(o_d0_c * tex_srgb_c + o_d1_c, vec3<f32>(0.0), vec3<f32>(1.0));
        if (frame.retail_fog_params.w > 0.5) {
            let sky_sat = clamp(frame.scatter_hg_c63.w, 0.0, 1.0);
            cloud_srgb = mix(frame.retail_fog_color.rgb, cloud_srgb, sky_sat);
        }
        let night_c = clamp(frame.headlight_params.y, 0.0, 1.0);
        var cloud_lin = pow(clamp(cloud_srgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
        if (night_c > 0.001) {
            let day_scale_c = pow(clamp(1.0 - 0.86 * night_c, 0.12, 1.0), 2.2);
            cloud_lin = mix(cloud_lin * day_scale_c, vec3<f32>(0.006, 0.008, 0.014), smoothstep(0.35, 1.0, night_c) * 0.65);
        }
        let cloud_alpha = clamp(in.color.a * alpha_in, 0.0, 1.0);
        return finish_ldr_output(cloud_lin, cloud_alpha);
    }

    // 3D physical rearview mirror glass (`draw.extra.x > 1.5`): when the live mirror RTT pass is
    // active (`frame.headlight_params.w > 0.5`), pass direct LDR RTT colour through with a subtle
    // cool anti-glare tint (already sRGB-encoded when `color_format` is non-sRGB). When mirror
    // RTT is disabled, output a night-adapted dark neutral glass surface rather than exposing an
    // unshaded daylight interior-atlas texture.
    if (draw.extra.x > 1.5) {
        if (frame.headlight_params.w > 0.5) {
            let tinted = s0.rgb * vec3<f32>(0.94, 0.97, 1.0);
            return vec4<f32>(tinted, 1.0);
        }
        let night_m = clamp(frame.headlight_params.y, 0.0, 1.0);
        let day_scale_m = pow(clamp(1.0 - 0.84 * night_m, 0.12, 1.0), 2.2);
        return finish_ldr_output(vec3<f32>(0.05, 0.06, 0.08) * day_scale_m, 1.0);
    }

    let n_len2 = dot(in.world_normal, in.world_normal);
    let n_geom = select(
        vec3<f32>(0.0, 1.0, 0.0),
        in.world_normal * inverseSqrt(n_len2),
        n_len2 > 1e-12,
    );
    let sun_l = normalize(frame.sun_dir.xyz);
    var shadow_vis = 1.0;
    if (draw.extra.x < 0.5 && (draw.flags.w > 0.5 || draw.spec_color.w <= 0.0)) {
        shadow_vis = sample_shadow_pcf(in.world_pos, n_geom, sun_l);
    }

    var surface = surface_in;
    var alpha = alpha_in;
    let btb_mode = u32(draw.extra.w + 0.5);
    let scatter_mode = u32(frame.cam_fwd.w + 0.5);
    var retail_fog_applied = false;
    if (btb_mode == 4u) {
        // BTB_DiffuseMultiplyAdd.fx / BTB_DiffuseMultiplyAddVertLerp.fx (`D4-5`):
        // evaluate `color *= multiplierTexture; color += additiveTexture` in gamma-encoded sRGB.
        let s_srgb = pow(max(surface, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
        let m_srgb = pow(max(s2.rgb, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
        let a_srgb = pow(max(s3.rgb, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
        surface = pow(max(s_srgb * m_srgb + a_srgb, vec3<f32>(0.0)), vec3<f32>(2.2));
    }

    let to_eye = frame.eye_pos.xyz - in.world_pos;
    let v = select(n_geom, normalize(to_eye), dot(to_eye, to_eye) > 1e-10);
    let h_raw = sun_l + v;
    let h = select(n_geom, normalize(h_raw), dot(h_raw, h_raw) > 1e-8);
    let cf_len2 = dot(frame.cam_fwd.xyz, frame.cam_fwd.xyz);
    let cam_fwd_n = select(vec3<f32>(0.0, 0.0, 1.0), frame.cam_fwd.xyz * inverseSqrt(cf_len2), cf_len2 > 1e-8);
    let view_z = max(dot(in.world_pos - frame.eye_pos.xyz, cam_fwd_n), 0.0);
    let wetness = clamp(frame.weather_params.x, 0.0, 1.0);
    let spec_alpha_raw = clamp(frame.weather_params.y, 0.0, 1.0);
    let spec_alpha_wet = clamp(frame.weather_params.y, 0.05, 0.85);
    let spec_gloss_raw = clamp(frame.weather_params.z, 0.5, 20.0);
    let spec_gloss_wet = select(
        clamp(frame.weather_params.z * 16.0, 44.0, 128.0),
        clamp(frame.weather_params.z, 40.0, 128.0),
        frame.weather_params.z >= 25.0,
    );
    let terr_refl = clamp(frame.weather_params.w, 0.0, 0.40);
    let night = clamp(frame.headlight_params.y, 0.0, 1.0);
    // Perceptually linear dusk/night darkening curve in linear RGB space:
    // day (0.0) -> 1.00, dusk (0.62) -> 0.19 linear (~47% sRGB), night (0.94) -> 0.026 linear (~19% sRGB).
    let day_scale = pow(clamp(1.0 - 0.86 * night, 0.12, 1.0), 2.2);
    let sky_horiz_lin = pow(frame.sky_horizon.rgb, vec3<f32>(2.2));
    let sky_zenith_lin = pow(frame.sky_zenith.rgb, vec3<f32>(2.2));
    let sky_horiz_luma = dot(sky_horiz_lin, vec3<f32>(0.299, 0.587, 0.114));
    // Muted canopy-damped sky reflection environment so wet roads/cars never wash out white or blue.
    let wet_env_lin = mix(vec3<f32>(sky_horiz_luma), sky_horiz_lin, 0.22) * (0.34 * day_scale);
    let sun_vis_wet = shadow_vis * max(1.0 - frame.fog_params.z * 0.75, 0.14) * day_scale;
    var lit_rgb: vec3<f32>;

    let slot_idx = u32(draw.extra.z + 0.5);
    if (slot_idx >= 6u && slot_idx <= 10u) {
        // Retail `CShaderGhostCar::SetObject` (`HedgeHog3D.dll!0x1007f000`, `RR-14`):
        // flat `Cars/GhostCarSettings.ini` Ambient tint + `alpha = min(dist^2 / FadeDistance, MaxOpacity)`.
        let ghost_origin = frame.models[6][3].xyz;
        let ghost_delta = ghost_origin - frame.eye_pos.xyz;
        let ghost_dist_sq = dot(ghost_delta, ghost_delta);
        let fade_dist = max(draw.spec_color.r, 1.0);
        let max_opacity = clamp(draw.base_color.a, 0.0, 1.0);
        alpha = min(ghost_dist_sq / fade_dist, max_opacity);
        lit_rgb = pow(clamp(draw.base_color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2))
            * max(day_scale, 0.18);
    } else if (draw.flags.w > 0.5) {
        // Lit car / character / dynamic prop surface (`HedgeHog3D.dll!0x1007b930..0x1007e3d0` + RSF `RBRHUD`):
        // authoritative `FaceBlock*_Shader` class routing (bits 8..=10) + bit 11 hemisphere ambient flag.
        let shader_class = (wear_flags >> 8u) & 7u;
        let use_hemi_flag = (wear_flags & 2048u) != 0u;
        let mud_w = select(
            0.0,
            clamp(wear_mud_a * frame.car_wear_mud.w, 0.0, 1.0),
            (wear_flags & 1u) != 0u,
        );
        let lit_surface = mix(surface * in.color.rgb, frame.car_wear_mud.rgb, mud_w);
        let ndl = max(dot(n_geom, sun_l), 0.0);
        let hemi = n_geom.y * 0.5 + 0.5;
        let has_ct_authored = draw.uv_scroll_spec.z >= 0.0;
        let has_mat_scales = has_ct_authored || (draw.spec_color.r + draw.spec_color.g + draw.spec_color.b) > 0.001;
        let mat_ka = select(1.0, max(draw.spec_color.r, 0.0), has_mat_scales);
        let mat_kd = select(1.0, max(draw.spec_color.g, 0.0), has_mat_scales);
        let mat_kf = select(1.0, max(draw.spec_color.b, 0.0), has_mat_scales);
        // Retail `CShaderCarBase` (`HedgeHog3D.dll!0x10001510`, `0x1007b930`, `0x1007ba92..0x1007bc34`):
        // `c80.x = Ka * max(s, 0.7) * Car_Ambient_Lighting`,
        // `c80.y = Kd * Car_Diffuse_Lighting * Car_Ambient_Lighting * s`,
        // `c79.x = CookTorranceKs * s^2`.
        let car_shadow_s = clamp(frame.car_shadow_params.x, 0.0, 1.0);
        let car_sun_vis = clamp(1.0 - frame.fog_params.z * 0.75, 0.0, 1.0)
            * (1.0 - smoothstep(0.15, 0.70, night))
            * car_shadow_s;
        let amb_lin = pow(frame.ambient_color.rgb, vec3<f32>(2.2))
            * (frame.ambient_color.w * mat_ka * max(car_sun_vis, 0.7));
        let sky_tint = mix(vec3<f32>(sky_horiz_luma), sky_horiz_lin, 0.30);
        let sky_amb = (amb_lin * 0.38 + sky_tint * 0.16) * day_scale + vec3<f32>(0.015, 0.018, 0.028) * night;
        let ground_amb = vec3<f32>(0.08, 0.08, 0.075) * day_scale * mat_ka;
        let flat_amb = (amb_lin * 0.45 + sky_tint * 0.08) * day_scale + vec3<f32>(0.015, 0.018, 0.028) * night;
        let use_hemi = (shader_class == 0u) || use_hemi_flag;
        let ambient = select(flat_amb, mix(ground_amb, sky_amb, hemi), use_hemi);

        let diff = pow(frame.diffuse_color.rgb, vec3<f32>(2.2))
            * (frame.diffuse_color.w * frame.ambient_color.w * mat_kd * ndl * 0.88 * shadow_vis * max(car_sun_vis, 0.12) * day_scale);
        let head_lit = evaluate_headlights(in.world_pos, n_geom, v, lit_surface, wetness);
        let raw_emissive = draw.spec_color.w;
        let headlight_on = select(
            0.0,
            1.0,
            frame.headlight_pos_l.w > 0.01 || frame.headlight_pos_r.w > 0.01,
        );
        let emissive_gain = select(
            max(raw_emissive, 0.0),
            (-raw_emissive) * clamp(max(night * 0.90, headlight_on * 0.85), 0.18, 1.0),
            raw_emissive < 0.0,
        );

        let use_car_scatter = (scatter_mode == 1u) && ((wear_flags & 128u) == 0u);
        var sc_car: RetailScatterResult;
        sc_car.ext = vec3<f32>(1.0);
        sc_car.inscatter = vec3<f32>(0.0);
        var diffuse_amb = ambient + diff;
        if (use_car_scatter) {
            // Retail `HedgeHog3D.dll!0x1007bc60` + `0x1007a850`: per-car Hoffman-Preetham `c68`
            // extinction multiplies `oD0` (`ambient + diff`), saturated to `[0, 1]` like DX8 `oD0`.
            sc_car = eval_retail_scattering(v, view_z, 1.0);
            let car_ext_lin = pow(clamp(sc_car.ext, vec3<f32>(0.0), vec3<f32>(4.0)), vec3<f32>(2.2));
            diffuse_amb = clamp(diffuse_amb * car_ext_lin, vec3<f32>(0.0), vec3<f32>(1.0));
        }

        var coated = lit_surface * diffuse_amb + head_lit + lit_surface * emissive_gain;

        if (shader_class == 4u) {
            // Retail `CarIntGlass` (`General/CarGlassInternal.pso`) + RSF `RBRHUD` windscreen opacity
            // (`RBRHUD.dll!0x10366540`): flat ambient + diff, ZERO specular, ZERO EnvCube, ZERO Fresnel alpha boost.
            if (frame.windscreen_params.w > 0.5) {
                let ws_opacity = clamp(frame.windscreen_params.x, 0.0, 1.0);
                let ws_thresh = clamp(frame.windscreen_params.y, 0.0, 1.0);
                if (frame.windscreen_params.z > 0.5) {
                    let keep = select(0.0, 1.0, alpha >= ws_thresh);
                    alpha = min(alpha * ws_opacity + keep, alpha);
                } else {
                    alpha = alpha * ws_opacity;
                }
            }
        } else if (shader_class == 7u) {
            // `CarTexture` / `CarTire` / `CarTextureNoDirt` / `CarColor*`: ZERO specular, ZERO EnvCube.
        } else {
            let base_gloss = max(draw.extra.y, 12.0);
            let ct_b = select(1.3, max(draw.uv_scroll_spec.z, 0.0), has_ct_authored);
            let ct_m = select(35.0, max(draw.uv_scroll_spec.w, 0.0), draw.uv_scroll_spec.w >= 0.0);
            // Retail `CarPaint1.vso` / `CarGlass.vso` / `CarPlastic.vso` / `CarRim.vso` &
            // `CHH_ShaderCarPaint::UploadConstants` (`HedgeHog3D.dll!0x1007b792..0x1007b930`):
            // Exact Cook-Torrance microfacet specular using D3D base-2 `exp2`, `1/(N·H)^5`,
            // geometric attenuation `G` (cap `1.0` for CarPaint1/CarPaintInternal, cap `0.5` for
            // CarGlass/CarPlastic/CarRim), and `1/(N·L * N·V)`.
            let eff_m = select(
                max(ct_m, 1e-4),
                clamp(sqrt(2.0 / (base_gloss + 2.0)), 0.08, 0.75),
                !has_ct_authored || ct_m > 1.0,
            );
            let wet_m = max(eff_m * (1.0 - wetness * 0.18), 1e-4);
            let inv_m2 = select(1.0, 1.0 / (wet_m * wet_m), ct_m > 1e-4 || !has_ct_authored || ct_m > 1.0);
            let ndoth_raw = dot(n_geom, h);
            let ndotv_raw = dot(n_geom, v);
            let ndotl_raw = dot(n_geom, sun_l);
            let vdoth_raw = dot(v, h);
            let ndoth = max(ndoth_raw, 1e-4);
            let ndotv = max(ndotv_raw, 1e-4);
            let ndotl = max(ndotl_raw, 1e-4);
            let vdoth = max(vdoth_raw, 1e-4);
            let inv_nh2 = 1.0 / (ndoth * ndoth);
            let nh5 = ndoth * ndoth * ndoth * ndoth * ndoth;
            let ct_d = (ct_b / nh5) * exp2(max((1.0 - inv_nh2) * inv_m2, -40.0));
            let ct_g_half = min(0.5, min(ndoth * ndotv / vdoth, ndoth * ndotl / vdoth));
            let ct_g = select(ct_g_half, ct_g_half * 2.0, shader_class == 1u || shader_class == 2u);
            let ct_facing = select(0.0, 1.0, ndotl_raw > 0.0 && ndotv_raw > 0.0 && ndoth_raw > 0.0);
            let spec_sun = max(car_sun_vis * car_sun_vis, 0.04);
            // Exact retail `CarPaint1.vso`/`CarGlass.vso` unscaled `D * G / (N·L * N·V)` (clamped
            // only at grazing extremes to prevent per-fragment fireflies).
            let spec_pow = clamp(ct_d * ct_g / (ndotl * ndotv), 0.0, 6.0)
                * ct_facing * shadow_vis * spec_sun * day_scale;
            let ndv = clamp(ndotv_raw, 0.0, 1.0);
            let fmin = draw.car_shader_params.x;
            let fmax = draw.car_shader_params.y;
            let fpow = max(draw.car_shader_params.z, 0.5);
            let ct_ks = max(draw.car_shader_params.w, 0.0);
            let ct_spec_zero = has_ct_authored && (ct_b <= 1e-4 || ct_ks <= 1e-4);

            if (shader_class == 5u || shader_class == 6u) {
                // `CarRim` / `CarLight` (`5u`, `CarRim.pso` `mad r0, r1, t2.w, r0` using optional
                // `Gloss` alpha with NO mud attenuation) & `CarPlastic` (`6u`): specular ONLY, ZERO EnvCube!
                let raw_spec_s = select(
                    (0.14 + 0.30 * ct_ks + wetness * 0.08),
                    (0.55 * ct_ks + wetness * 0.08),
                    has_ct_authored,
                );
                let spec_mask = select(1.0 - mud_w, wear_gloss_a, shader_class == 5u);
                let spec_s = select(raw_spec_s * spec_mask, 0.0, ct_spec_zero);
                coated += vec3<f32>(1.0, 0.98, 0.94) * (spec_pow * spec_s);
            } else {
                let refl_dir_raw = reflect(-v, n_geom);
                let refl_len2 = dot(refl_dir_raw, refl_dir_raw);
                let refl_dir = select(
                    vec3<f32>(0.0, 1.0, 0.0),
                    refl_dir_raw * inverseSqrt(refl_len2),
                    refl_len2 > 1e-12,
                );
                let gloss_t = clamp((base_gloss - 18.0) / 86.0, 0.0, 1.0);
                var refl_col: vec3<f32>;
                if (frame.env_params.x > 0.5) {
                    let max_mip = max(frame.env_params.y, 0.0);
                    let env_rough = mix(0.85, 0.0, pow(gloss_t, 0.65)) * (1.0 - wetness * 0.25);
                    let env_mip = clamp(env_rough * min(max_mip, 4.2), 0.0, max_mip);
                    refl_col = clamp(
                        textureSampleLevel(env_cube, env_sampler, refl_dir, env_mip).rgb,
                        vec3<f32>(0.0),
                        vec3<f32>(8.0),
                    ) * frame.env_params.z;
                } else {
                    refl_col = sample_env_reflection(
                        refl_dir,
                        sun_l,
                        sky_horiz_lin,
                        sky_zenith_lin,
                        shadow_vis,
                        night,
                    );
                }

                let f_lo = min(fmin, fmax);
                let f_hi = max(fmin, fmax);
                if (shader_class == 1u) {
                    // `CarPaint` (`CarPaint1.vso` / `CarPaint1.pso` / RSF `RBRHUD`):
                    // clamp-bound Fresnel `clamp(0.04 + 0.96 * (1 - N.V)^p, fmin, fmax) * Kf`,
                    // clearcoat masked by `tex0.a * (1 - dirt.b) * (1 - 0.8 * mud)`.
                    let clearcoat_mask = s0.a * (1.0 - wear_mud_b) * (1.0 - 0.8 * mud_w);
                    let fresnel_curve = clamp(0.04 + 0.96 * pow(1.0 - ndv, fpow), f_lo, f_hi);
                    let fresnel = clamp(
                        fresnel_curve * (1.0 + wetness * 0.25) * mat_kf * clearcoat_mask,
                        0.0,
                        1.0,
                    );
                    let raw_spec = select(0.18 + 0.30 * ct_ks, 0.62 * ct_ks, has_ct_authored);
                    let spec_s = select(
                        clamp((raw_spec + wetness * 0.10) * clearcoat_mask, 0.0, 0.85),
                        0.0,
                        ct_spec_zero,
                    );
                    coated += vec3<f32>(1.0, 0.98, 0.94) * (spec_pow * spec_s) + refl_col * fresnel;
                    if (draw.flags.y < 0.5) {
                        alpha = 1.0;
                    }
                } else if (shader_class == 2u) {
                    // `CarPaintInt` (`CarPaintInternal.vso` / `CarPaintInternal.pso`): clamp-bound
                    // Fresnel, unmasked clearcoat, no mud.
                    let fresnel_curve = clamp(0.04 + 0.96 * pow(1.0 - ndv, fpow), f_lo, f_hi);
                    let fresnel = clamp(fresnel_curve * mat_kf, 0.0, 1.0);
                    let raw_spec = select(0.16 + 0.28 * ct_ks, 0.56 * ct_ks, has_ct_authored);
                    let spec_s = select(clamp(raw_spec, 0.0, 0.80), 0.0, ct_spec_zero);
                    coated += vec3<f32>(1.0, 0.98, 0.94) * (spec_pow * spec_s) + refl_col * fresnel;
                    if (draw.flags.y < 0.5) {
                        alpha = 1.0;
                    }
                } else if (shader_class == 3u) {
                    // Exterior `CarGlass` (`CarGlass.vso` / `CarGlass.pso`): clamp-bound linear Fresnel
                    // `oD1.w = clamp(0.04 + 0.96 * (1 - N.V), fmin, fmax) * Kf`, `EnvCube^2 * oD1.w`,
                    // and `+0.5 * oD1.w` grazing opacity boost (preserving `alpha <= 0.01` cutout guard).
                    let clearcoat_keep = 1.0 - mud_w;
                    let lin_fresnel_kf = clamp(0.04 + 0.96 * (1.0 - ndv), f_lo, f_hi) * mat_kf;
                    let rc_c = min(refl_col, vec3<f32>(2.0));
                    let glass_env = (rc_c * rc_c)
                        * (0.55 * lin_fresnel_kf * clearcoat_keep * (1.0 + wetness * 0.25));
                    let raw_spec = select(0.24 + 0.26 * ct_ks, 0.68 * ct_ks, has_ct_authored);
                    let spec_s = select(
                        (raw_spec + wetness * 0.12) * clearcoat_keep,
                        0.0,
                        ct_spec_zero,
                    );
                    coated += vec3<f32>(1.0, 0.98, 0.94) * (spec_pow * spec_s) + glass_env;
                    if (alpha > 0.01 && alpha < 0.99) {
                        alpha = clamp(alpha + 0.5 * lin_fresnel_kf * clearcoat_keep, alpha, 1.0);
                    }
                } else {
                    // Generic/legacy (`0u` — crew, props, synthetic tests): preserve calibrated heuristic.
                    let clearcoat_keep = 1.0 - mud_w;
                    let schlick = pow(1.0 - ndv, 4.5);
                    let f0 = mix(0.008, 0.055, gloss_t);
                    let f_edge = mix(0.035, 0.34, gloss_t);
                    let fresnel = (f0 + f_edge * schlick) * (1.0 + wetness * 0.28) * clearcoat_keep * mat_kf;
                    if (base_gloss >= 100.0 && alpha > 0.01 && alpha < 0.99) {
                        alpha = max(alpha, min(alpha + schlick * 0.35 * clearcoat_keep, 0.85));
                    }
                    let spec_strength = (mix(0.06, 0.36, gloss_t) + wetness * 0.10) * clearcoat_keep;
                    coated += vec3<f32>(1.0, 0.98, 0.94) * (spec_pow * spec_strength) + refl_col * fresnel;
                }
            }
        }

        // RSF `RBRHUD/Shaders/car/ps/fog/CarTextureNoDirtEmMask.pso`:
        // `s3.a` = always-on self-illumination (digital screens/LEDs);
        // `s3.rgb` = conditional backlighting when car ambient < 1.0, overcast, dusk/night, or headlights on.
        if ((wear_flags & 64u) != 0u) {
            let em_cond = frame.ambient_color.w < 0.99
                || frame.fog_params.z > 0.35
                || night > 0.25
                || headlight_on > 0.5;
            coated += lit_surface * s3.a + select(vec3<f32>(0.0), lit_surface * s3.rgb, em_cond);
        }

        // Retail per-vertex matte bare-metal/primer scrape overlay (`CarPaint1.pso` / `CarPaintInternal.pso`).
        if ((wear_flags & 2u) != 0u) {
            let mud_damp = select(1.0, 1.0 - 0.8 * mud_w, shader_class == 1u);
            let scrape_w = clamp(in.uv3.x * wear_scrape.a, 0.0, 1.0) * mud_damp;
            if (scrape_w > 0.001) {
                let scrape_rgb = wear_scrape.rgb * in.color.rgb;
                let scrape_head = evaluate_headlights(in.world_pos, n_geom, v, scrape_rgb, 0.0);
                let lit_scrape = scrape_rgb * (ambient + diff) + scrape_head;
                coated = mix(coated, lit_scrape, scrape_w);
            }
        }

        // Retail 3D cracked/shattered glass (`HedgeHog3D.dll!0x10017f50` `Textures/WS_Broken.dds`).
        if ((wear_flags & 4u) != 0u && wear_glass.a > 0.001) {
            let crack_lit = wear_glass.rgb * (ambient + diff + vec3<f32>(0.24) * day_scale);
            coated = mix(coated, crack_lit, wear_glass.a);
            alpha = max(alpha, wear_glass.a);
        }

        if (use_car_scatter) {
            // Retail `CarPaint1.vso` / `HedgeHog3D.dll!0x1007a850`: add per-car `c67` inscatter in
            // sRGB (`oD1.xyz`) and apply exact retail `UseFog` linear fog before returning to linear RGB.
            let day_srgb_c = pow(day_scale, 1.0 / 2.2);
            let car_srgb0 = pow(max(coated, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
            var car_srgb = clamp(
                car_srgb0 + clamp(sc_car.inscatter, vec3<f32>(0.0), vec3<f32>(1.0)) * day_srgb_c,
                vec3<f32>(0.0),
                vec3<f32>(1.0),
            );
            if (frame.retail_fog_params.w > 0.5) {
                let f_span = frame.retail_fog_params.x - frame.retail_fog_color.w;
                let safe_span = select(f_span, 1.0, abs(f_span) < 1e-3);
                let o_fog = clamp((frame.retail_fog_params.x - view_z) / safe_span, 0.0, 1.0);
                let fog_srgb_c = mix(
                    frame.retail_fog_color.rgb * day_srgb_c,
                    vec3<f32>(0.09, 0.105, 0.145),
                    smoothstep(0.0, 1.0, night),
                );
                car_srgb = mix(fog_srgb_c, car_srgb, o_fog);
            }
            retail_fog_applied = true;
            lit_rgb = pow(clamp(car_srgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
        } else {
            lit_rgb = coated;
        }
    } else if (btb_mode == 1u || btb_mode == 2u || btb_mode == 3u) {
        // BTB secondary lit FX passes:
        // 1 = BTB_DiffuseBump[*], 2 = BTB_DiffuseSpecular[*], 3 = BTB_DiffuseBumpSpecular[*].
        let use_bump = (btb_mode == 1u || btb_mode == 3u);
        let use_spec = (btb_mode == 2u || btb_mode == 3u);
        let n_btb = select(-n_geom, n_geom, is_front);
        let n_eff = select(
            n_btb,
            perturb_normal_tbn(n_btb, dpx, dpy, duvx, duvy, s2.rgb),
            use_bump,
        );
        let ndl = max(dot(n_eff, sun_l), 0.0);
        // Exact `BTB_Diffuse*Specular*.fx` (`D4-5` & `D4-9`):
        // - `specularLevel = 0.5` on non-VertLerp (`BTB_DiffuseSpecular.fx:119`, `BTB_DiffuseBumpSpecular.fx:161`)
        // - `specularLevel = 0.2` on `*VertLerp` (`BTB_DiffuseSpecularVertLerp.fx:146`, `BTB_DiffuseBumpSpecularVertLerp.fx:186`, `draw.flags.x > 1.5`)
        // - Evaluate `color.xyz * (ambient + diff) + specularMap * sp * specularLevel` in gamma-encoded
        //   sRGB (with NO premature `<= 1.0` clamp on `ambient + diff`) so specular lobes aren't
        //   widened 2.2x by `pow(..., 1/2.2)`.
        let spec_level = select(0.5, 0.2, draw.flags.x > 1.5);
        let sp = select(0.0, pow(max(dot(n_eff, h), 0.0), max(draw.extra.y, 1.0)), use_spec);
        var btb_rgb: vec3<f32>;
        if (scatter_mode == 2u) {
            let mat_amb = clamp(draw.spec_color.rgb, vec3<f32>(0.0), vec3<f32>(2.0));
            let srgb_light = max(mat_amb + vec3<f32>(ndl * shadow_vis), vec3<f32>(0.0));
            let day_srgb = pow(day_scale, 1.0 / 2.2);
            let surf_srgb = pow(max(surface, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
            let s3_srgb = pow(max(s3.rgb, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
            let lit_srgb = surf_srgb * srgb_light * day_srgb
                + s3_srgb * (sp * spec_level * shadow_vis * day_srgb);
            btb_rgb = pow(max(lit_srgb, vec3<f32>(0.0)), vec3<f32>(2.2))
                + surface * vec3<f32>(0.012, 0.014, 0.022) * night;
        } else {
            let hemi = n_eff.y * 0.5 + 0.5;
            let amb = pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * ((0.48 + 0.22 * hemi) * day_scale)
                + vec3<f32>(0.012, 0.014, 0.022) * night;
            let diff = pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * (ndl * 0.72 * shadow_vis * day_scale);
            let base_lin = surface * (amb + diff);
            if (use_spec) {
                let base_srgb = pow(max(base_lin, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
                let s3_srgb = pow(max(s3.rgb, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
                let lit_srgb = base_srgb + s3_srgb * (sp * spec_level * shadow_vis * pow(day_scale, 1.0 / 2.2));
                btb_rgb = pow(max(lit_srgb, vec3<f32>(0.0)), vec3<f32>(2.2));
            } else {
                btb_rgb = base_lin;
            }
        }
        if (wetness > 0.01 && draw.extra.x < 0.5 && draw.flags.y < 0.5) {
            let up_facing = smoothstep(0.72, 0.97, n_eff.y);
            let greenness = clamp((surface.g - max(surface.r, surface.b)) * 4.5, 0.0, 1.0);
            let wet_mask = 1.0 - greenness * 0.88;
            let p_noise = 0.5
                + 0.30 * sin(in.world_pos.x * 0.23 + in.world_pos.z * 0.17)
                + 0.20 * cos(in.world_pos.x * 0.11 - in.world_pos.z * 0.29);
            let puddle = smoothstep(0.32, 0.85, p_noise);
            btb_rgb *= 1.0 - wetness * up_facing * (0.16 + 0.14 * puddle);
            let ndv = clamp(dot(n_eff, v), 0.0, 1.0);
            let grazing = pow(1.0 - ndv, 5.0);
            let tex_grain = clamp(dot(surface, vec3<f32>(0.299, 0.587, 0.114)) * 3.0, 0.30, 1.10);
            let fresnel_w = clamp(
                (0.008 + 0.12 * grazing) * wetness * up_facing * wet_mask
                    * (0.25 + 0.75 * puddle) * (0.55 + 0.45 * tex_grain) * (0.75 + terr_refl * 1.8),
                0.0,
                0.22,
            );
            let wet_spec = pow(max(dot(n_eff, h), 0.0), spec_gloss_wet)
                * spec_alpha_wet * wetness * up_facing * wet_mask * (0.25 + 0.75 * puddle) * sun_vis_wet * 0.26;
            btb_rgb = mix(btb_rgb, wet_env_lin, fresnel_w) + vec3<f32>(0.95, 0.96, 0.98) * wet_spec;
        }
        if (draw.extra.x < 0.5) {
            btb_rgb += evaluate_headlights(in.world_pos, n_eff, v, surface, wetness);
        }
        lit_rgb = btb_rgb;
    } else if (btb_mode == 6u) {
        // Faithful retail `WaterSingleTexture` / `WaterDoubleTexture` (`HedgeHog3D.dll!0x10057080`):
        // clean scrolled dual-texture surface over `.lbs` `(1, 7)` reflection chunks with exact `v0.a * s0.a` alpha.
        alpha = clamp(in.color.a * s0.a * draw.base_color.a, 0.0, 1.0);
        if (scatter_mode == 1u) {
            let sc_w = eval_retail_scattering(v, view_z, 1.0);
            let o_d0_w = clamp(in.color.rgb * sc_w.ext, vec3<f32>(0.0), vec3<f32>(1.0));
            let o_d1_w = clamp(sc_w.inscatter, vec3<f32>(0.0), vec3<f32>(1.0));
            let tex_srgb_w = pow(max(surface, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
            var w_srgb = clamp(o_d0_w * tex_srgb_w + o_d1_w, vec3<f32>(0.0), vec3<f32>(1.0));
            if (frame.retail_fog_params.w > 0.5) {
                let f_span = frame.retail_fog_params.x - frame.retail_fog_color.w;
                let safe_span = select(f_span, 1.0, abs(f_span) < 1e-3);
                let o_fog = clamp((frame.retail_fog_params.x - view_z) / safe_span, 0.0, 1.0);
                w_srgb = mix(frame.retail_fog_color.rgb, w_srgb, o_fog);
            }
            retail_fog_applied = true;
            lit_rgb = pow(clamp(w_srgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2)) * day_scale
                + evaluate_headlights(
                    in.world_pos,
                    n_geom,
                    v,
                    surface * pow(o_d0_w, vec3<f32>(2.2)),
                    0.65,
                );
        } else {
            let vcol_lin = pow(clamp(in.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
            let overcast_dim = (1.0 - frame.fog_params.z * 0.16) * day_scale;
            lit_rgb = surface * vcol_lin * overcast_dim
                + evaluate_headlights(in.world_pos, n_geom, v, surface * vcol_lin, 0.65);
        }
    } else {
        // Pre-lit stage geometry (classic `.lbs` + `BTB_Diffuse` / `BTB_DiffuseMultiplyAdd`):
        if (draw.spec_color.w > 0.0) {
            // Self-illuminated unlit LED / launch lamp (`START_CLOCK` digits & red/green lamps,
            // `HedgeHog3D.dll!0x100706c0`): bypass shadow/overcast/night darkening so LEDs stay bright.
            let vcol_lin = pow(clamp(in.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
            lit_rgb = surface * vcol_lin * draw.spec_color.w;
        } else if (scatter_mode == 1u) {
            // Retail classic `.lbs` Hoffman-Preetham extinction + inscattering + Beckmann `RL*Specular*`
            // + baked `.lbs` `ShadowTexture` + car directional shadow + exact `UseFog` linear fog.
            let is_sky_surf = draw.extra.x > 0.5;
            let scale_c66x = select(1.0, frame.scatter_brm_c61.w, is_sky_surf);
            let sc = eval_retail_scattering(v, view_z, scale_c66x);
            let o_d0 = clamp(in.color.rgb * sc.ext, vec3<f32>(0.0), vec3<f32>(1.0));
            let o_d1 = clamp(sc.inscatter, vec3<f32>(0.0), vec3<f32>(1.0));
            let tex_srgb = pow(max(surface, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
            let baked_vis = select(
                vec3<f32>(1.0),
                clamp(s2.rgb, vec3<f32>(0.0), vec3<f32>(1.0)),
                btb_mode == 5u && !is_sky_surf,
            );
            let dyn_shadow_mod = select(
                mix(1.0 - frame.shadow_params.z, 1.0, shadow_vis),
                1.0,
                is_sky_surf,
            );
            var srgb_out = o_d0 * tex_srgb * baked_vis * dyn_shadow_mod;
            if (btb_mode == 5u && !is_sky_surf && in.weights.y > 0.001) {
                let ndh = dot(n_geom, h);
                if (ndh > 0.05) {
                    let ndh2 = ndh * ndh;
                    let d = exp2((1.0 - 1.0 / ndh2) * spec_gloss_raw) / (ndh2 * ndh2);
                    let v1_w = clamp(d * spec_alpha_raw * clamp(in.weights.y, 0.0, 1.0), 0.0, 1.0);
                    let s3_srgb = pow(max(s3.rgb, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
                    let spec_rgb = clamp(s3_srgb * (v1_w * 4.0), vec3<f32>(0.0), vec3<f32>(1.0));
                    srgb_out = clamp(
                        srgb_out + spec_rgb * baked_vis * shadow_vis,
                        vec3<f32>(0.0),
                        vec3<f32>(1.0),
                    );
                }
            }
            srgb_out = clamp(srgb_out + o_d1, vec3<f32>(0.0), vec3<f32>(1.0));
            if (frame.retail_fog_params.w > 0.5) {
                let f_start = select(frame.retail_fog_color.w, frame.retail_fog_params.y, is_sky_surf);
                let f_end = select(frame.retail_fog_params.x, frame.retail_fog_params.z, is_sky_surf);
                let f_span = f_end - f_start;
                let safe_span = select(f_span, 1.0, abs(f_span) < 1e-3);
                let o_fog = clamp((f_end - view_z) / safe_span, 0.0, 1.0);
                srgb_out = mix(frame.retail_fog_color.rgb, srgb_out, o_fog);
            }
            retail_fog_applied = true;
            var stage_rgb = pow(clamp(srgb_out, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2)) * day_scale;
            if (wetness > 0.01 && !is_sky_surf && draw.flags.y < 0.5) {
                let up_facing = smoothstep(0.72, 0.97, n_geom.y);
                let greenness = clamp((surface.g - max(surface.r, surface.b)) * 4.5, 0.0, 1.0);
                let wet_mask = 1.0 - greenness * 0.88;
                let p_noise = 0.5
                    + 0.30 * sin(in.world_pos.x * 0.23 + in.world_pos.z * 0.17)
                    + 0.20 * cos(in.world_pos.x * 0.11 - in.world_pos.z * 0.29);
                let puddle = smoothstep(0.32, 0.85, p_noise);
                stage_rgb *= 1.0 - wetness * up_facing * (0.18 + 0.14 * puddle);
                let ndv = clamp(dot(n_geom, v), 0.0, 1.0);
                let grazing = pow(1.0 - ndv, 5.0);
                let tex_grain = clamp(dot(surface, vec3<f32>(0.299, 0.587, 0.114)) * 3.0, 0.30, 1.10);
                let fresnel_w = clamp(
                    (0.008 + 0.12 * grazing) * wetness * up_facing * wet_mask
                        * (0.25 + 0.75 * puddle) * (0.55 + 0.45 * tex_grain) * (0.75 + terr_refl * 1.8),
                    0.0,
                    0.22,
                );
                let wet_spec = pow(max(dot(n_geom, h), 0.0), spec_gloss_wet)
                    * spec_alpha_wet * wetness * up_facing * wet_mask * (0.25 + 0.75 * puddle) * sun_vis_wet * 0.26;
                stage_rgb = mix(stage_rgb, wet_env_lin, fresnel_w)
                    + vec3<f32>(0.95, 0.96, 0.98) * wet_spec;
            }
            if (!is_sky_surf) {
                stage_rgb += evaluate_headlights(
                    in.world_pos,
                    n_geom,
                    v,
                    surface * pow(o_d0, vec3<f32>(2.2)),
                    wetness,
                );
            }
            lit_rgb = stage_rgb;
        } else if (scatter_mode == 2u) {
            // Unified BTB `BTB_Diffuse*.fx` path (`D4-9`): matches `BTB_DiffuseBump/Specular`
            // exactly so ambient stays unshadowed, no premature `<= 1.0` clamp clips `amb + ndl`,
            // and no shadow/overcast seam appears between adjacent BTB shader tiles.
            let is_sky_surf = draw.extra.x > 0.5;
            let n_btb = select(
                select(-n_geom, n_geom, is_front),
                n_geom,
                draw.flags.y > 0.5 || draw.inst_flags.y > 0.5,
            );
            let ndl = max(dot(n_btb, sun_l), 0.0);
            let mat_amb = clamp(draw.spec_color.rgb, vec3<f32>(0.0), vec3<f32>(2.0));
            let srgb_light = select(
                max(mat_amb + vec3<f32>(ndl * shadow_vis), vec3<f32>(0.0)),
                max(in.color.rgb, vec3<f32>(0.0)),
                is_sky_surf,
            );
            var stage_rgb = surface * (pow(srgb_light, vec3<f32>(2.2)) * day_scale
                + vec3<f32>(0.012, 0.014, 0.022) * night);
            if (wetness > 0.01 && !is_sky_surf && draw.flags.y < 0.5) {
                let up_facing = smoothstep(0.72, 0.97, n_btb.y);
                let greenness = clamp((surface.g - max(surface.r, surface.b)) * 4.5, 0.0, 1.0);
                let wet_mask = 1.0 - greenness * 0.88;
                let p_noise = 0.5
                    + 0.30 * sin(in.world_pos.x * 0.23 + in.world_pos.z * 0.17)
                    + 0.20 * cos(in.world_pos.x * 0.11 - in.world_pos.z * 0.29);
                let puddle = smoothstep(0.32, 0.85, p_noise);
                stage_rgb *= 1.0 - wetness * up_facing * (0.16 + 0.14 * puddle);
                let ndv = clamp(dot(n_btb, v), 0.0, 1.0);
                let grazing = pow(1.0 - ndv, 5.0);
                let tex_grain = clamp(dot(surface, vec3<f32>(0.299, 0.587, 0.114)) * 3.0, 0.30, 1.10);
                let fresnel_w = clamp(
                    (0.008 + 0.12 * grazing) * wetness * up_facing * wet_mask
                        * (0.35 + 0.65 * puddle) * tex_grain,
                    0.0,
                    0.22,
                );
                let wet_env_lin = mix(sky_horiz_lin, sky_zenith_lin, 0.35) * (0.55 * day_scale)
                    + vec3<f32>(0.015, 0.018, 0.028) * night;
                let wet_spec = pow(max(dot(n_btb, h), 0.0), spec_gloss_wet)
                    * shadow_vis * day_scale
                    * spec_alpha_wet * wetness * up_facing * wet_mask * (0.25 + 0.75 * puddle) * 0.26;
                stage_rgb = mix(stage_rgb, wet_env_lin, fresnel_w)
                    + vec3<f32>(0.95, 0.96, 0.98) * wet_spec;
            }
            if (!is_sky_surf) {
                stage_rgb += evaluate_headlights(in.world_pos, n_btb, v, surface, wetness);
            }
            lit_rgb = stage_rgb;
        } else {
            // Legacy/synthetic tests (`scatter_mode == 0u`).
            let vcol_lin = pow(clamp(in.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
            let is_sky_surf = draw.extra.x > 0.5;
            let baked_vis = select(
                1.0,
                mix(1.0, clamp(s2.r, 0.0, 1.0), clamp(in.weights.x, 0.0, 1.0)),
                btb_mode == 5u && !is_sky_surf,
            );
            let dyn_shadow_mod = select(
                mix(1.0 - frame.shadow_params.z, 1.0, shadow_vis),
                1.0,
                is_sky_surf,
            );
            let shadow_mod = baked_vis * dyn_shadow_mod;
            let overcast_dim = select(
                (1.0 - frame.fog_params.z * 0.16) * day_scale,
                (1.0 - frame.fog_params.z * 0.20) * (day_scale * 0.72),
                is_sky_surf,
            );
            var stage_rgb = surface * vcol_lin * shadow_mod * overcast_dim;
            if (btb_mode == 5u && !is_sky_surf && in.weights.y > 0.001) {
                // Retail Beckmann `RL*Specular*` lobe (`HedgeHog3D.dll!0x100553b0`, `RR2-3`).
                let ndh = dot(n_geom, h);
                if (ndh > 0.05) {
                    let ndh2 = ndh * ndh;
                    let d = exp2((1.0 - 1.0 / ndh2) * spec_gloss_raw) / (ndh2 * ndh2);
                    let spec_srgb = clamp(d * spec_alpha_raw * clamp(in.weights.y, 0.0, 1.0) * 4.0, 0.0, 1.0);
                    stage_rgb += s3.rgb * (pow(spec_srgb, 2.2) * baked_vis * shadow_vis * day_scale);
                }
            }
            if (wetness > 0.01 && !is_sky_surf && draw.flags.y < 0.5) {
                let up_facing = smoothstep(0.72, 0.97, n_geom.y);
                let greenness = clamp((surface.g - max(surface.r, surface.b)) * 4.5, 0.0, 1.0);
                let wet_mask = 1.0 - greenness * 0.88;
                let p_noise = 0.5
                    + 0.30 * sin(in.world_pos.x * 0.23 + in.world_pos.z * 0.17)
                    + 0.20 * cos(in.world_pos.x * 0.11 - in.world_pos.z * 0.29);
                let puddle = smoothstep(0.32, 0.85, p_noise);
                stage_rgb *= 1.0 - wetness * up_facing * (0.18 + 0.14 * puddle);
                let ndv = clamp(dot(n_geom, v), 0.0, 1.0);
                let grazing = pow(1.0 - ndv, 5.0);
                let tex_grain = clamp(dot(surface, vec3<f32>(0.299, 0.587, 0.114)) * 3.0, 0.30, 1.10);
                let fresnel_w = clamp(
                    (0.008 + 0.12 * grazing) * wetness * up_facing * wet_mask
                        * (0.25 + 0.75 * puddle) * (0.55 + 0.45 * tex_grain) * (0.75 + terr_refl * 1.8),
                    0.0,
                    0.22,
                );
                let wet_spec = pow(max(dot(n_geom, h), 0.0), spec_gloss_wet)
                    * spec_alpha_wet * wetness * up_facing * wet_mask * (0.25 + 0.75 * puddle) * sun_vis_wet * 0.26;
                stage_rgb = mix(stage_rgb, wet_env_lin, fresnel_w)
                    + vec3<f32>(0.95, 0.96, 0.98) * wet_spec;
            }
            if (!is_sky_surf) {
                stage_rgb += evaluate_headlights(in.world_pos, n_geom, v, surface * vcol_lin, wetness);
            }
            lit_rgb = stage_rgb;
        }
    }

    // Distance atmospheric fog (`Maps/TrackSettings*.ini`: FogStart/FogEnd/FogRed/Green/Blue).
    var final_rgb = lit_rgb;
    if (!retail_fog_applied && (wear_flags & 128u) == 0u) {
        if (scatter_mode == 1u) {
            // Classic `.lbs` cars / self-lit draws follow the stage's exact retail `UseFog` flag.
            if (frame.retail_fog_params.w > 0.5) {
                let f_start = frame.retail_fog_color.w;
                let f_end = frame.retail_fog_params.x;
                let f_span = f_end - f_start;
                let safe_span = select(f_span, 1.0, abs(f_span) < 1e-3);
                let fog_t = 1.0 - clamp((f_end - view_z) / safe_span, 0.0, 1.0);
                let fog_day = pow(frame.retail_fog_color.rgb, vec3<f32>(2.2)) * day_scale;
                let fog_lin = mix(fog_day, vec3<f32>(0.005, 0.007, 0.014), smoothstep(0.0, 1.0, night));
                final_rgb = mix(lit_rgb, fog_lin, fog_t);
            }
        } else if (scatter_mode == 2u) {
            // Exact `rbr_rx.dll!0x100198b0` / `RX_CONTENT/COMMON/FX/scattering.h` linear fog +
            // Hoffman-Preetham extinction + `clamp(-inscatter, 0.0, 0.25)` for BTB geometry,
            // gated by `retail_fog_params.w` so tracks shipping a no-op `<track>/FX/scattering.h`
            // (`Bareyo`, `Bareyo II`, `rbr_rx.dll!0x1001d622`) return `lit_rgb` untouched (`D4-11`).
            if (frame.retail_fog_params.w > 0.5) {
                final_rgb = eval_btb_rx_scattering(in.world_pos, sun_l, lit_rgb, day_scale, night);
            }
        } else {
            let dist = length(in.world_pos - frame.eye_pos.xyz);
            let fog_start = frame.fog_color.w;
            let fog_end = frame.fog_params.x;
            let fog_max = clamp(frame.fog_params.y, 0.18, 0.92);
            let raw_fog = clamp((dist - fog_start) / max(fog_end - fog_start, 1.0), 0.0, 1.0);
            let fog_factor = select(raw_fog * fog_max, raw_fog * (fog_max * 0.55), draw.extra.x > 0.5);
            let fog_day = pow(frame.fog_color.rgb, vec3<f32>(2.2));
            let fog_lin = mix(fog_day, vec3<f32>(0.005, 0.007, 0.014), smoothstep(0.0, 1.0, night));
            final_rgb = mix(lit_rgb, fog_lin, fog_factor);
        }
    }

    // Faithful DirectX 8.1 retail LDR saturate (no HDR post-process, bloom, or synthetic tonemap).
    return finish_ldr_output(final_rgb, alpha);
}

fn sample_car_glass_cracks(uv1: vec2<f32>, uv2: vec2<f32>, wear_flags: u32) -> vec4<f32> {
    let slot = (wear_flags >> 3u) & 7u;
    var crack_lvl = frame.car_window_cracks.x;
    if (slot == 5u) {
        crack_lvl = frame.car_window_cracks.y;
    } else if (slot == 3u || slot == 4u) {
        crack_lvl = frame.car_window_cracks.z;
    } else if (slot == 1u || slot == 2u) {
        crack_lvl = frame.car_window_cracks.w;
    }
    // Retail `HedgeHog3D.dll!0x100165d0..0x10016850` half-split UV clamping (`RR-15`):
    // `WS_Broken.dds` packs two distinct cracks in `u in [0.0, 0.5]` (base `0.375`) and
    // `u in [0.5, 1.0]` (base `0.625`); clamping each half prevents cross-seam bleed.
    let is_front_or_rear = (slot == 0u || slot == 5u);
    let side_right_half = !is_front_or_rear && ((slot & 1u) == 0u);
    let u0_min = select(0.0, 0.5, side_right_half);
    let u0_max = select(0.5, 1.0, side_right_half);
    let c0 = textureSample(tex1, tex_sampler, clamp(uv1, vec2<f32>(u0_min, 0.0), vec2<f32>(u0_max, 1.0)));
    let c1 = textureSample(tex1, tex_sampler, clamp(uv2, vec2<f32>(0.5, 0.0), vec2<f32>(1.0, 1.0)));
    let in0 = uv1.x >= u0_min && uv1.x <= u0_max && uv1.y >= 0.0 && uv1.y <= 1.0;
    let in1 = uv2.x >= 0.5 && uv2.x <= 1.0 && uv2.y >= 0.0 && uv2.y <= 1.0;
    let w0 = select(0.0, smoothstep(0.18, 0.65, crack_lvl), in0);
    let w1 = select(0.0, smoothstep(0.52, 0.95, crack_lvl), in1 && is_front_or_rear);
    let a0 = clamp(c0.a * w0 * 0.92, 0.0, 0.92);
    let a1 = clamp(c1.a * w1 * 0.92, 0.0, 0.92);
    let a = max(a0, a1);
    let rgb = select(c0.rgb, c1.rgb, a1 > a0);
    return vec4<f32>(rgb, a);
}

// Early-Z / Apple TBDR HSR-safe entry point (NO `discard` anywhere) used by `opaque_pipeline`,
// `double_sided_opaque_pipeline`, `transparent_pipeline`, and 1x mirror equivalents.
@fragment
fn fs_main_opaque(in: VsOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    let btb_mode = u32(draw.extra.w + 0.5);
    let wear_flags = u32(draw.inst_flags.w + 0.5);
    let mod_vcol_alpha = (wear_flags & 4096u) != 0u;
    let uv0_eff = select(in.uv0, in.uv0 + in.uv2 * frame.env_params.w, btb_mode == 6u);
    let s0 = textureSample(tex0, tex_sampler, uv0_eff);
    var surface = s0.rgb * draw.base_color.rgb;
    var alpha = s0.a * draw.base_color.a * select(1.0, in.color.a, mod_vcol_alpha);

    if (draw.flags.x > 1.5) {
        let s1 = textureSample(tex1, tex_sampler, in.uv1);
        let w = clamp(in.color.a, 0.0, 1.0);
        surface = mix(surface, s1.rgb * draw.base_color.rgb, w);
    } else if (draw.flags.x > 0.5) {
        let uv1_eff = select(in.uv1, in.uv1 + in.uv3 * frame.env_params.w, btb_mode == 6u);
        let s1 = textureSample(tex1, tex_sampler, uv1_eff);
        let w = clamp(s1.a * in.color.a, 0.0, 1.0);
        surface = mix(surface, s1.rgb, w);
        alpha = select(
            1.0,
            clamp(in.color.a * s0.a * draw.base_color.a, 0.0, 1.0),
            btb_mode == 6u || mod_vcol_alpha,
        );
    }

    var s2 = vec4<f32>(1.0);
    var s3 = vec4<f32>(0.0);
    var dpx = vec3<f32>(0.0);
    var dpy = vec3<f32>(0.0);
    var duvx = vec2<f32>(0.0);
    var duvy = vec2<f32>(0.0);
    if (btb_mode == 1u || btb_mode == 3u) {
        s2 = textureSample(tex2, tex_sampler, in.uv2);
        dpx = dpdx(in.world_pos);
        dpy = dpdy(in.world_pos);
        duvx = dpdx(in.uv2);
        duvy = dpdy(in.uv2);
    } else if (btb_mode == 4u || btb_mode == 5u) {
        s2 = textureSample(tex2, tex_sampler, in.uv2);
    }
    if (btb_mode == 2u || btb_mode == 3u || btb_mode == 4u || btb_mode == 5u) {
        s3 = textureSample(tex3, tex_sampler, in.uv3);
    }

    var wear_mud_a = 0.0;
    var wear_mud_b = 0.0;
    var wear_gloss_a = 1.0;
    var wear_scrape = vec4<f32>(0.0);
    var wear_glass = vec4<f32>(0.0);
    if ((wear_flags & 1u) != 0u) {
        let mud_s = textureSample(tex1, tex_sampler, in.uv0);
        wear_mud_a = mud_s.a;
        wear_mud_b = mud_s.b;
    } else if ((wear_flags & 8192u) != 0u) {
        wear_gloss_a = textureSample(tex1, tex_sampler, in.uv0).a;
    }
    if ((wear_flags & 2u) != 0u) {
        wear_scrape = textureSample(tex2, tex_sampler, in.uv0);
    }
    if ((wear_flags & 4u) != 0u) {
        wear_glass = sample_car_glass_cracks(in.uv1, in.uv2, wear_flags);
    }
    if ((wear_flags & 64u) != 0u) {
        s3 = textureSample(tex3, tex_sampler, in.uv0);
    }

    return shade_surface(
        in,
        is_front,
        s0,
        s2,
        s3,
        surface,
        alpha,
        dpx,
        dpy,
        duvx,
        duvy,
        wear_flags,
        wear_mud_a,
        wear_mud_b,
        wear_gloss_a,
        wear_scrape,
        wear_glass,
    );
}

// Ultra-cheap depth-only alpha-cutout prepass (`ColorWrites::empty()`): runs ONLY `tex0` alpha
// test + `discard` with zero shadow PCF / lighting / fog so `cutout_pipeline` (`depth_compare =
// Equal`, `depth_write = false`) shades only the single visible frontmost foliage surface per pixel.
@fragment
fn fs_cutout_depth(in: VsOut) -> @location(0) vec4<f32> {
    var alpha = textureSample(tex0, tex_sampler, in.uv0).a * draw.base_color.a;
    if (draw.flags.x > 0.5 && draw.flags.x <= 1.5) {
        alpha = 1.0;
    }
    if (draw.flags.y > 0.5 && alpha < draw.flags.z) {
        discard;
    }
    return vec4<f32>(0.0);
}

// Alpha-cutout entry point used strictly by `cutout_pipeline` (`alpha_cutout == true`): all
// implicit-derivative texture fetches & screen-space derivatives run in uniform control flow
// before `discard`, while 27-tap CSM shadows (`textureSampleCompareLevel`) run strictly AFTER.
@fragment
fn fs_main_cutout(in: VsOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    let s0 = textureSample(tex0, tex_sampler, in.uv0);
    var surface = s0.rgb * draw.base_color.rgb;
    var alpha = s0.a * draw.base_color.a;

    if (draw.flags.x > 1.5) {
        let s1 = textureSample(tex1, tex_sampler, in.uv1);
        let w = clamp(in.color.a, 0.0, 1.0);
        surface = mix(surface, s1.rgb * draw.base_color.rgb, w);
    } else if (draw.flags.x > 0.5) {
        let s1 = textureSample(tex1, tex_sampler, in.uv1);
        let w = clamp(s1.a * in.color.a, 0.0, 1.0);
        surface = mix(surface, s1.rgb, w);
        alpha = 1.0;
    }

    let btb_mode = u32(draw.extra.w + 0.5);
    var s2 = vec4<f32>(1.0);
    var s3 = vec4<f32>(0.0);
    var dpx = vec3<f32>(0.0);
    var dpy = vec3<f32>(0.0);
    var duvx = vec2<f32>(0.0);
    var duvy = vec2<f32>(0.0);
    if (btb_mode == 1u || btb_mode == 3u) {
        s2 = textureSample(tex2, tex_sampler, in.uv2);
        dpx = dpdx(in.world_pos);
        dpy = dpdy(in.world_pos);
        duvx = dpdx(in.uv2);
        duvy = dpdy(in.uv2);
    } else if (btb_mode == 4u || btb_mode == 5u) {
        s2 = textureSample(tex2, tex_sampler, in.uv2);
    }
    if (btb_mode == 2u || btb_mode == 3u || btb_mode == 4u || btb_mode == 5u) {
        s3 = textureSample(tex3, tex_sampler, in.uv3);
    }

    let wear_flags = u32(draw.inst_flags.w + 0.5);
    var wear_mud_a = 0.0;
    var wear_mud_b = 0.0;
    var wear_gloss_a = 1.0;
    var wear_scrape = vec4<f32>(0.0);
    var wear_glass = vec4<f32>(0.0);
    if ((wear_flags & 1u) != 0u) {
        let mud_s = textureSample(tex1, tex_sampler, in.uv0);
        wear_mud_a = mud_s.a;
        wear_mud_b = mud_s.b;
    } else if ((wear_flags & 8192u) != 0u) {
        wear_gloss_a = textureSample(tex1, tex_sampler, in.uv0).a;
    }
    if ((wear_flags & 2u) != 0u) {
        wear_scrape = textureSample(tex2, tex_sampler, in.uv0);
    }
    if ((wear_flags & 4u) != 0u) {
        wear_glass = sample_car_glass_cracks(in.uv1, in.uv2, wear_flags);
    }
    if ((wear_flags & 64u) != 0u) {
        s3 = textureSample(tex3, tex_sampler, in.uv0);
    }

    if (draw.flags.y > 0.5 && alpha < draw.flags.z) {
        discard;
    }

    return shade_surface(
        in,
        is_front,
        s0,
        s2,
        s3,
        surface,
        alpha,
        dpx,
        dpy,
        duvx,
        duvy,
        wear_flags,
        wear_mud_a,
        wear_mud_b,
        wear_gloss_a,
        wear_scrape,
        wear_glass,
    );
}

// Depth-only Z-write pass (`HedgeHog3D.dll!0x10028ed0` ClipPlanes & `0x10074ad0` `pc_e_premove`),
// paired with `ColorWrites::empty()` so hardware drops color output while writing reversed-Z depth.
@fragment
fn fs_depth_only() -> @location(0) vec4<f32> {
    return vec4<f32>(0.0);
}
