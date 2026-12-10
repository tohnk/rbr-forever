// Provenance: rbr_sse_non4gb:0x005df2e0, rbr_sse_non4gb:0x005ecc30, rbr_sse_non4gb:0x005ed100, rbr_sse_non4gb:0x005ee360, rbr_sse_non4gb:0x005f0320, rbr_sse_non4gb:0x005f05e0, rbr_sse_non4gb:0x005f0de0

struct FrameUniform {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    shadow_view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    sun_dir: vec4<f32>,
    ambient_color: vec4<f32>,
    diffuse_color: vec4<f32>,
    fog_color: vec4<f32>,
    fog_params: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    shadow_params: vec4<f32>,
    weather_params: vec4<f32>,
    headlight_pos_l: vec4<f32>,
    headlight_dir_l: vec4<f32>,
    headlight_pos_r: vec4<f32>,
    headlight_dir_r: vec4<f32>,
    headlight_color: vec4<f32>,
    headlight_params: vec4<f32>,
    car_wear_mud: vec4<f32>,
    car_window_cracks: vec4<f32>,
    env_params: vec4<f32>,
    models: array<mat4x4<f32>, 64>,
};

@group(0) @binding(0)
var<uniform> frame: FrameUniform;

// Authentic `Textures/particles.dat` + `Textures/splashalpha.tga` sprite array (`128x128 x 14`, `RBR!0x00465760`):
// 0=dust (`br1_smoke_a`), 1=smoke (`mb_tiresmoke_a`), 2=snow_plume (`ar_smoke_a`),
// 3=water_splash (`g_rainsplash`), 4=snowflake (`g_snow01`), 5=skidmarks (`skidmarks.dds` 8-strip),
// 6=splashcolor (`splashcolor.dds`), 7=splashalpha (`Textures/splashalpha.tga` L8->alpha),
// 8=exhaust/steam (`g_fog.dds`), 9=backfire pop (`g_pop.dds`), 10=engine fire (`g_fire_64.dds`),
// 11=debris_a (`g_debris_a.dds`), 12=debris_b (`g_debris_b.dds`), 13=debris_c (`g_debris_c.dds`)
@group(1) @binding(0)
var particle_tex: texture_2d_array<f32>;
@group(1) @binding(1)
var particle_sampler: sampler;

struct EffectVsIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    // x: mode (0=skidmark, 1=dust, 2=tyre_smoke, 3=snow_plume, 4=water_splash, 5=clod, 6=rain_streak, 7=snowflake,
    //          8=water_splash_sheet, 9=g_fog exhaust/steam/soot, 10=g_pop backfire flame, 11=g_fire_64 engine fire,
    //          12..14=g_debris_{a,b,c}, 15=unlit whip antenna quad)
    // y: strip index (0..7) for skidmarks, random seed (0..1) for particles, or scroll time (s) for splash sheets
    @location(3) params: vec2<f32>,
};

struct EffectVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) params: vec2<f32>,
};

@vertex
fn vs_effect(in: EffectVsIn) -> EffectVsOut {
    var out: EffectVsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.world_pos = in.position;
    out.uv = in.uv;
    out.color = in.color;
    out.params = in.params;
    return out;
}

fn eval_particle_beam(
    world_pos: vec3<f32>,
    pos_int: vec4<f32>,
    dir_rng: vec4<f32>,
    outer_cos: f32,
    inner_cos: f32,
) -> f32 {
    if (pos_int.w <= 0.001) {
        return 0.0;
    }
    let to_p = world_pos - pos_int.xyz;
    let dist = length(to_p);
    let range = max(dir_rng.w, 1.0);
    if (dist >= range || dist < 0.20) {
        return 0.0;
    }
    let l_dir = to_p / dist;
    let cos_ang = dot(l_dir, normalize(dir_rng.xyz));
    let cone = smoothstep(outer_cos, inner_cos, cos_ang);
    let atten = (1.0 - smoothstep(range * 0.55, range, dist)) / (1.0 + 0.012 * dist + 0.0022 * dist * dist);
    return cone * atten * pos_int.w * 1.45;
}

@fragment
fn fs_effect(in: EffectVsOut) -> @location(0) vec4<f32> {
    let mode = in.params.x;
    var layer: i32 = 0;
    var sample_uv = in.uv;
    if (mode < 0.5) {
        // Skidmark 8-strip horizontal atlas (`skidmarks.dds`).
        layer = 5;
        let strip = floor(clamp(in.params.y, 0.0, 7.0));
        let u_sub = clamp(in.uv.x, 0.04, 0.96);
        sample_uv = vec2<f32>((strip + u_sub) * 0.125, fract(in.uv.y));
    } else if (mode < 4.5) {
        // Shipped billowing puff / splash sprite with gentle per-particle rotation.
        layer = i32(clamp(floor(mode - 0.5), 0.0, 3.0));
        let ang = (in.params.y - 0.5) * 0.85;
        let c = cos(ang);
        let s = sin(ang);
        let d = in.uv - vec2<f32>(0.5, 0.55);
        sample_uv = clamp(
            vec2<f32>(d.x * c - d.y * s, d.x * s + d.y * c) + vec2<f32>(0.5, 0.55),
            vec2<f32>(0.01),
            vec2<f32>(0.99),
        );
    } else if (mode < 7.5) {
        // Falling snowflake sprite (`g_snow01.dds`) with full spin variation.
        layer = 4;
        let ang = in.params.y * 6.2831853;
        let c = cos(ang);
        let s = sin(ang);
        let d = in.uv - vec2<f32>(0.5);
        sample_uv = clamp(
            vec2<f32>(d.x * c - d.y * s, d.x * s + d.y * c) + vec2<f32>(0.5),
            vec2<f32>(0.01),
            vec2<f32>(0.99),
        );
    } else if (mode < 8.5) {
        // Retail 3D curved water-crossing splash curtain (`RBR!0x005f0de0`):
        // Stage 0 = `splashcolor.dds` (layer 6) scrolling vertically; Stage 1 = `splashalpha.tga` (layer 7).
        layer = 6;
        sample_uv = vec2<f32>(fract(in.uv.x), fract(in.uv.y + in.params.y * 1.4));
    } else if (mode < 14.5) {
        // Car-mounted emitters: 9=g_fog (layer 8), 10=g_pop (layer 9), 11=g_fire_64 (layer 10),
        // 12..14=g_debris_{a,b,c} (layers 11..13), with per-particle spin variation.
        layer = i32(clamp(floor(mode - 0.5), 8.0, 13.0));
        let ang = in.params.y * 6.2831853;
        let c = cos(ang);
        let s = sin(ang);
        let d = in.uv - vec2<f32>(0.5);
        sample_uv = clamp(
            vec2<f32>(d.x * c - d.y * s, d.x * s + d.y * c) + vec2<f32>(0.5),
            vec2<f32>(0.01),
            vec2<f32>(0.99),
        );
    } else {
        // Unlit dynamic roof whip antenna quad (`HedgeHog3D!0x10019000`, `#323232`).
        layer = 8;
        sample_uv = vec2<f32>(0.5);
    }

    // `particle_tex` has 1 mip level (`mip_level_count = 1`), so `textureSampleLevel(..., 0.0)`
    // is exact and valid inside control flow without redundant fetches on non-splash particles.
    let texel = textureSampleLevel(particle_tex, particle_sampler, sample_uv, layer, 0.0);

    let night = clamp(frame.headlight_params.y, 0.0, 1.0);
    let day_scale = mix(1.0, 0.06, smoothstep(0.0, 1.0, night));
    let beam_hit = eval_particle_beam(
            in.world_pos,
            frame.headlight_pos_l,
            frame.headlight_dir_l,
            frame.headlight_color.w,
            frame.headlight_params.x,
        ) + eval_particle_beam(
            in.world_pos,
            frame.headlight_pos_r,
            frame.headlight_dir_r,
            frame.headlight_color.w,
            frame.headlight_params.x,
        );
    let beam_rgb = pow(frame.headlight_color.rgb, vec3<f32>(2.2)) * beam_hit;

    var rgb = pow(clamp(in.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
    var alpha = in.color.a;

    if (mode < 0.5) {
        // Authentic `skidmarks.dds` treaded tyre-track ribbon.
        let edge = 1.0 - abs(in.uv.x * 2.0 - 1.0);
        let soft_edge = smoothstep(0.0, 0.22, edge);
        let tex_a = clamp(texel.a * 1.45, 0.0, 1.0);
        alpha *= soft_edge * tex_a;
        let skid_albedo = mix(rgb, texel.rgb * rgb * 1.55, 0.65);
        rgb = skid_albedo * (day_scale + beam_rgb * 0.85);
    } else if (mode < 4.5) {
        // Authentic `particles.dat` dust (`br1_smoke_a`), tyre smoke (`mb_tiresmoke_a`),
        // snow plume (`ar_smoke_a`), and water splash (`g_rainsplash`).
        let edge_x = smoothstep(0.0, 0.10, sample_uv.x) * smoothstep(1.0, 0.90, sample_uv.x);
        let edge_y = smoothstep(0.0, 0.10, sample_uv.y) * smoothstep(1.0, 0.90, sample_uv.y);
        alpha *= clamp(texel.a * 1.30, 0.0, 1.0) * edge_x * edge_y;

        let d_vec = in.uv * 2.0 - vec2<f32>(1.0);
        let top_lit = clamp(0.58 - d_vec.y * 0.32, 0.28, 1.0);
        let light_tint = (pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.45
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.65 * top_lit) * day_scale
            + beam_rgb * 0.95;
        rgb = mix(rgb, rgb * texel.rgb * 1.35, 0.55) * light_tint;
    } else if (mode < 5.5) {
        // Crisp kicked-up gravel pebble / dirt clod / water droplet speck.
        let d_vec = in.uv * 2.0 - vec2<f32>(1.0);
        let r = length(d_vec);
        alpha *= smoothstep(1.0, 0.52, r);
        let light_tint = (pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.5
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.6) * day_scale
            + beam_rgb;
        rgb *= light_tint;
    } else if (mode < 6.5) {
        // Falling 3D raindrop streak (`RBR!0x005e2850`): slender translucent water filament.
        let across = abs(in.uv.x * 2.0 - 1.0);
        let along = abs(in.uv.y * 2.0 - 1.0);
        let core = smoothstep(1.0, 0.15, across);
        let tip = smoothstep(1.0, 0.25, along);
        alpha *= core * tip;
        let rain_base = mix(pow(frame.fog_color.rgb, vec3<f32>(2.2)), vec3<f32>(0.92, 0.96, 1.0), 0.55);
        rgb = rain_base * max(day_scale, 0.14) + beam_rgb * 1.25;
    } else if (mode < 7.5) {
        // Swirling 3D falling snowflake (`g_snow01.dds`, `RBR!0x005e2850`).
        let d_vec = in.uv * 2.0 - vec2<f32>(1.0);
        let r = length(d_vec);
        let radial = smoothstep(1.0, 0.20, r);
        alpha *= max(texel.a, radial * 0.75) * radial;
        let flake_base = mix(pow(frame.fog_color.rgb, vec3<f32>(2.2)), vec3<f32>(0.98, 0.99, 1.0), 0.72);
        rgb = flake_base * max(day_scale, 0.16) + beam_rgb * 1.15;
    } else if (mode < 8.5) {
        // Retail twin-curtain 3D water-crossing splash sheet (`RBR!0x005f0de0`, `0x005f05e0`):
        // `SplashColor.dds` (layer 6) modulated by ambient/sun + headlights, masked by `SplashAlpha.tga` (layer 7).
        // `decode_tga_rgba8` already flipped bottom-up TGA to top-down (`v=0` wispy outer tip, `v~0.7` solid base).
        let alpha_uv = vec2<f32>(
            fract(in.uv.x + in.params.y * 0.9),
            clamp(in.uv.y, 0.01, 0.99),
        );
        let splash_a = textureSampleLevel(particle_tex, particle_sampler, alpha_uv, 7, 0.0).a;
        alpha *= splash_a;
        let light_tint = (pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.50
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.62) * day_scale
            + beam_rgb * 1.10;
        rgb = rgb * texel.rgb * light_tint + beam_rgb * 0.25;
    } else if (mode < 9.5) {
        // Soft `g_fog.dds` puff (exhaust smoke, dark soot, radiator steam, debris dust).
        let edge_x = smoothstep(0.0, 0.08, sample_uv.x) * smoothstep(1.0, 0.92, sample_uv.x);
        let edge_y = smoothstep(0.0, 0.08, sample_uv.y) * smoothstep(1.0, 0.92, sample_uv.y);
        alpha *= clamp(texel.a * 1.25, 0.0, 1.0) * edge_x * edge_y;
        let light_tint = (pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.48
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.62) * day_scale
            + beam_rgb * 0.95;
        rgb = mix(rgb, rgb * texel.rgb * 1.35, 0.5) * light_tint;
    } else if (mode < 11.5) {
        // Self-emissive unlit flame (`g_pop.dds` ALS backfire & `g_fire_64.dds` engine bay fire).
        let edge_x = smoothstep(0.0, 0.06, sample_uv.x) * smoothstep(1.0, 0.94, sample_uv.x);
        let edge_y = smoothstep(0.0, 0.06, sample_uv.y) * smoothstep(1.0, 0.94, sample_uv.y);
        alpha *= clamp(texel.a * 1.35, 0.0, 1.0) * edge_x * edge_y;
        rgb = clamp(rgb * texel.rgb * 2.4, vec3<f32>(0.0), vec3<f32>(1.0));
    } else if (mode < 14.5) {
        // Spinning solid crash debris shards (`g_debris_{a,b,c}.dds`, `RBR!0x005df5f0`).
        alpha *= step(0.18, texel.a);
        let light_tint = (pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.55
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.68) * day_scale
            + beam_rgb;
        rgb = rgb * texel.rgb * light_tint;
    } else {
        // Unlit dynamic roof whip antenna quad (`HedgeHog3D!0x10019000`, `#323232` with smooth edge AA).
        let across = abs(in.uv.x * 2.0 - 1.0);
        alpha *= smoothstep(1.0, 0.35, across);
        rgb *= max(day_scale, 0.25);
    }

    if (alpha < 0.01) {
        discard;
    }

    // Match main scene atmospheric distance fog (including night fog darkening) with direct LDR saturate.
    let dist = length(in.world_pos - frame.eye_pos.xyz);
    let fog_start = frame.fog_color.w;
    let fog_end = frame.fog_params.x;
    let fog_max = clamp(frame.fog_params.y, 0.18, 0.92);
    let fog_factor = clamp((dist - fog_start) / max(fog_end - fog_start, 1.0), 0.0, 1.0) * fog_max;
    let fog_lin = mix(
        pow(frame.fog_color.rgb, vec3<f32>(2.2)),
        vec3<f32>(0.008, 0.012, 0.022),
        smoothstep(0.15, 1.0, night),
    );
    var out_rgb: vec3<f32>;
    if (mode >= 9.5 && mode < 11.5) {
        // Additive flames (`BLEND_ADD` in `PS_British.ini` for `g_pop`/`g_fire_64`): attenuate
        // brightness by distance fog instead of mixing toward daytime fog color.
        out_rgb = clamp(rgb * (1.0 - fog_factor), vec3<f32>(0.0), vec3<f32>(1.0));
    } else {
        out_rgb = clamp(mix(rgb, fog_lin, fog_factor), vec3<f32>(0.0), vec3<f32>(1.0));
    }
    if (frame.sun_dir.w > 0.5) {
        out_rgb = vec3<f32>(
            select(1.055 * pow(max(out_rgb.r, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * out_rgb.r, out_rgb.r <= 0.0031308),
            select(1.055 * pow(max(out_rgb.g, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * out_rgb.g, out_rgb.g <= 0.0031308),
            select(1.055 * pow(max(out_rgb.b, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * out_rgb.b, out_rgb.b <= 0.0031308),
        );
    }
    return vec4<f32>(out_rgb, clamp(alpha, 0.0, 0.92));
}
