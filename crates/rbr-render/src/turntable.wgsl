// Isolated 3D Car Turntable Studio Shader (`turntable.wgsl`)
// - Overhead 512x512 key-light shadow pass (`vs_shadow`, `fs_shadow_cutout`)
// - Studio cyclorama backdrop (`vs_backdrop`, `fs_backdrop`)
// - 3-point softbox lighting, Schlick Fresnel studio reflections, mirrored plinth reflection,
//   soft chassis/tyre contact AO, live headlamp floor cone, and GT-Filmic tone mapping (`vs_mesh`, `fs_mesh`)
// - Screen-space composite overlay with motorsport bevel border (`vs_overlay`, `fs_overlay`)

struct TurntableFrame {
    view_proj: mat4x4<f32>,
    shadow_vp: mat4x4<f32>,
    // xyz = camera world pos, w = reflection clip radius (2.88 m)
    camera_pos: vec4<f32>,
    // x = car half_width, y = car half_length, z = headlights_on (0/1), w = car_yaw_rad
    car_box: vec4<f32>,
    // xy = LF world xz, zw = RF world xz
    wheel_xz_01: vec4<f32>,
    // xy = LB world xz, zw = RB world xz
    wheel_xz_23: vec4<f32>,
    // xyz = world left headlamp anchor, w = 1 if active
    headlight_l: vec4<f32>,
    // xyz = world right headlamp anchor, w = 1 if active
    headlight_r: vec4<f32>,
    // xyz = world forward dir (-Z rotated by yaw), w = plinth radius (2.95 m)
    headlight_fwd: vec4<f32>,
    models: array<mat4x4<f32>, 64>,
};

struct TurntableDraw {
    // x = alpha_cutoff, y = material_kind (1=car, 2=plinth, 3=mirror_glass), z = slot, w = shininess
    params: vec4<f32>,
    // x = emissive_boost, y = is_reflection (0/1), z = headlight_active (0/1), w = alpha_mul
    extra: vec4<f32>,
    base_tint: vec4<f32>,
};

@group(0) @binding(0) var<uniform> frame: TurntableFrame;
@group(0) @binding(1) var t_shadow: texture_depth_2d;
@group(0) @binding(2) var s_shadow: sampler_comparison;

@group(1) @binding(0) var<uniform> draw: TurntableDraw;

@group(2) @binding(0) var t_tex0: texture_2d<f32>;
@group(2) @binding(1) var s_tex: sampler;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv0: vec2<f32>,
    @location(4) uv1: vec2<f32>,
    @location(5) uv2: vec2<f32>,
    @location(6) uv3: vec2<f32>,
};

// ---- 1. Overhead Key Shadow Pass ----

struct ShadowVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv0: vec2<f32>,
};

@vertex
fn vs_shadow(in: VsIn) -> ShadowVsOut {
    let slot = min(u32(draw.params.z + 0.5), 63u);
    let world_p = (frame.models[slot] * vec4<f32>(in.position, 1.0)).xyz;
    var out: ShadowVsOut;
    out.clip_pos = frame.shadow_vp * vec4<f32>(world_p, 1.0);
    out.uv0 = in.uv0;
    return out;
}

@fragment
fn fs_shadow_cutout(in: ShadowVsOut) {
    let a = textureSample(t_tex0, s_tex, in.uv0).a;
    if (draw.params.x > 0.0 && a < draw.params.x) {
        discard;
    }
}

// ---- 2. Fullscreen Studio Cyclorama Backdrop ----

struct BackdropVsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_backdrop(@builtin(vertex_index) vid: u32) -> BackdropVsOut {
    var pos = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let p = pos[vid];
    var out: BackdropVsOut;
    out.pos = vec4<f32>(p, 0.9999, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

fn uchimura_1d(x_in: f32) -> f32 {
    let x = max(x_in, 0.0);
    let p = 1.0;
    let a = 1.0;
    let m = 0.22;
    let l = 0.4;
    let c = 1.18;
    let l0 = ((p - m) * l) / a;
    let s0 = m + l0;
    let s1 = m + a * l0;
    let c2 = (a * p) / (p - s1);
    let cp = -c2 / p;
    let w0 = 1.0 - smoothstep(0.0, m, x);
    let w2 = step(m + l0, x);
    let w1 = 1.0 - w0 - w2;
    let toe = select(0.0, m * pow(max(x / m, 1e-6), c), x > 0.0);
    let lin = m + a * (x - m);
    let shd = p - (p - s1) * exp(cp * (x - s0));
    return clamp(toe * w0 + lin * w1 + shd * w2, 0.0, 1.0);
}

fn tonemap_gt_filmic(hdr: vec3<f32>) -> vec3<f32> {
    let c = max(hdr, vec3<f32>(0.0));
    var mapped = vec3<f32>(uchimura_1d(c.r), uchimura_1d(c.g), uchimura_1d(c.b));
    let peak = max(c.r, max(c.g, c.b));
    if (peak > 1.0) {
        let desat = (peak - 1.0) / (peak + 4.5);
        mapped = mix(mapped, vec3<f32>(uchimura_1d(peak)), desat);
    }
    return mapped;
}

@fragment
fn fs_backdrop(in: BackdropVsOut) -> @location(0) vec4<f32> {
    let u = in.uv.x;
    let v = in.uv.y;
    let top_col = vec3<f32>(0.016, 0.023, 0.038);
    let mid_col = vec3<f32>(0.048, 0.068, 0.105);
    let bot_col = vec3<f32>(0.014, 0.018, 0.026);

    let horizon = exp(-pow((v - 0.56) * 3.4, 2.0));
    let base = mix(mix(top_col, bot_col, smoothstep(0.0, 1.0, v)), mid_col, horizon * 0.85);

    // Subtle overhead studio softbox glow centered behind the car silhouette
    let dx = (u - 0.5) * 1.45;
    let dy = (v - 0.28) * 2.1;
    let softbox = exp(-(dx * dx + dy * dy) * 2.2) * 0.11;
    let glow_col = vec3<f32>(0.78, 0.88, 1.0) * softbox;

    let mapped = tonemap_gt_filmic((base + glow_col) * 1.15);
    return vec4<f32>(mapped, 1.0);
}

// ---- 3. Studio Car, Mirrored Reflection & Brushed Turntable Plinth ----

struct MeshVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv0: vec2<f32>,
};

@vertex
fn vs_mesh(in: VsIn) -> MeshVsOut {
    let slot = min(u32(draw.params.z + 0.5), 63u);
    let model = frame.models[slot];
    var world_p = (model * vec4<f32>(in.position, 1.0)).xyz;

    // Exact cofactor normal transform (`sign(det) * cof(M)`) matching `shader.wgsl`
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

    // Mirror pass reflects geometry across the turntable plinth plane (`y = 0`)
    if (draw.extra.y > 0.5) {
        world_p.y = -world_p.y;
        world_n.y = -world_n.y;
    }

    var out: MeshVsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(world_p, 1.0);
    out.world_pos = world_p;
    out.world_normal = world_n;
    out.color = in.color;
    out.uv0 = in.uv0;
    return out;
}

fn sample_studio_shadow_pcf(world_pos: vec3<f32>, world_n: vec3<f32>) -> f32 {
    let key_dir = normalize(vec3<f32>(0.44, 0.85, -0.34));
    let biased = world_pos + world_n * 0.012 + key_dir * 0.015;
    let clip = frame.shadow_vp * vec4<f32>(biased, 1.0);
    let ndc = clip.xyz / max(clip.w, 1e-5);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    if (uv.x < 0.002 || uv.x > 0.998 || uv.y < 0.002 || uv.y > 0.998 || ndc.z <= 0.0 || ndc.z >= 1.0) {
        return 1.0;
    }
    let texel = 1.0 / 512.0;
    let z_ref = clamp(ndc.z - 0.0018, 0.0, 1.0);
    var sum = 0.0;
    for (var dy: i32 = -1; dy <= 1; dy = dy + 1) {
        for (var dx: i32 = -1; dx <= 1; dx = dx + 1) {
            sum += textureSampleCompareLevel(
                t_shadow,
                s_shadow,
                uv + vec2<f32>(f32(dx), f32(dy)) * texel,
                z_ref,
            );
        }
    }
    return sum * (1.0 / 9.0);
}

fn eval_studio_env(refl: vec3<f32>) -> vec3<f32> {
    let r = normalize(refl);
    // Two crisp overhead automotive studio softbox strips + subtle cool horizon band
    let up = max(r.y, 0.0);
    let strip_a = smoothstep(0.58, 0.86, dot(r, normalize(vec3<f32>(0.36, 0.88, -0.30))));
    let strip_b = smoothstep(0.62, 0.90, dot(r, normalize(vec3<f32>(-0.52, 0.78, -0.34))));
    let rim_band = smoothstep(0.66, 0.92, dot(r, normalize(vec3<f32>(-0.18, 0.44, 0.88))));
    let horizon_band = exp(-pow((r.y - 0.06) * 7.5, 2.0)) * 0.24;
    let sky_grad = mix(vec3<f32>(0.05, 0.065, 0.095), vec3<f32>(0.18, 0.22, 0.29), up);
    return sky_grad
        + vec3<f32>(1.35, 1.32, 1.26) * strip_a
        + vec3<f32>(0.82, 0.92, 1.12) * strip_b
        + vec3<f32>(0.72, 0.80, 0.94) * rim_band * 0.75
        + vec3<f32>(0.42, 0.54, 0.72) * horizon_band;
}

fn eval_headlamp_cone(p_xz: vec2<f32>, lamp_pos: vec3<f32>, fwd_xz: vec2<f32>) -> f32 {
    let to_p = p_xz - lamp_pos.xz;
    let dist_fwd = dot(to_p, fwd_xz);
    if (dist_fwd < -0.15 || dist_fwd > 4.2) {
        return 0.0;
    }
    let lat = abs(to_p.x * (-fwd_xz.y) + to_p.y * fwd_xz.x);
    let beam_half_w = 0.24 + max(dist_fwd, 0.0) * 0.34;
    let lat_fall = 1.0 - smoothstep(beam_half_w * 0.35, beam_half_w, lat);
    let fwd_fall = smoothstep(-0.15, 0.25, dist_fwd) * (1.0 - smoothstep(0.45, 3.6, dist_fwd));
    return lat_fall * fwd_fall;
}

@fragment
fn fs_mesh(in: MeshVsOut) -> @location(0) vec4<f32> {
    let kind = draw.params.y;
    let is_refl = draw.extra.y > 0.5;
    let n = normalize(in.world_normal);
    let v = normalize(frame.camera_pos.xyz - in.world_pos);
    let ndotv = max(dot(n, v), 0.001);

    // Clip mirrored reflection strictly to below-floor & inside plinth disc
    if (is_refl) {
        if (in.world_pos.y > 0.002 || length(in.world_pos.xz) > frame.camera_pos.w) {
            discard;
        }
    }

    let tex = textureSample(t_tex0, s_tex, in.uv0);

    // ---- Studio Circular Plinth + Surround Floor ----
    if (kind > 1.5 && kind < 2.5) {
        let r = length(in.world_pos.xz);
        let plinth_r = frame.headlight_fwd.w;
        let in_plinth = r <= plinth_r;

        // Subtle concentric brushed slate texture + radial rotation ticks
        let brush = sin(r * 52.0) * 0.008 + sin(r * 19.0) * 0.005;
        let angle = atan2(in.world_pos.z, in.world_pos.x) - frame.car_box.w;
        let ticks = smoothstep(0.96, 1.0, cos(angle * 24.0))
            * smoothstep(2.60, 2.66, r)
            * (1.0 - smoothstep(2.74, 2.78, r));

        var albedo = vec3<f32>(0.022, 0.026, 0.034);
        var alpha = 1.0;
        var emissive = vec3<f32>(0.0);

        if (in_plinth) {
            // Polished dark slate interior disc (alpha = 0.85 lets mirrored car reflect through)
            let slate = vec3<f32>(0.048, 0.056, 0.072) + vec3<f32>(brush);
            let inner_grad = mix(slate * 1.18, slate * 0.86, clamp(r / plinth_r, 0.0, 1.0));
            let rim_band = smoothstep(plinth_r - 0.14, plinth_r - 0.06, r);
            let metallic_rim = vec3<f32>(0.22, 0.25, 0.30);
            albedo = mix(inner_grad, metallic_rim, rim_band);
            albedo += vec3<f32>(0.16, 0.22, 0.30) * ticks * 0.45;

            // Crisp rally accent LED ring just inside metallic outer bevel
            let led_ring = exp(-pow((r - (plinth_r - 0.14)) / 0.022, 2.0));
            let accent_col = select(
                vec3<f32>(0.26, 0.72, 1.0),
                vec3<f32>(1.0, 0.56, 0.16),
                frame.car_box.z > 0.5,
            );
            emissive += accent_col * led_ring * 0.75;
            alpha = mix(0.84, 1.0, rim_band);
        } else {
            // Smooth studio floor falloff around the circular plinth
            let edge_shadow = smoothstep(plinth_r, plinth_r + 0.35, r);
            albedo = mix(vec3<f32>(0.010, 0.013, 0.018), vec3<f32>(0.024, 0.030, 0.042), edge_shadow);
            let far_fade = 1.0 - smoothstep(3.2, 6.2, r);
            albedo *= mix(0.65, 1.0, far_fade);
        }

        // Overhead key shadow map + analytical chassis & 4-wheel contact AO
        let shadow_vis = sample_studio_shadow_pcf(in.world_pos, vec3<f32>(0.0, 1.0, 0.0));

        // Rotate floor point into car-local XZ to evaluate soft under-body rounded-box AO
        let cy = cos(frame.car_box.w);
        let sy = sin(frame.car_box.w);
        let px = in.world_pos.x;
        let pz = in.world_pos.z;
        let local_x = px * cy - pz * sy;
        let local_z = px * sy + pz * cy;
        let q = abs(vec2<f32>(local_x, local_z)) - vec2<f32>(frame.car_box.x * 0.92, frame.car_box.y * 0.92);
        let box_d = length(max(q, vec2<f32>(0.0))) + min(max(q.x, q.y), 0.0);
        let body_ao = mix(0.24, 1.0, smoothstep(-0.18, 0.58, box_d));

        // 4 tight tyre contact shadow ellipses right where rubber meets the plinth
        let d0 = length(in.world_pos.xz - frame.wheel_xz_01.xy);
        let d1 = length(in.world_pos.xz - frame.wheel_xz_01.zw);
        let d2 = length(in.world_pos.xz - frame.wheel_xz_23.xy);
        let d3 = length(in.world_pos.xz - frame.wheel_xz_23.zw);
        let w_min = min(min(d0, d1), min(d2, d3));
        let wheel_ao = mix(0.14, 1.0, smoothstep(0.12, 0.44, w_min));

        let total_vis = mix(0.32, 1.0, shadow_vis) * body_ao * wheel_ao;

        // Subtle overhead softbox specular sheen on the circular plinth
        let r_vec = reflect(-v, vec3<f32>(0.0, 1.0, 0.0));
        let fres = 0.04 + 0.35 * pow(1.0 - ndotv, 4.0);
        let env_spec = eval_studio_env(r_vec) * fres * select(0.12, 0.42, in_plinth);

        // Live headlamp warm floor spill cone ahead of the car when headlights are ON
        var head_spill = vec3<f32>(0.0);
        if (frame.car_box.z > 0.5) {
            let fwd_xz = normalize(frame.headlight_fwd.xz);
            let c_l = eval_headlamp_cone(in.world_pos.xz, frame.headlight_l.xyz, fwd_xz);
            let c_r = eval_headlamp_cone(in.world_pos.xz, frame.headlight_r.xyz, fwd_xz);
            head_spill = vec3<f32>(1.15, 1.02, 0.78) * (c_l + c_r) * 0.42;
        }

        let lit = albedo * (1.28 * total_vis + 0.14) + env_spec * total_vis + emissive + head_spill;
        return vec4<f32>(tonemap_gt_filmic(lit), alpha);
    }

    // ---- Car Geometry & Mirrored Reflection ----
    if (draw.params.x > 0.0 && tex.a < draw.params.x) {
        discard;
    }

    var base_rgb = tex.rgb * in.color.rgb * draw.base_tint.rgb;
    var final_alpha = clamp(tex.a * in.color.a * draw.base_tint.a * draw.extra.w, 0.0, 1.0);
    var shininess = clamp(draw.params.w, 0.0, 1.0);

    // Interior rearview mirror glass renders as sleek dark neutral studio glass
    if (kind > 2.5) {
        base_rgb = vec3<f32>(0.05, 0.065, 0.085);
        shininess = 0.92;
        final_alpha = 0.95;
    }

    // 3-point automotive studio lights
    let key_dir = normalize(vec3<f32>(0.44, 0.85, -0.34));
    let fill_dir = normalize(vec3<f32>(-0.68, 0.42, -0.52));
    let rim_dir = normalize(vec3<f32>(-0.22, 0.55, 0.82));

    let shadow_vis = select(sample_studio_shadow_pcf(in.world_pos, n), 1.0, is_refl);
    let ndl_key = max(dot(n, key_dir), 0.0);
    let ndl_fill = max(dot(n, fill_dir), 0.0);
    let ndl_rim = max(dot(n, rim_dir), 0.0);

    let hemi = mix(vec3<f32>(0.11, 0.12, 0.15), vec3<f32>(0.25, 0.28, 0.34), n.y * 0.5 + 0.5);
    let diffuse = base_rgb * (
        hemi
        + vec3<f32>(1.36, 1.31, 1.22) * (ndl_key * mix(0.28, 1.0, shadow_vis))
        + vec3<f32>(0.42, 0.49, 0.60) * ndl_fill
        + vec3<f32>(0.54, 0.62, 0.74) * ndl_rim
    );

    // Clearcoat specular + Schlick Fresnel studio softbox sweep
    let h_key = normalize(key_dir + v);
    let h_rim = normalize(rim_dir + v);
    let spec_pow = mix(12.0, 96.0, shininess);
    let spec_key = pow(max(dot(n, h_key), 0.0), spec_pow) * (0.20 + 0.85 * shininess) * shadow_vis;
    let spec_rim = pow(max(dot(n, h_rim), 0.0), 36.0) * (0.14 + 0.42 * shininess);

    let f0 = mix(0.025, 0.09, shininess);
    let fresnel = f0 + (1.0 - f0) * pow(1.0 - ndotv, 5.0);
    let env_refl = eval_studio_env(reflect(-v, n)) * fresnel * (0.12 + 0.92 * shininess);

    // Live emissive boost for lit headlights / taillights
    var emissive = vec3<f32>(0.0);
    if (draw.extra.x > 0.0) {
        let boost = draw.extra.x;
        emissive = base_rgb * boost * 1.45 + vec3<f32>(1.0, 0.95, 0.82) * boost * 0.30;
    }

    var hdr = diffuse
        + vec3<f32>(1.15, 1.12, 1.06) * spec_key
        + vec3<f32>(0.80, 0.88, 1.0) * spec_rim
        + env_refl
        + emissive;

    // Soft vertical fade on mirrored plinth reflection
    if (is_refl) {
        let fade = exp(in.world_pos.y * 1.55) * 0.82;
        hdr *= fade;
    }

    let mapped = tonemap_gt_filmic(hdr);
    return vec4<f32>(mapped, final_alpha);
}

// ---- 4. Screen-Space Viewport Composite Quad ----

struct TurntableOverlayUniform {
    // [x_ndc_min, y_ndc_min, x_ndc_max, y_ndc_max]
    rect_ndc: vec4<f32>,
    // [encode_srgb, hovered, aspect, 0.0]
    params: vec4<f32>,
};

@group(0) @binding(0) var t_rtt: texture_2d<f32>;
@group(0) @binding(1) var s_rtt: sampler;
@group(0) @binding(2) var<uniform> u_ov: TurntableOverlayUniform;

struct OvVsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_overlay(@builtin(vertex_index) vid: u32) -> OvVsOut {
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 1.0),
    );
    let c = corners[vid];
    let x = mix(u_ov.rect_ndc.x, u_ov.rect_ndc.z, c.x);
    let y = mix(u_ov.rect_ndc.w, u_ov.rect_ndc.y, c.y);
    var out: OvVsOut;
    out.pos = vec4<f32>(x, y, 0.0, 1.0);
    out.uv = c;
    return out;
}

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

@fragment
fn fs_overlay(in: OvVsOut) -> @location(0) vec4<f32> {
    let encode_srgb = u_ov.params.x > 0.5;
    let hovered = u_ov.params.y > 0.5;
    let aspect = max(u_ov.params.z, 0.5);

    var rgb = textureSampleLevel(t_rtt, s_rtt, in.uv, 0.0).rgb;

    // Gentle studio edge vignette
    let centered = (in.uv - vec2<f32>(0.5)) * 2.0;
    let vig = 1.0 - 0.12 * dot(centered, centered);
    rgb *= clamp(vig, 0.80, 1.0);

    // Crisp 1.5px inner bevel border (rally amber-cyan highlight on hover)
    let bx = 0.004 / aspect;
    let by = 0.006;
    if (in.uv.x < bx || in.uv.x > 1.0 - bx || in.uv.y < by || in.uv.y > 1.0 - by) {
        let rim = select(vec3<f32>(0.14, 0.18, 0.24), vec3<f32>(0.92, 0.60, 0.14), hovered);
        rgb = mix(rgb, rim, 0.85);
    }

    if (encode_srgb) {
        rgb = vec3<f32>(
            linear_to_srgb_1d(rgb.r),
            linear_to_srgb_1d(rgb.g),
            linear_to_srgb_1d(rgb.b),
        );
    }
    return vec4<f32>(rgb, 1.0);
}
