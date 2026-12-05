// Post-processing shaders: Jimenez dual-filter multipass bloom (Karis prefilter + 13-tap
// downsample + 9-tap 3x3 tent upsample) and Gran Turismo / Uchimura (2017) filmic tone mapping
// with highlight-only incandescent desaturation.

struct PostProcessUniform {
    // x = exposure, y = bloom_intensity, z = threshold, w = knee
    bloom_a: vec4<f32>,
    // x = scatter, y = encode_srgb (0.0 for *Srgb target, 1.0 for non-sRGB target),
    // z = dof_focus_dist_m, w = dof_strength (0.0..1.0)
    bloom_b: vec4<f32>,
    // x = near_plane, y = far_plane, z = max_blur_px, w = unused
    dof_c: vec4<f32>,
};

@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var linear_samp: sampler;
@group(0) @binding(2) var<uniform> u_pp: PostProcessUniform;

@group(1) @binding(0) var bloom_tex: texture_2d<f32>;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_fullscreen(@builtin(vertex_index) vid: u32) -> VsOut {
    var pos = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let p = pos[vid];
    var out: VsOut;
    out.clip_pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

fn luma_709(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

fn karis_weight(c: vec3<f32>) -> f32 {
    return 1.0 / (1.0 + luma_709(c));
}

fn bright_pass(raw: vec3<f32>, threshold: f32, knee: f32) -> vec3<f32> {
    let c = clamp(raw, vec3<f32>(0.0), vec3<f32>(16.0));
    let br = max(c.r, max(c.g, c.b));
    let soft = clamp(br - threshold + knee, 0.0, 2.0 * knee);
    let contrib = max((soft * soft) / max(4.0 * knee, 1e-5), br - threshold) / max(br, 1e-5);
    return c * max(contrib, 0.0);
}

// 13-tap overlapping 5-box downsample with Karis average + soft-knee bright pass
// (eliminates subpixel specular/wet-road fireflies while preserving smooth lamp halos).
@fragment
fn fs_bloom_prefilter(in: VsOut) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(max(textureDimensions(src_tex), vec2<u32>(1u)));
    let t = vec2<f32>(1.0) / dims;
    let uv = in.uv;
    let thr = u_pp.bloom_a.z;
    let knee = u_pp.bloom_a.w;

    let a = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-2.0, -2.0) * t, 0.0).rgb, thr, knee);
    let b = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 0.0, -2.0) * t, 0.0).rgb, thr, knee);
    let c = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 2.0, -2.0) * t, 0.0).rgb, thr, knee);
    let d = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0, -1.0) * t, 0.0).rgb, thr, knee);
    let e = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0, -1.0) * t, 0.0).rgb, thr, knee);
    let f = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-2.0,  0.0) * t, 0.0).rgb, thr, knee);
    let g = bright_pass(textureSampleLevel(src_tex, linear_samp, uv, 0.0).rgb, thr, knee);
    let h = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 2.0,  0.0) * t, 0.0).rgb, thr, knee);
    let i = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0,  1.0) * t, 0.0).rgb, thr, knee);
    let j = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0,  1.0) * t, 0.0).rgb, thr, knee);
    let k = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-2.0,  2.0) * t, 0.0).rgb, thr, knee);
    let l = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 0.0,  2.0) * t, 0.0).rgb, thr, knee);
    let m = bright_pass(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 2.0,  2.0) * t, 0.0).rgb, thr, knee);

    let box0 = (d + e + i + j) * 0.25;
    let box1 = (a + b + f + g) * 0.25;
    let box2 = (b + c + g + h) * 0.25;
    let box3 = (f + g + k + l) * 0.25;
    let box4 = (g + h + l + m) * 0.25;

    let w0 = karis_weight(box0) * 0.5;
    let w1 = karis_weight(box1) * 0.125;
    let w2 = karis_weight(box2) * 0.125;
    let w3 = karis_weight(box3) * 0.125;
    let w4 = karis_weight(box4) * 0.125;
    let wsum = max(w0 + w1 + w2 + w3 + w4, 1e-5);

    let res = (box0 * w0 + box1 * w1 + box2 * w2 + box3 * w3 + box4 * w4) / wsum;
    return vec4<f32>(max(res, vec3<f32>(0.0)), 1.0);
}

// Standard 13-tap energy-preserving Jimenez downsample between bloom pyramid mips.
@fragment
fn fs_bloom_downsample(in: VsOut) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(max(textureDimensions(src_tex), vec2<u32>(1u)));
    let t = vec2<f32>(1.0) / dims;
    let uv = in.uv;

    let a = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-2.0, -2.0) * t, 0.0).rgb;
    let b = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 0.0, -2.0) * t, 0.0).rgb;
    let c = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 2.0, -2.0) * t, 0.0).rgb;
    let d = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0, -1.0) * t, 0.0).rgb;
    let e = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0, -1.0) * t, 0.0).rgb;
    let f = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-2.0,  0.0) * t, 0.0).rgb;
    let g = textureSampleLevel(src_tex, linear_samp, uv, 0.0).rgb;
    let h = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 2.0,  0.0) * t, 0.0).rgb;
    let i = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0,  1.0) * t, 0.0).rgb;
    let j = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0,  1.0) * t, 0.0).rgb;
    let k = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-2.0,  2.0) * t, 0.0).rgb;
    let l = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 0.0,  2.0) * t, 0.0).rgb;
    let m = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 2.0,  2.0) * t, 0.0).rgb;

    let box0 = (d + e + i + j) * 0.25;
    let box1 = (a + b + f + g) * 0.25;
    let box2 = (b + c + g + h) * 0.25;
    let box3 = (f + g + k + l) * 0.25;
    let box4 = (g + h + l + m) * 0.25;

    let res = box0 * 0.5 + (box1 + box2 + box3 + box4) * 0.125;
    return vec4<f32>(max(res, vec3<f32>(0.0)), 1.0);
}

// 9-tap 3x3 tent filter upsample, hardware-blended additively (One + One) into the target mip.
@fragment
fn fs_bloom_upsample(in: VsOut) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(max(textureDimensions(src_tex), vec2<u32>(1u)));
    let t = vec2<f32>(1.0) / dims;
    let uv = in.uv;

    let s0 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0, -1.0) * t, 0.0).rgb;
    let s1 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 0.0, -1.0) * t, 0.0).rgb * 2.0;
    let s2 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0, -1.0) * t, 0.0).rgb;
    let s3 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0,  0.0) * t, 0.0).rgb * 2.0;
    let s4 = textureSampleLevel(src_tex, linear_samp, uv, 0.0).rgb * 4.0;
    let s5 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0,  0.0) * t, 0.0).rgb * 2.0;
    let s6 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-1.0,  1.0) * t, 0.0).rgb;
    let s7 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 0.0,  1.0) * t, 0.0).rgb * 2.0;
    let s8 = textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( 1.0,  1.0) * t, 0.0).rgb;

    let tent = (s0 + s1 + s2 + s3 + s4 + s5 + s6 + s7 + s8) * (1.0 / 16.0);
    return vec4<f32>(max(tent * u_pp.bloom_b.x, vec3<f32>(0.0)), 1.0);
}

// Gran Turismo / Uchimura (2017) C1-continuous filmic tone curve (P=1.0, a=1.0, m=0.22, l=0.4, c=1.18).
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

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

@fragment
fn fs_tonemap(in: VsOut) -> @location(0) vec4<f32> {
    let hdr_scene = max(textureSampleLevel(src_tex, linear_samp, in.uv, 0.0).rgb, vec3<f32>(0.0));
    let bloom = max(textureSampleLevel(bloom_tex, linear_samp, in.uv, 0.0).rgb, vec3<f32>(0.0));
    let combined = (hdr_scene + bloom * u_pp.bloom_a.y) * u_pp.bloom_a.x;
    var mapped = tonemap_gt_filmic(combined);
    if (u_pp.bloom_b.y > 0.5) {
        mapped = vec3<f32>(
            linear_to_srgb_1d(mapped.r),
            linear_to_srgb_1d(mapped.g),
            linear_to_srgb_1d(mapped.b),
        );
    }
    return vec4<f32>(mapped, 1.0);
}
