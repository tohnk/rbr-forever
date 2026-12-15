// Retail `filter.rbz` post-processing shaders (`CPC_ImageFilter` / `NFilter::*`):
// - Mode 1: `CSepiaFilter` (`goodsepia.hlsl`, RBR!0x00624f60)
// - Mode 2: `CGaussianFilter` (`downsample.ps` + `v_bloom.hlsl` + `h_bloom.hlsl` + `combine.hlsl`, RBR!0x00623e90)
// - Mode 3: `CRobertsFilter` (`roberts.ps`, RBR!0x00624ce0)
// - Mode 4: `CRadialFilter` (`warpspeed.hlsl`, RBR!0x00624910)
// - Mode 5: `CNegativeFilter` (`negative.hlsl`, RBR!0x006233d0)
// - Mode 6: `CTrailFilter` (`trail.hlsl` + `trail_dim.hlsl`, RBR!0x006255a0)
//
// Provenance: rbr_sse_non4gb:0x00622a40, rbr_sse_non4gb:0x006233d0, rbr_sse_non4gb:0x00623e90, rbr_sse_non4gb:0x00624910, rbr_sse_non4gb:0x00624ce0, rbr_sse_non4gb:0x00624f60, rbr_sse_non4gb:0x006255a0

struct PostProcessUniform {
    // x: filter mode (1=Sepia, 3=Roberts, 4=WarpSpeed, 5=Negative, 6=BlitSrgb)
    // y: param0 (WarpSpeed `fRadWidth` in 0..0.4, or Trail `fTrailFade` in 0..0.5)
    // z: inv_width (1.0 / tex_w)
    // w: inv_height (1.0 / tex_h)
    params: vec4<f32>,
    // x: blur_dir_x (1.0 for H-blur, 0.0 for V-blur)
    // y: blur_dir_y (1.0 for V-blur, 0.0 for H-blur)
    // z: srgb_target (1.0 when main color target is *Srgb, 0.0 when non-sRGB)
    // w: unused
    flags: vec4<f32>,
    // Per-viewport UV clamp box `[uv_min_x, uv_min_y, uv_max_x, uv_max_y]` isolating VR SBS
    // eyes and openRBRTriples side monitors against cross-seam sampling / radial zoom bleed.
    uv_bounds: vec4<f32>,
    // Secondary-texture UV clamp box (quarter-res `q_bounds` for `Glow` combine, `A5-O2-1`).
    secondary_uv_bounds: vec4<f32>,
};

@group(0) @binding(0)
var tex_primary: texture_2d<f32>;
@group(0) @binding(1)
var tex_secondary: texture_2d<f32>;
@group(0) @binding(2)
var pp_sampler: sampler;
@group(0) @binding(3)
var<uniform> pp: PostProcessUniform;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_fullscreen(@builtin(vertex_index) vid: u32) -> VsOut {
    var out: VsOut;
    let x = f32(i32(vid & 1u) * 4 - 1);
    let y = f32(i32(vid & 2u) * 2 - 1);
    out.clip_pos = vec4<f32>(x, y, 0.0, 1.0);
    out.uv = vec2<f32>(x * 0.5 + 0.5, 0.5 - y * 0.5);
    return out;
}

fn lin_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

fn srgb_to_lin_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(pow((x + 0.055) / 1.055, 2.4), x / 12.92, x <= 0.04045);
}

fn scene_to_srgb(rgb: vec3<f32>) -> vec3<f32> {
    if (pp.flags.z > 0.5) {
        return vec3<f32>(lin_to_srgb_1d(rgb.r), lin_to_srgb_1d(rgb.g), lin_to_srgb_1d(rgb.b));
    }
    return clamp(rgb, vec3<f32>(0.0), vec3<f32>(1.0));
}

fn srgb_to_target(rgb: vec3<f32>) -> vec3<f32> {
    let c = clamp(rgb, vec3<f32>(0.0), vec3<f32>(1.0));
    if (pp.flags.z > 0.5) {
        return vec3<f32>(srgb_to_lin_1d(c.r), srgb_to_lin_1d(c.g), srgb_to_lin_1d(c.b));
    }
    return c;
}

fn sample_scene_srgb(uv: vec2<f32>) -> vec3<f32> {
    let clamped_uv = clamp(uv, pp.uv_bounds.xy, pp.uv_bounds.zw);
    return scene_to_srgb(textureSample(tex_primary, pp_sampler, clamped_uv).rgb);
}

@fragment
fn fs_single_pass(in: VsOut) -> @location(0) vec4<f32> {
    let mode = u32(pp.params.x + 0.5);
    if (mode == 6u) {
        // Blit an already-sRGB `Rgba8Unorm` history target (`CTrailFilter` `trail_dim.hlsl`) to main RT
        // without wasting a redundant `sample_scene_srgb(in.uv)` fetch.
        let blit_srgb = clamp(textureSample(tex_primary, pp_sampler, in.uv).rgb, vec3<f32>(0.0), vec3<f32>(1.0));
        return vec4<f32>(srgb_to_target(blit_srgb), 1.0);
    }
    let src = sample_scene_srgb(in.uv);
    var out_srgb = src;

    if (mode == 1u) {
        // Retail `CSepiaFilter` (`filter/hlsl/goodsepia.hlsl`, `RBR!0x00624f60`):
        let c = vec3<f32>(1.0, 0.9, 0.6) * src;
        let lum = dot(vec3<f32>(0.3, 0.59, 0.11), c);
        let sepia = mix(vec3<f32>(0.2, 0.05, 0.0), vec3<f32>(1.0, 0.9, 0.6), lum);
        out_srgb = mix(vec3<f32>(lum), sepia, 0.5);
    } else if (mode == 3u) {
        // Retail `CRobertsFilter` (`filter/roberts.ps`, `RBR!0x00624ce0`, `STAGE-B-S6-7`):
        // shipped `roberts.ps` executes `dp3 r2, r1, c0` (reading the `l00 - l11` diagonal twice
        // instead of `l10 - l01`, omitting the opposite cross diagonal).
        let dx = vec2<f32>(pp.params.z, 0.0);
        let dy = vec2<f32>(0.0, pp.params.w);
        let w_lum = vec3<f32>(0.30, 0.59, 0.11);
        let l00 = dot(src, w_lum);
        let l11 = dot(sample_scene_srgb(in.uv + dx + dy), w_lum);
        let diag = abs(l00 - l11);
        let edge = clamp(4.0 * (diag + diag), 0.0, 1.0);
        out_srgb = src * (1.0 - edge);
    } else if (mode == 4u) {
        // Retail `CRadialFilter` (`filter/hlsl/warpspeed.hlsl`, `RBR!0x00624910`):
        // 10-tap radial zoom blur around each viewport's optical center scaled by `fRadWidth` in `[0.0, 0.4]`.
        let rad_w = pp.params.y;
        let uv_center = 0.5 * (pp.uv_bounds.xy + pp.uv_bounds.zw);
        let d = in.uv - uv_center;
        var acc = vec3<f32>(0.0);
        for (var i = 0; i < 10; i = i + 1) {
            let scale = 1.0 + rad_w * (f32(i) / 9.0);
            acc = acc + sample_scene_srgb(d * scale + uv_center);
        }
        out_srgb = acc * 0.1;
    } else if (mode == 5u) {
        // Retail `CNegativeFilter` (`filter/hlsl/negative.hlsl`, `RBR!0x006233d0`):
        out_srgb = vec3<f32>(1.0) - src;
    }

    return vec4<f32>(srgb_to_target(out_srgb), 1.0);
}

// Pass 0 of `CGaussianFilter` (`filter/downsample.ps`, `RBR!0x00623e90`):
// outputs monochrome bright-pass sRGB mask (`dp3 r0, t0_bx2, c2` -> scalar luminance) into quarter-res RT.
@fragment
fn fs_glow_downsample(in: VsOut) -> @location(0) vec4<f32> {
    let srgb = sample_scene_srgb(in.uv);
    let lum = dot(srgb * 2.0 - vec3<f32>(1.0), vec3<f32>(0.33));
    let r = clamp((lum * 2.0 - 1.0) * 0.4, 0.0, 1.0);
    let bright = clamp(r * 16.0, 0.0, 1.0);
    return vec4<f32>(vec3<f32>(bright), 1.0);
}

// Separable 13-tap Gaussian blur (`v_bloom.hlsl` & `h_bloom.hlsl`) operating on quarter-res `Rgba8Unorm`.
@fragment
fn fs_glow_blur(in: VsOut) -> @location(0) vec4<f32> {
    let weights = array<f32, 13>(
        0.002216, 0.008764, 0.026995, 0.064759, 0.120985, 0.176033,
        0.199471,
        0.176033, 0.120985, 0.064759, 0.026995, 0.008764, 0.002216,
    );
    let step_uv = vec2<f32>(pp.flags.x * pp.params.z, pp.flags.y * pp.params.w);
    var acc = vec3<f32>(0.0);
    for (var i = 0; i < 13; i = i + 1) {
        let offset = f32(i - 6) * step_uv;
        let uv = clamp(in.uv + offset, pp.uv_bounds.xy, pp.uv_bounds.zw);
        acc = acc + textureSample(tex_primary, pp_sampler, uv).rgb * weights[i];
    }
    return vec4<f32>(clamp(acc, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
}

// Final combine pass of `CGaussianFilter` (`filter/hlsl/combine.hlsl`): `scene + glow * 0.2`.
@fragment
fn fs_glow_combine(in: VsOut) -> @location(0) vec4<f32> {
    let scene = sample_scene_srgb(in.uv);
    let glow_uv = clamp(in.uv, pp.secondary_uv_bounds.xy, pp.secondary_uv_bounds.zw);
    let glow = textureSample(tex_secondary, pp_sampler, glow_uv).rgb;
    let combined = clamp(scene + glow * 0.2, vec3<f32>(0.0), vec3<f32>(1.0));
    return vec4<f32>(srgb_to_target(combined), 1.0);
}

// `CTrailFilter` accumulation pass (`filter/hlsl/trail.hlsl`, `RBR!0x006255a0`):
// blends current scene (converted to sRGB) with prior `Rgba8Unorm` sRGB history using `fTrailFade`.
@fragment
fn fs_trail_blend(in: VsOut) -> @location(0) vec4<f32> {
    let curr = sample_scene_srgb(in.uv);
    let prev_uv = clamp(in.uv, pp.secondary_uv_bounds.xy, pp.secondary_uv_bounds.zw);
    let prev = textureSample(tex_secondary, pp_sampler, prev_uv).rgb;
    let fade = clamp(pp.params.y, 0.0, 0.5);
    let blended = mix(curr, prev, fade);
    return vec4<f32>(clamp(blended, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
}
