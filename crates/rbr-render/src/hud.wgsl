struct HudVertexIn {
    @location(0) pos: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    // params.x: 0.0 = solid rect, 1.0 = SDF glyph, 2.0 = sRGB RGBA icon, 3.0 = analytic AA shape, 4.0 = RBRCountdown sprite, 5.0 = loading splash texture, 6.0 = PC_Generic HUD sprite / bitmap font glyph, 7.0 = DirectorsCut DDS atlas sprite
    // params.y: SDF edge bias (mode 1.0) or shape kind (mode 3.0: <=0.5 AA line, >0.5 AA disc)
    @location(3) params: vec2<f32>,
};

struct HudVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
    @location(2) params: vec2<f32>,
};

struct HudUniform {
    // x = encode_srgb (0.0 for *Srgb target, 1.0 for non-sRGB target)
    params: vec4<f32>,
};

@group(0) @binding(0) var font_tex: texture_2d<f32>;
@group(0) @binding(1) var icon_tex: texture_2d<f32>;
@group(0) @binding(2) var hud_samp: sampler;
@group(0) @binding(3) var<uniform> u_hud: HudUniform;
@group(0) @binding(4) var countdown_tex: texture_2d<f32>;
@group(0) @binding(5) var splash_tex: texture_2d<f32>;
@group(0) @binding(6) var generic_tex: texture_2d<f32>;
@group(0) @binding(7) var dc_tex: texture_2d<f32>;

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

@vertex
fn vs_hud(in: HudVertexIn) -> HudVertexOut {
    var out: HudVertexOut;
    out.clip_pos = vec4<f32>(in.pos, 0.0, 1.0);
    out.uv = in.uv;
    out.color = in.color;
    out.params = in.params;
    return out;
}

@fragment
fn fs_hud(in: HudVertexOut) -> @location(0) vec4<f32> {
    // Perform all texture lookups and screen-space derivatives in uniform control flow.
    let sdf_d = textureSample(font_tex, hud_samp, in.uv).r;
    let icon = textureSample(icon_tex, hud_samp, in.uv);
    let countdown = textureSample(countdown_tex, hud_samp, in.uv);
    let splash = textureSample(splash_tex, hud_samp, in.uv);
    let generic = textureSample(generic_tex, hud_samp, in.uv);
    let dc = textureSample(dc_tex, hud_samp, in.uv);
    let w = clamp(fwidth(sdf_d) * 0.75, 0.015, 0.25);
    let sdf_a = smoothstep(in.params.y - w, in.params.y + w, sdf_d);
    let shape_d = select(abs(in.uv.y), length(in.uv), in.params.y > 0.5);
    let shape_fw = max(fwidth(shape_d), 0.001);
    let shape_e0 = clamp(1.0 - shape_fw * 1.5, 0.0, 0.999);
    let shape_aa = 1.0 - smoothstep(shape_e0, 1.0, shape_d);

    let mode = in.params.x;
    var out_col: vec4<f32>;
    if (mode < 0.5) {
        out_col = in.color;
    } else if (mode < 1.5) {
        out_col = vec4<f32>(in.color.rgb, in.color.a * sdf_a);
    } else if (mode < 2.5) {
        out_col = vec4<f32>(icon.rgb * in.color.rgb, icon.a * in.color.a);
    } else if (mode < 3.5) {
        out_col = vec4<f32>(in.color.rgb, in.color.a * shape_aa);
    } else if (mode < 4.5) {
        out_col = vec4<f32>(countdown.rgb * in.color.rgb, countdown.a * in.color.a);
    } else if (mode < 5.5) {
        out_col = vec4<f32>(splash.rgb * in.color.rgb, splash.a * in.color.a);
    } else if (mode < 6.5) {
        out_col = vec4<f32>(generic.rgb * in.color.rgb, generic.a * in.color.a);
    } else {
        out_col = vec4<f32>(dc.rgb * in.color.rgb, dc.a * in.color.a);
    }
    if (u_hud.params.x > 0.5) {
        out_col = vec4<f32>(
            linear_to_srgb_1d(out_col.r),
            linear_to_srgb_1d(out_col.g),
            linear_to_srgb_1d(out_col.b),
            out_col.a,
        );
    }
    return out_col;
}
