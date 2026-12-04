struct HudVertexIn {
    @location(0) pos: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    // params.x: 0.0 = solid rect, 1.0 = SDF glyph, 2.0 = sRGB RGBA icon, 3.0 = analytic AA shape
    // params.y: SDF edge bias (mode 1.0) or shape kind (mode 3.0: <=0.5 AA line, >0.5 AA disc)
    @location(3) params: vec2<f32>,
};

struct HudVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
    @location(2) params: vec2<f32>,
};

@group(0) @binding(0) var font_tex: texture_2d<f32>;
@group(0) @binding(1) var icon_tex: texture_2d<f32>;
@group(0) @binding(2) var hud_samp: sampler;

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
    let w = clamp(fwidth(sdf_d) * 0.75, 0.015, 0.25);
    let sdf_a = smoothstep(in.params.y - w, in.params.y + w, sdf_d);
    let shape_d = select(abs(in.uv.y), length(in.uv), in.params.y > 0.5);
    let shape_fw = max(fwidth(shape_d), 0.001);
    let shape_e0 = clamp(1.0 - shape_fw * 1.5, 0.0, 0.999);
    let shape_aa = 1.0 - smoothstep(shape_e0, 1.0, shape_d);

    let mode = in.params.x;
    if (mode < 0.5) {
        return in.color;
    }
    if (mode < 1.5) {
        return vec4<f32>(in.color.rgb, in.color.a * sdf_a);
    }
    if (mode < 2.5) {
        return vec4<f32>(icon.rgb * in.color.rgb, icon.a * in.color.a);
    }
    return vec4<f32>(in.color.rgb, in.color.a * shape_aa);
}
