struct HudVertexIn {
    @location(0) pos: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
};

struct HudVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
};

@group(0) @binding(0) var font_tex: texture_2d<f32>;
@group(0) @binding(1) var font_samp: sampler;

@vertex
fn vs_hud(in: HudVertexIn) -> HudVertexOut {
    var out: HudVertexOut;
    out.clip_pos = vec4<f32>(in.pos, 0.0, 1.0);
    out.uv = in.uv;
    out.color = in.color;
    return out;
}

@fragment
fn fs_hud(in: HudVertexOut) -> @location(0) vec4<f32> {
    let alpha = textureSample(font_tex, font_samp, in.uv).r;
    return vec4<f32>(in.color.rgb, in.color.a * alpha);
}
