// Provenance: rbrhud_dll:0x103f4c02..0x103f4d5e
// Shared 2D textured triangle shader for RSF `Plugins/RBRHUD/` 3D cockpit gauge RTs
// and 2D screen-space overlays (non-premultiplied `SRC_ALPHA / ONE_MINUS_SRC_ALPHA`).

struct RbrHudVertexIn {
    @location(0) pos: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
};

struct RbrHudVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
};

struct RbrHudUniform {
    // x = encode_srgb (0.0 for *Srgb target, 1.0 for non-sRGB target)
    params: vec4<f32>,
};

@group(0) @binding(0) var atlas_tex: texture_2d<f32>;
@group(0) @binding(1) var atlas_samp: sampler;
@group(0) @binding(2) var<uniform> u_rbrhud: RbrHudUniform;

fn srgb_to_linear_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(pow((x + 0.055) / 1.055, 2.4), x / 12.92, x <= 0.04045);
}

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

@vertex
fn vs_rbrhud(in: RbrHudVertexIn) -> RbrHudVertexOut {
    var out: RbrHudVertexOut;
    out.clip_pos = vec4<f32>(in.pos, 0.0, 1.0);
    out.uv = in.uv;
    out.color = in.color;
    return out;
}

@fragment
fn fs_rbrhud(in: RbrHudVertexOut) -> @location(0) vec4<f32> {
    // `atlas_tex` is uploaded as `Rgba8UnormSrgb`, so hardware sampling yields linear RGB;
    // convert sRGB `D3DCOLOR` tint `in.color.rgb` into linear space to match D3D9 modulation.
    let s = textureSample(atlas_tex, atlas_samp, in.uv);
    let tint_lin = vec3<f32>(
        srgb_to_linear_1d(in.color.r),
        srgb_to_linear_1d(in.color.g),
        srgb_to_linear_1d(in.color.b),
    );
    var out_col = vec4<f32>(s.rgb * tint_lin, s.a * in.color.a);
    if (u_rbrhud.params.x > 0.5) {
        out_col = vec4<f32>(
            linear_to_srgb_1d(out_col.r),
            linear_to_srgb_1d(out_col.g),
            linear_to_srgb_1d(out_col.b),
            out_col.a,
        );
    }
    return out_col;
}
