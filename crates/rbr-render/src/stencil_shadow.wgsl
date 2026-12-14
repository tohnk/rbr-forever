// Retail `HedgeHog3D.dll` car stencil shadow volumes & multiplicative fullscreen shadow quad.
//
// Provenance: hedgehog3d_dll:0x1003f690, hedgehog3d_dll:0x10040df0, hedgehog3d_dll:0x10041810, hedgehog3d_dll:0x100682b0, hedgehog3d_dll:0x10068a40, hedgehog3d_dll:0x1006ada0

struct FrameUniformPrefix {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    shadow_view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    // sun_dir.w > 0.5 => non-sRGB render target (`Rgba8Unorm`/`Bgra8Unorm`) already holding sRGB bytes.
    sun_dir: vec4<f32>,
    ambient_color: vec4<f32>,
    diffuse_color: vec4<f32>,
    fog_color: vec4<f32>,
    fog_params: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    // shadow_params.z = `Car_Shadow_Alpha` (`[0.0..=1.0]` from `TrackSettings`, default `0.3`).
    shadow_params: vec4<f32>,
}

@group(0) @binding(0)
var<uniform> frame: FrameUniformPrefix;

@vertex
fn vs_volume(@location(0) position: vec3<f32>) -> @builtin(position) vec4<f32> {
    return frame.view_proj * vec4<f32>(position, 1.0);
}

@fragment
fn fs_volume() -> @location(0) vec4<f32> {
    return vec4<f32>(0.0);
}

@vertex
fn vs_quad(@builtin(vertex_index) vid: u32) -> @builtin(position) vec4<f32> {
    // Fullscreen triangle covering NDC `[-1, 1]^2` (`z = 0.0`, `depth_compare = Always`).
    var pos = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let p = pos[vid];
    return vec4<f32>(p.x, p.y, 0.0, 1.0);
}

@fragment
fn fs_quad() -> @location(0) vec4<f32> {
    // Retail `HedgeHog3D.dll!0x10066f7a..0x10067092` + `0x100682b0` + `0x10068a40`:
    // `TFACTOR = round(clamp(1.0 - Car_Shadow_Alpha, 0.0, 1.0) * 255.0) / 255.0` multiplied
    // against destination color (`SRCBLEND = DESTCOLOR`, `DESTBLEND = ZERO`) in sRGB space.
    let srgb_factor = round(clamp(1.0 - frame.shadow_params.z, 0.0, 1.0) * 255.0) / 255.0;
    // Non-sRGB targets (`sun_dir.w > 0.5`) already store sRGB-encoded values (`finish_ldr_output`),
    // so multiplying directly by `srgb_factor` is exact; hardware sRGB targets (`Rgba8UnormSrgb` /
    // `Bgra8UnormSrgb`) blend in linear space, so `pow(srgb_factor, 2.2)` matches sRGB darkening.
    let factor = select(pow(srgb_factor, 2.2), srgb_factor, frame.sun_dir.w > 0.5);
    return vec4<f32>(factor, factor, factor, 1.0);
}
