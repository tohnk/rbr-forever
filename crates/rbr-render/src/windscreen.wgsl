// Provenance: rbr_sse_non4gb:0x00450d60, rbr_sse_non4gb:0x00451770, rbr_sse_non4gb:0x00451e00, rbr_sse_non4gb:0x00451f00
// Note: retail NParticleSystem2D uses D3D9 fixed-function FVF 0x142 (not CarGlassInternal.pso),
// dispatched by Ghidra-missed CWindscreenRenderer::Render (rbr_sse_non4gb:0x00452020..0x004521d5).

struct WsVsIn {
    @location(0) pos_ndc: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    // x: array layer (0..=19 across all 20 `WS_*.dds` sprites per `RBR!0x00451770`)
    // y: blend_mode (0=glass Add, 1=glass Sub, 2=WS_Broken crack, 3=WiperTrail,
    //                4=unmasked external camera-lens Add, 5=unmasked external camera-lens Sub,
    //                6=glass-masked untinted BugSplash)
    @location(3) params: vec2<f32>,
};

struct WsVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
    @location(2) params: vec2<f32>,
    @location(3) screen_v: f32,
};

struct WsUniform {
    // x = encode_srgb (0.0 for *Srgb target, 1.0 for non-sRGB target)
    params: vec4<f32>,
};

@group(0) @binding(0)
var ws_tex: texture_2d_array<f32>;
@group(0) @binding(1)
var ws_sampler: sampler;
@group(0) @binding(2)
var<uniform> u_ws: WsUniform;

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

fn encode_ws_out(rgb: vec3<f32>, a: f32) -> vec4<f32> {
    if (u_ws.params.x > 0.5) {
        return vec4<f32>(
            linear_to_srgb_1d(rgb.r),
            linear_to_srgb_1d(rgb.g),
            linear_to_srgb_1d(rgb.b),
            a,
        );
    }
    return vec4<f32>(rgb, a);
}

@vertex
fn vs_windscreen(in: WsVsIn) -> WsVsOut {
    var out: WsVsOut;
    out.clip_pos = vec4<f32>(in.pos_ndc, 0.0, 1.0);
    out.uv = in.uv;
    out.color = in.color;
    out.params = in.params;
    out.screen_v = 0.5 - in.pos_ndc.y * 0.5;
    return out;
}

@fragment
fn fs_windscreen(in: WsVsOut) -> @location(0) vec4<f32> {
    let layer = i32(clamp(in.params.x + 0.5, 0.0, 19.0));
    let texel = textureSample(ws_tex, ws_sampler, in.uv, layer);
    // Keep interior 2D windscreen glass effects strictly above the cockpit dashboard/cowl.
    let glass_mask = smoothstep(0.80, 0.65, in.screen_v);
    let edge_x = smoothstep(0.0, 0.14, in.uv.x) * smoothstep(1.0, 0.86, in.uv.x);
    let edge_y = smoothstep(0.0, 0.14, in.uv.y) * smoothstep(1.0, 0.86, in.uv.y);
    let quad_feather = edge_x * edge_y;

    if (in.params.y > 5.5) {
        // Retail `CParticleEffectBugSplash` (`WS_Bug_Splash.dds`, `RBR!0x005f2080`):
        // untinted straight alpha masked to windshield glass above dashboard cowl.
        let alpha = texel.a * in.color.a * quad_feather * glass_mask;
        if (alpha < 0.01) {
            discard;
        }
        let bug_rgb = texel.rgb * in.color.rgb;
        return encode_ws_out(clamp(bug_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), clamp(alpha, 0.0, 0.92));
    }
    if (in.params.y > 4.5) {
        // External bonnet/bumper camera lens dirt/rain Sub (`RBR!0x005f7040` / `0x005f25b0`):
        // full-viewport unmasked ReverseSubtract (no cockpit dashboard glass_mask cutoff).
        let alpha = texel.a * in.color.a * quad_feather;
        if (alpha < 0.01) {
            discard;
        }
        let sub_rgb = max(texel.rgb, vec3<f32>(texel.a * 0.55)) * in.color.rgb;
        return encode_ws_out(clamp(sub_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), clamp(alpha * 0.55, 0.0, 0.65));
    }
    if (in.params.y > 3.5) {
        // External bonnet/bumper camera lens dirt/rain Add (`RBR!0x005f7040` / `0x005f25b0`):
        // full-viewport unmasked additive droplet/splatter without cockpit glass_mask clipping.
        let alpha = texel.a * in.color.a * quad_feather;
        if (alpha < 0.008) {
            discard;
        }
        let lens_rgb = texel.rgb * in.color.rgb;
        return encode_ws_out(clamp(lens_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), clamp(alpha, 0.0, 0.88));
    }
    if (in.params.y > 2.5) {
        // Retail `Effect Wiper Trail` (`WS_Wiper_Trail.dds`, `128x128 DXT1` with opaque `a = 1.0`,
        // streaks authored in `texel.rgb`) rendered via Additive `SRCALPHA + ONE` (`RBR!0x00451e00`,
        // `0x00452192`): modulate strictly by `texel.rgb` so black streak gaps add zero.
        let streak_rgb = texel.rgb * in.color.rgb;
        let peak = max(streak_rgb.r, max(streak_rgb.g, streak_rgb.b));
        let alpha = clamp(in.color.a * quad_feather * glass_mask, 0.0, 0.35);
        if (alpha < 0.002 || peak < 0.002) {
            discard;
        }
        return encode_ws_out(clamp(streak_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), alpha);
    }
    if (in.params.y > 1.5) {
        // Cracked windshield (`Textures/WS_Broken.dds`, Alpha Blend): render across the full
        // windshield surface without heuristic `glass_mask` cutoff (`RBR!0x00451f00`).
        let alpha = texel.a * in.color.a;
        if (alpha < 0.01) {
            discard;
        }
        let crack_rgb = mix(vec3<f32>(0.86, 0.91, 0.97), texel.rgb * 1.35, 0.55) * in.color.rgb;
        return encode_ws_out(clamp(crack_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), clamp(alpha, 0.0, 0.92));
    }
    if (in.params.y > 0.5) {
        // Retail `WS_Rain_Sub.dds` rendered via `D3DBLENDOP_REVSUBTRACT` (`dst - src * src_alpha`,
        // `RBR!0x00451e00` `[esi+0x60]`): subtracts refraction rim luminance proportionally.
        let alpha = texel.a * in.color.a * quad_feather * glass_mask;
        if (alpha < 0.01) {
            discard;
        }
        let sub_rgb = max(texel.rgb, vec3<f32>(texel.a * 0.55)) * in.color.rgb;
        return encode_ws_out(clamp(sub_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), clamp(alpha * 0.55, 0.0, 0.60));
    }

    // Bright glass water meniscus / running raindrop streak (`WS_Rain_Add.dds`, `WS_Rain_Adddropline.dds`).
    // Evaluate luma threshold in perceptual sRGB space so low-peak DXT5 streaks (`WS_Rain_Adddropline.dds`
    // peak sRGB 98/255 = 0.384, linear 0.122) stay clearly visible after hardware sRGB decode.
    let luma_lin = max(texel.r, max(texel.g, texel.b));
    let luma_srgb = pow(max(luma_lin, 0.0), 1.0 / 2.2);
    let additive_mask = smoothstep(0.08, 0.34, luma_srgb);
    let alpha = texel.a * additive_mask * in.color.a * quad_feather * glass_mask;
    if (alpha < 0.008) {
        discard;
    }
    let glint = clamp(
        pow(texel.rgb * 2.2, vec3<f32>(0.65)) * 0.92 + vec3<f32>(0.12),
        vec3<f32>(0.0),
        vec3<f32>(1.0),
    );
    return encode_ws_out(glint * in.color.rgb, clamp(alpha, 0.0, 0.88));
}
