struct WsVsIn {
    @location(0) pos_ndc: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    // x: array layer (0=RainAdd, 1=RainSub, 2=RainStreak, 3=WiperTrail, 4=BrokenGlass, 5=SnowAdd)
    // y: blend_mode (0=water meniscus/streak/snow, 1=darken rim, 2=glass crack, 3=subtle wiper mist trail)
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
    let layer = i32(clamp(in.params.x + 0.5, 0.0, 5.0));
    let texel = textureSample(ws_tex, ws_sampler, in.uv, layer);
    // Keep all 2D windscreen glass effects strictly above the cockpit dashboard/steering wheel cowl.
    let glass_mask = smoothstep(0.80, 0.65, in.screen_v);
    let edge_x = smoothstep(0.0, 0.14, in.uv.x) * smoothstep(1.0, 0.86, in.uv.x);
    let edge_y = smoothstep(0.0, 0.14, in.uv.y) * smoothstep(1.0, 0.86, in.uv.y);
    let quad_feather = edge_x * edge_y;

    if (in.params.y > 2.5) {
        // Subtle translucent water-film mist left briefly behind sweeping wiper blades (`WS_Wiper_Trail.dds`).
        let mist = (0.35 + 0.65 * texel.a) * in.color.a * quad_feather * glass_mask;
        if (mist < 0.004) {
            discard;
        }
        return encode_ws_out(vec3<f32>(0.82, 0.88, 0.94) * in.color.rgb, clamp(mist, 0.0, 0.22));
    }
    if (in.params.y > 1.5) {
        // Cracked windshield (`Textures/WS_Broken.dds`): crisp specular white-silver glass fractures.
        let alpha = texel.a * in.color.a * glass_mask;
        if (alpha < 0.01) {
            discard;
        }
        let crack_rgb = mix(vec3<f32>(0.86, 0.91, 0.97), texel.rgb * 1.35, 0.55) * in.color.rgb;
        return encode_ws_out(clamp(crack_rgb, vec3<f32>(0.0), vec3<f32>(1.0)), clamp(alpha, 0.0, 0.92));
    }
    if (in.params.y > 0.5) {
        // Subtractive/dark refraction rim (`WS_Rain_Sub.dds`): subtle dark lower meniscus for 3D depth.
        let alpha = texel.a * in.color.a * quad_feather * glass_mask;
        if (alpha < 0.01) {
            discard;
        }
        return encode_ws_out(vec3<f32>(0.04, 0.06, 0.09), clamp(alpha * 0.58, 0.0, 0.50));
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
