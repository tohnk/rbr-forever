struct FrameUniform {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    light_view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    sun_dir: vec4<f32>,
    ambient_color: vec4<f32>,
    diffuse_color: vec4<f32>,
    fog_color: vec4<f32>,
    fog_params: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    shadow_params: vec4<f32>,
    weather_params: vec4<f32>,
    models: array<mat4x4<f32>, 22>,
};

@group(0) @binding(0)
var<uniform> frame: FrameUniform;

struct EffectVsIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    // x: mode (0 = skidmark ribbon, 1 = soft dust/snow/smoke/water plume, 2 = gravel/mud clod, 3 = rain streak, 4 = snowflake), y: seed
    @location(3) params: vec2<f32>,
};

struct EffectVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) params: vec2<f32>,
};

@vertex
fn vs_effect(in: EffectVsIn) -> EffectVsOut {
    var out: EffectVsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.world_pos = in.position;
    out.uv = in.uv;
    out.color = in.color;
    out.params = in.params;
    return out;
}

@fragment
fn fs_effect(in: EffectVsOut) -> @location(0) vec4<f32> {
    var rgb = pow(clamp(in.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
    var alpha = in.color.a;

    if (in.params.x < 0.5) {
        // Skidmark / rut ribbon: uv.x across tyre tread [0..1] with soft edges + subtle tread ribs.
        let edge = 1.0 - abs(in.uv.x * 2.0 - 1.0);
        let soft_edge = smoothstep(0.0, 0.28, edge);
        let tread_rib = 0.86 + 0.14 * cos((in.uv.x - 0.5) * 18.849556);
        alpha *= soft_edge * tread_rib;
    } else if (in.params.x < 1.5) {
        // Soft billowing dust / gravel mist / snow powder / water spray / tyre smoke puff.
        let d_vec = in.uv * 2.0 - vec2<f32>(1.0);
        let r2 = dot(d_vec, d_vec);
        let ang = atan2(d_vec.y, d_vec.x) + in.params.y * 6.2831853;
        // Subtle 3-lobe organic puff silhouette without needing an external noise texture.
        let wobble = 0.88 + 0.12 * sin(ang * 3.0 + in.params.y * 13.7) * cos(ang * 2.0);
        let r_norm = sqrt(r2) / max(wobble, 0.5);
        let puff = smoothstep(1.0, 0.15, r_norm);
        alpha *= puff * puff;

        // Soft top-down hemisphere shading so plumes have volume in sunlight.
        let top_lit = clamp(0.55 - d_vec.y * 0.35, 0.25, 1.0);
        let light_tint = pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.45
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.65 * top_lit;
        rgb *= light_tint;
    } else if (in.params.x < 2.5) {
        // Crisp kicked-up gravel pebble / dirt clod speck.
        let d_vec = in.uv * 2.0 - vec2<f32>(1.0);
        let r = length(d_vec);
        alpha *= smoothstep(1.0, 0.55, r);
        let light_tint = pow(frame.ambient_color.rgb, vec3<f32>(2.2)) * 0.5
            + pow(frame.diffuse_color.rgb, vec3<f32>(2.2)) * 0.6;
        rgb *= light_tint;
    } else if (in.params.x < 3.5) {
        // Falling 3D raindrop streak (`RBR!0x005e2850`): slender translucent water filament tapered at tips.
        let across = abs(in.uv.x * 2.0 - 1.0);
        let along = abs(in.uv.y * 2.0 - 1.0);
        let core = smoothstep(1.0, 0.15, across);
        let tip = smoothstep(1.0, 0.25, along);
        alpha *= core * tip;
        rgb = mix(pow(frame.fog_color.rgb, vec3<f32>(2.2)), vec3<f32>(0.92, 0.96, 1.0), 0.55);
    } else {
        // Swirling 3D falling snowflake (`RBR!0x005e2850`): soft crystalline radial disc.
        let d_vec = in.uv * 2.0 - vec2<f32>(1.0);
        let r = length(d_vec);
        let ang = atan2(d_vec.y, d_vec.x) + in.params.y * 6.2831853;
        let crystal = 0.86 + 0.14 * cos(ang * 6.0);
        let flake = smoothstep(1.0, 0.18, r / crystal);
        alpha *= flake * flake;
        rgb = mix(pow(frame.fog_color.rgb, vec3<f32>(2.2)), vec3<f32>(0.98, 0.99, 1.0), 0.72);
    }

    if (alpha < 0.01) {
        discard;
    }

    // Match main scene atmospheric distance fog & highlight compression.
    let dist = length(in.world_pos - frame.eye_pos.xyz);
    let fog_start = frame.fog_color.w;
    let fog_end = frame.fog_params.x;
    let fog_max = clamp(frame.fog_params.y, 0.25, 0.96);
    let fog_factor = clamp((dist - fog_start) / max(fog_end - fog_start, 1.0), 0.0, 1.0) * fog_max;
    let fog_lin = mix(
        pow(frame.sky_horizon.rgb, vec3<f32>(2.2)),
        pow(frame.fog_color.rgb, vec3<f32>(2.2)),
        clamp(frame.fog_params.z + 0.25, 0.0, 1.0),
    );
    let final_rgb = mix(rgb, fog_lin, fog_factor);
    let mapped = final_rgb / (vec3<f32>(1.0) + final_rgb * 0.22) * 1.05;
    return vec4<f32>(mapped, clamp(alpha, 0.0, 0.92));
}
