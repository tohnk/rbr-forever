//! Native `wgpu` Metal/Vulkan/DX12 renderer with hardware BC1/BC2/BC3 texture compression
//! (plus automatic CPU RGBA8 fallback) and both headless offscreen & interactive surface output.
//!
//! Provenance: hedgehog3d_dll:0x10029bf0, hedgehog3d_dll:0x1002f0c0, hedgehog3d_dll:0x10030da0, hedgehog3d_dll:0x1002f600, hedgehog3d_dll:0x1002db00, hedgehog3d_dll:0x10069cf0, hedgehog3d_dll:0x1006a2b0, hedgehog3d_dll:0x10066f00, hedgehog3d_dll:0x10068e30, hedgehog3d_dll:0x100152d0, hedgehog3d_dll:0x10015530, hedgehog3d_dll:0x10017f50, hedgehog3d_dll:0x10018b00, hedgehog3d_dll:0x10019000, hedgehog3d_dll:0x10019280, hedgehog3d_dll:0x10003b80, hedgehog3d_dll:0x10005890, hedgehog3d_dll:0x10007620, hedgehog3d_dll:0x1001fde0, hedgehog3d_dll:0x10066260, hedgehog3d_dll:0x100706c0, hedgehog3d_dll:0x10073720, hedgehog3d_dll:0x100740e0, ngp_dll:0x100f1e90, rbr_rx_dll:0x10016700, rbr_rx_dll:0x100205b0, rbr_sse_non4gb:0x0047e1e0, rbr_sse_non4gb:0x004f20c0, rbr_sse_non4gb:0x004f2150, rbr_sse_non4gb:0x0043d550, rbr_sse_non4gb:0x0049bc90, rbr_sse_non4gb:0x0049bf90, rbr_sse_non4gb:0x0049c170, rbr_sse_non4gb:0x004525d0, rbr_sse_non4gb:0x00452610, rbr_sse_non4gb:0x005f71e0, rbr_sse_non4gb:0x005f7670, rbr_sse_non4gb:0x00602240, rbr_sse_non4gb:0x00605100, rbr_sse_non4gb:0x00603fe0, rbr_sse_non4gb:0x00605670

use std::collections::{BTreeMap, HashMap, HashSet};
use std::ops::Range;
use std::path::PathBuf;

use bytemuck::{Pod, Zeroable};
use rbr_formats::dds::{DdsFormat, DdsImage};
use rbr_formats::digidash::{LmDriverConfig, load_lm_driver_config};
use rbr_formats::dls::DlsAnimationTrigger;
use rbr_formats::ini::{CarLightFlareDef, CarLightKind, TrackWeatherPreset};
use rbr_formats::lbs::LbsUvAddressMode;
use wgpu::util::DeviceExt;

use crate::asset_cache::LoadCacheStats;
use crate::camera::{Camera, DEPTH_CLEAR, FrustumPlanes, aabb_distance_sq};
use crate::effects::{DlsStageEmitterSpec, EffectsRenderer, SkidmarkTable, WheelEffectInput};
use crate::env_cubemap::{
    AtmosphereCubeKey, ENV_CUBE_FACE_DIRS, ENV_CUBE_MAX_MIP, EnvCubemapRenderer,
    compute_env_face_view_proj,
};
use crate::fence_cloth::{
    FenceCarCollider, FenceClothChainDef, FenceClothSim, FenceClothStepReport, FenceVertexUpload,
};
use crate::gauger_hud::{GaugerOverlayState, GaugerTelemetryInput};
use crate::hud::{
    AttractModeOverlay, HudDashMode, HudRenderer, HudState, LoadingOverlayState, MenuOverlayState,
    SetupOverlayState, UiLocaleLabels, car_turntable_rects,
};
use crate::hud_icons::HudIconAtlas;
use crate::live_world::{
    LiveWorldRenderer, PacenoteBillboardInput, PacenoteBillboardManager, contains_ascii_ci,
    eval_character_bone_world_pos, generate_rounded_plate_rgba,
};
use crate::mirror::{
    MIRROR_RTT_HEIGHT, MIRROR_RTT_WIDTH, RearviewMirrorRenderer, compute_rearview_camera,
};
use crate::particle_atlas::ShippedSpriteAtlases;
use crate::post_process::{PostProcessRenderer, RetailImageFilter};
use crate::rbrhud::{
    RbrHudGaugeRenderer, RbrHudOverlayPack, RbrHudOverlayRenderer, RbrHudPhase,
    RbrHudTelemetrySnapshot,
};
use crate::scene::{
    AnimatedCharacterInstance, ArticulatedWheelLink, Atmosphere, BRAKEDISC_SLOT_BASE,
    BtbShaderMode, CAMERA_FOLLOW_SLOT, CarLampRole, CarLightDamageState, CarViewScope,
    CharacterBehaviorKind, CrewRole, DETACHABLE_PANEL_SLOT_BASE, DeformableCarMesh,
    DetachedPanelPose, DynamicPropRenderItem, FrameRenderStats, GRUNK_SLOT_BASE, GpuInstance,
    GpuVertex, INTERIOR_STEERING_WHEEL_SLOT, INTERIOR_WIPER_LEFT_SLOT, INTERIOR_WIPER_RIGHT_SLOT,
    LodClass, MAX_MODEL_SLOTS, RenderLayer, Rgba8MipLevel, STEERING_WHEEL_SLOT,
    SUSP_LINK_SLOT_BASE, SceneData, ShadowMode, StartClockDisplayState, TextureAsset,
    VehicleLightState, WIPER_LEFT_SLOT, WIPER_RIGHT_SLOT, WindscreenShaderParams,
    downsample_rgba8_box, eval_articulated_link_local_matrix, transform_aabb,
};
use crate::sun_flares::SunFlareRenderer;
use crate::triples::{
    TriplesHalfHzCache, TriplesRenderState, TriplesScreenSlot, build_triples_frame_plan,
};
use crate::turntable::{CarTurntableRenderer, TurntableCarKey, TurntablePose};
use crate::vr::{
    VrOutputMode, VrQuadGeometry, VrQuadRenderer, VrRenderState, build_vr_frame_plan,
};
use crate::windscreen::{WindscreenOverlayInput, WindscreenRenderer};
use crate::{RenderError, Result};

/// Number of directional shadow-map cascades (near car/road, mid trees/buildings, far terrain).
pub const SHADOW_CASCADE_COUNT: usize = 3;
/// Resolution per cascade of the directional CSM shadow array (`2048 × 2048 × 3` `Depth32Float`).
const SHADOW_MAP_SIZE: u32 = 2048;
/// Orthographic half-extents (meters) for `[near, mid, far]` directional shadow cascades.
const SHADOW_CASCADE_HALF_EXTENTS: [f32; SHADOW_CASCADE_COUNT] = [20.0, 80.0, 240.0];
/// Forward offsets (meters) ahead of focus along flat camera view direction for each cascade.
const SHADOW_CASCADE_FWD_OFFSETS: [f32; SHADOW_CASCADE_COUNT] = [5.0, 48.0, 155.0];
/// Light-space depth ranges `(pullback_toward_sun, push_past_focus)` per cascade (meters).
const SHADOW_CASCADE_DEPTH_SPANS: [(f32, f32); SHADOW_CASCADE_COUNT] =
    [(180.0, 110.0), (260.0, 170.0), (380.0, 260.0)];

/// Sanitizes requested MSAA sample count to a core-WebGPU-valid value (`4` or `1`).
#[must_use]
pub const fn sanitize_msaa_samples(samples: u32) -> u32 {
    if samples >= 4 { 4 } else { 1 }
}

/// Checks whether `adapter` supports 4× hardware MSAA rendering and resolve on `color_format` +
/// `Depth32Float` (faithful to retail D3D9 MSAA anti-aliasing without HDR/post-process passes).
#[must_use]
pub fn adapter_supports_msaa_4x(
    adapter: &wgpu::Adapter,
    color_format: wgpu::TextureFormat,
) -> bool {
    let col_caps = adapter.get_texture_format_features(color_format);
    let depth_caps = adapter.get_texture_format_features(wgpu::TextureFormat::Depth32Float);
    let col_ok = col_caps
        .allowed_usages
        .contains(wgpu::TextureUsages::RENDER_ATTACHMENT)
        && col_caps.flags.contains(
            wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4
                | wgpu::TextureFormatFeatureFlags::MULTISAMPLE_RESOLVE,
        );
    let depth_ok = depth_caps
        .allowed_usages
        .contains(wgpu::TextureUsages::RENDER_ATTACHMENT)
        && depth_caps
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
    col_ok && depth_ok
}

/// Renderer initialization configuration.
#[derive(Debug, Clone, Copy)]
pub struct RendererConfig {
    /// Target color texture format (e.g. `Rgba8UnormSrgb` for headless PNG, or surface format for window).
    pub color_format: wgpu::TextureFormat,
    /// Hardware multisample anti-aliasing sample count (`4` or `1`).
    pub msaa_samples: u32,
    /// `[NGP] highQualityCubicEnvironmentMaps` gated by `fixAspectRatio` (`NGP!0x100f1e90`,
    /// `HedgeHog3D!0x10069f1b`/`0x1006a1b5`): `true` (default) renders Near/Always terrain +
    /// detail cutout buckets into the `128×128` env cubemap; `false` matches vanilla low-LOD cubemap.
    pub high_quality_env_cubemap: bool,
}

impl Default for RendererConfig {
    fn default() -> Self {
        Self {
            color_format: wgpu::TextureFormat::Rgba8UnormSrgb,
            msaa_samples: 4,
            high_quality_env_cubemap: true,
        }
    }
}

struct FrameTargets {
    width: u32,
    height: u32,
    msaa_view: Option<wgpu::TextureView>,
    depth_view: wgpu::TextureView,
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct FrameUniform {
    view_proj: [[f32; 4]; 4],
    inv_view_proj: [[f32; 4]; 4],
    cascade_view_proj: [[[f32; 4]; 4]; SHADOW_CASCADE_COUNT],
    cascade_splits: [f32; 4],
    eye_pos: [f32; 4],
    sun_dir: [f32; 4],
    ambient_color: [f32; 4],
    diffuse_color: [f32; 4],
    fog_color: [f32; 4],
    fog_params: [f32; 4],
    sky_zenith: [f32; 4],
    sky_horizon: [f32; 4],
    shadow_params: [f32; 4],
    weather_params: [f32; 4],
    headlight_pos_l: [f32; 4],
    headlight_dir_l: [f32; 4],
    headlight_pos_r: [f32; 4],
    headlight_dir_r: [f32; 4],
    headlight_color: [f32; 4],
    headlight_params: [f32; 4],
    car_wear_mud: [f32; 4],
    car_window_cracks: [f32; 4],
    env_params: [f32; 4],
    models: [[[f32; 4]; 4]; MAX_MODEL_SLOTS],
    // Extended retail scattering & windscreen registers (strictly AFTER `models` for prefix ABI).
    cam_fwd: [f32; 4],
    scatter_sun_c41: [f32; 4],
    scatter_sun_c55: [f32; 4],
    scatter_terr_c56: [f32; 4],
    scatter_beta_dr_c59: [f32; 4],
    scatter_beta_dm_c60: [f32; 4],
    scatter_brm_c61: [f32; 4],
    scatter_hg_c63: [f32; 4],
    retail_fog_color: [f32; 4],
    retail_fog_params: [f32; 4],
    windscreen_params: [f32; 4],
    car_shadow_params: [f32; 4],
}

/// Retail 5-sample moving-average car ground-shadow ring buffer
/// (`HedgeHog3D.dll!0x10001510`, `CHH_CarObject::PushShadowSample`).
///
/// Provenance: hedgehog3d_dll:0x10001510
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarShadowRingBuffer {
    ring: [f32; 5],
    cursor: usize,
    shadow_factor: f32,
}

impl Default for CarShadowRingBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl CarShadowRingBuffer {
    /// Creates a sunlit (`1.0`) 5-sample shadow ring buffer (`HedgeHog3D.dll!0x10001510`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ring: [1.0; 5],
            cursor: 0,
            shadow_factor: 1.0,
        }
    }

    /// Primes all 5 slots with `sample` (`HedgeHog3D.dll!0x100692dd..0x100693b8`).
    pub fn prime(&mut self, sample: f32) {
        let s = if sample.is_finite() { sample } else { 1.0 };
        for _ in 0..5 {
            self.push(s);
        }
    }

    /// Pushes one ground-shadow luminance sample (`[sig+0x50]`) into the 5-slot ring and
    /// updates `shadow_factor = ((avg - 0.5) * 2.0).clamp(0.0, 1.0)` (`HedgeHog3D.dll!0x10001510`).
    ///
    /// Provenance: hedgehog3d_dll:0x10001510
    pub fn push(&mut self, sample: f32) -> f32 {
        let s = if sample.is_finite() { sample } else { 1.0 };
        self.ring[self.cursor] = s;
        self.cursor = (self.cursor + 1) % 5;
        let avg = (self.ring[0] + self.ring[1] + self.ring[2] + self.ring[3] + self.ring[4]) * 0.2;
        self.shadow_factor = ((avg - 0.5) * 2.0).clamp(0.0, 1.0);
        self.shadow_factor
    }

    /// Current smoothed car shadow factor in `[0.0, 1.0]` (`[car+0xb4]`).
    #[must_use]
    pub const fn shadow_factor(&self) -> f32 {
        self.shadow_factor
    }
}

/// Retail `CHH_ShaderCarPaint::UploadConstants` (`HedgeHog3D.dll!0x1007b930` `0x1007b940..0x1007b9a8`)
/// shadow factor conditioning rule: when `s < 0.95 && track_car_diffuse_lighting > 1.0`, attenuates
/// `s /= track_car_diffuse_lighting`; replaces `NaN` with `1.0`.
///
/// Provenance: hedgehog3d_dll:0x1007b930
#[must_use]
pub fn condition_car_shadow_factor(shadow_factor: f32, track_car_diffuse_lighting: f32) -> f32 {
    if !shadow_factor.is_finite() {
        return 1.0;
    }
    let mut s = shadow_factor;
    if s < 0.95 && track_car_diffuse_lighting.is_finite() && track_car_diffuse_lighting > 1.0 {
        s /= track_car_diffuse_lighting;
    }
    if s.is_nan() {
        1.0
    } else {
        s.clamp(0.0, 1.0)
    }
}

/// CPU reference evaluator for exact `CarPaint1.vso` / `CarGlass.vso` Cook-Torrance microfacet
/// specular (`HedgeHog3D.dll!0x1007b930`):
/// `D = (ct_b / nh^5) * exp2((1 - 1/nh^2) * inv_m2)`,
/// `G = min(1, min(g_scale * nh * nv / vh, g_scale * nh * nl / vh))` (`g_scale = 2.0` paint, `1.0` glass),
/// returning `(D * G / (nl * nv)) * (ct_ks * s * s)`.
///
/// Provenance: hedgehog3d_dll:0x1007b930
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn eval_retail_cook_torrance_specular(
    ndoth: f32,
    ndotv: f32,
    ndotl: f32,
    vdoth: f32,
    ct_b: f32,
    ct_m: f32,
    ct_ks: f32,
    shadow_s: f32,
    is_car_glass: bool,
) -> f32 {
    if ndoth <= 0.0 || ndotv <= 0.0 || ndotl <= 0.0 || vdoth <= 0.0 {
        return 0.0;
    }
    let nh = ndoth.max(1e-4);
    let nv = ndotv.max(1e-4);
    let nl = ndotl.max(1e-4);
    let vh = vdoth.max(1e-4);
    let inv_m2 = if ct_m != 0.0 {
        1.0 / (ct_m * ct_m)
    } else {
        1.0
    };
    let inv_nh2 = 1.0 / (nh * nh);
    let d = (ct_b / nh.powi(5)) * ((1.0 - inv_nh2) * inv_m2).exp2();
    // Exact shipped bytecode (`CarPaint1.vso` vs `CarGlass.vso`/`CarPlastic.vso`/`CarRim.vso`):
    // `min(r0.x, r0.y); min(r0.x, 0.5);` — paint then doubles (`add r0.x, r0.x, r0.x`) -> cap 1.0,
    // while glass/plastic/rim omit the doubling -> cap 0.5!
    let g_half = 0.5f32.min(nh * nv / vh).min(nh * nl / vh);
    let g = if is_car_glass { g_half } else { g_half * 2.0 };
    (d * g / (nl * nv)) * (ct_ks * shadow_s * shadow_s)
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct ShadowCascadeUniform {
    light_view_proj: [[f32; 4]; 4],
    meta: [u32; 4],
}

struct HeadlightUniforms {
    pos_l: [f32; 4],
    dir_l: [f32; 4],
    pos_r: [f32; 4],
    dir_r: [f32; 4],
    color: [f32; 4],
    params: [f32; 4],
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct DrawUniform {
    base_color: [f32; 4],
    flags: [f32; 4],
    extra: [f32; 4],
    spec_color: [f32; 4],
    inst_flags: [f32; 4],
    uv_scroll_01: [f32; 4],
    uv_scroll_spec: [f32; 4],
    car_shader_params: [f32; 4],
}

const INITIAL_INSTANCE_CAPACITY: usize = 16_384;
const INSTANCE_CHUNK_SIZE: usize = 64;
const DRAW_UNIFORM_SIZE: usize = std::mem::size_of::<DrawUniform>();

#[derive(Debug, Clone, Copy)]
struct HeadlightAnchors {
    left_local: glam::Vec3,
    right_local: glam::Vec3,
    beam_rgb: [f32; 3],
}

impl HeadlightAnchors {
    fn from_flares(flares: &[CarLightFlareDef]) -> Self {
        let mut left_local = glam::Vec3::new(0.55, 0.62, -1.95);
        let mut right_local = glam::Vec3::new(-0.55, 0.62, -1.95);
        let mut beam_rgb = [1.0f32, 0.96, 0.86];
        let mut found_rgb = false;
        let mut found_l = false;
        let mut found_r = false;
        for f in flares {
            if f.kind != CarLightKind::Headlight {
                continue;
            }
            let max_rgb = f.color_rgb[0].max(f.color_rgb[1]).max(f.color_rgb[2]);
            if !found_rgb && max_rgb >= 0.05 {
                beam_rgb = [
                    f.color_rgb[0].clamp(0.5, 1.0),
                    f.color_rgb[1].clamp(0.5, 1.0),
                    f.color_rgb[2].clamp(0.5, 1.0),
                ];
                found_rgb = true;
            }
            let part_bytes = f.car_part.as_bytes();
            let has_lf = contains_ascii_ci(part_bytes, b"_lf");
            let has_rf = contains_ascii_ci(part_bytes, b"_rf");
            let p = glam::Vec3::from(f.pos);
            if !found_l && (has_lf || (!has_rf && p.x >= 0.0)) {
                left_local = p;
                found_l = true;
            } else if !found_r && (has_rf || (!has_lf && p.x < 0.0)) {
                right_local = p;
                found_r = true;
            }
        }
        Self {
            left_local,
            right_local,
            beam_rgb,
        }
    }
}

/// Runtime retail `HedgeHog3D.dll` quality & LOD settings (`[Settings]` in `RichardBurnsRally.ini`,
/// `HH3D!0x100755a0..0x100771f0`, `RBR!0x0044c890`, `0x0044fa30`, `0x0044fa80`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RenderQualityConfig {
    pub preset: rbr_formats::ini::RenderQualityPreset,
    pub particle_quality: rbr_formats::ini::ParticleQualityPreset,
    /// `true` when active stage `map_id` is in `EXTENDED_DRAW_DISTANCE_MAPS` (`RBR!0x00466f50`).
    pub extended_draw_distance_map: bool,
    /// `[Settings] RenderCarShadow` (`SGraphicsSettings+0x0d`, default `true`).
    pub render_car_shadow: bool,
    /// `[Settings] UseCubicEnvironmentMaps` (`SGraphicsSettings+0x0f`, forcibly `false` on `Low`).
    pub use_cubic_env_maps: bool,
    /// Optional override for atmospheric scattering (`None` preserves authored stage `scatter_mode`).
    pub scatter_override: Option<bool>,
}

impl Default for RenderQualityConfig {
    fn default() -> Self {
        Self {
            preset: rbr_formats::ini::RenderQualityPreset::High,
            particle_quality: rbr_formats::ini::ParticleQualityPreset::High,
            extended_draw_distance_map: false,
            render_car_shadow: true,
            use_cubic_env_maps: true,
            scatter_override: None,
        }
    }
}

impl RenderQualityConfig {
    #[must_use]
    pub const fn from_rbr_ini(
        s: &rbr_formats::ini::RbrIniSettings,
        extended_draw_distance_map: bool,
    ) -> Self {
        let use_cubic = !matches!(s.render_quality, rbr_formats::ini::RenderQualityPreset::Low)
            && s.use_cubic_env_maps;
        Self {
            preset: s.render_quality,
            particle_quality: s.particle_quality,
            extended_draw_distance_map,
            render_car_shadow: s.render_car_shadow,
            use_cubic_env_maps: use_cubic,
            scatter_override: None,
        }
    }

    #[must_use]
    pub const fn lod_cutoffs(&self) -> rbr_formats::ini::RenderQualityLodCutoffs {
        self.preset
            .lod_cutoffs(self.extended_draw_distance_map, false)
    }

    #[must_use]
    pub const fn effective_cubic_env_maps(&self) -> bool {
        self.use_cubic_env_maps
            && !matches!(self.preset, rbr_formats::ini::RenderQualityPreset::Low)
    }
}

/// Live control inputs driving interior driver arm/steering/gearshift/handbrake pose blending
/// via `Misc/LM_Driver.ini` (`LocoMotion.dll!0x1001ea00`).
#[derive(Debug, Clone, Copy, Default)]
pub struct DriverAnimInput {
    pub steer_wheel_angle_rad: f32,
    /// Remaining duration (seconds) of an active gearshift pulse (`> 0.0` reaches for gear lever).
    pub gear_shift_timer_s: f32,
    /// Normalized handbrake pull (`0.0..=1.0`).
    pub handbrake_01: f32,
    /// Car-local inertial acceleration `[lat_g, vert_g, long_g]` driving `CSigIncarShake`
    /// clamped spine (`B_spine01`/`B_spine02`) and head (`B_head`) sway (`LocoMotion.dll!0x10023000`).
    pub shake_accel_local: [f32; 3],
}

/// Live world-space bone poses extracted from the active Rescue Helicopter rig
/// (`SGS/rescuechopper.sgs`, `RBR!0x004525d0` / `0x00452610` / `0x0049bbf0`).
#[derive(Debug, Clone, Copy)]
pub struct RescueHeliPose {
    /// World-space position of `"default"` fuselage bone (LH Y-up render space) for 3D `heli_g.wav`
    /// and downwash dust raycast (`RBR!0x0049bf90`).
    pub default_world: glam::Vec3,
    /// World-space position of `"Stretcher"` bone (LH Y-up render space) tracked by Mode-8 camera.
    pub stretcher_world: glam::Vec3,
    /// Estimated fuselage world velocity (`m/s`, LH Y-up render space) for 3D Doppler.
    pub velocity_world: glam::Vec3,
}

struct GpuDraw {
    layer: RenderLayer,
    lod: LodClass,
    bounds_center: glam::Vec3,
    bounds_half: glam::Vec3,
    bounds_min: glam::Vec3,
    bounds_max: glam::Vec3,
    min_draw_dist_sq: f32,
    max_draw_dist_sq: f32,
    vertex_offset: i32,
    first_index: u32,
    index_count: u32,
    tex_set_idx: usize,
    uniform_offset: u32,
    transform_slot: u32,
    light_switch: Option<(CarLightKind, bool)>,
    lamp_role: Option<CarLampRole>,
    crew_role: Option<CrewRole>,
    is_rearview_mirror: bool,
    is_player_car: bool,
    car_view_scope: CarViewScope,
    cockpit_part: crate::scene::CockpitPartKind,
    default_hidden_in_cockpit: bool,
    start_clock_lamp: Option<bool>,
    source_prop_id: Option<u32>,
    hidden: bool,
    is_foliage_sway: bool,
    cull_backface: bool,
}

#[derive(Clone, Copy)]
struct GpuCulledInstance {
    gpu: GpuInstance,
    bounds_center: glam::Vec3,
    bounds_half: glam::Vec3,
    bounds_min: glam::Vec3,
    bounds_max: glam::Vec3,
    min_draw_dist_sq: f32,
    max_draw_dist_sq: f32,
    lod: LodClass,
    source_prop_id: Option<u32>,
}

#[derive(Clone, Copy)]
struct GpuInstanceChunk {
    bounds_center: glam::Vec3,
    bounds_half: glam::Vec3,
    bounds_min: glam::Vec3,
    bounds_max: glam::Vec3,
    /// `0.0` means at least one instance in the chunk has no extra `max_draw_dist` cap.
    max_draw_dist_sq: f32,
    has_non_far: bool,
    has_non_near: bool,
    has_always_lod: bool,
    has_breakable_prop: bool,
    first_inst: usize,
    inst_count: usize,
}

struct GpuInstancedGroup {
    vertex_offset: i32,
    first_index: u32,
    index_count: u32,
    tex_set_idx: usize,
    uniform_offset: u32,
    transparent_uniform_offset: Option<u32>,
    alpha_cutout: bool,
    has_transparent_pass: bool,
    instances: Vec<GpuCulledInstance>,
    chunks: Vec<GpuInstanceChunk>,
}

#[derive(Default, Clone)]
struct InstancedPassSlices {
    shadow: [Range<u32>; SHADOW_CASCADE_COUNT],
    mirror: Range<u32>,
    env_cube: [Range<u32>; 6],
    main: Range<u32>,
    main_vis_min: glam::Vec3,
    main_vis_max: glam::Vec3,
}

#[derive(Clone)]
enum TransparentItem {
    Surface(usize),
    Instanced { group_idx: usize, range: Range<u32> },
}

/// Per-scene GPU buffers, sorted draw ranges, instanced groups, and lookup tables.
/// Isolated so `Renderer::reload_scene` can drop old stage VRAM before uploading a new stage.
struct SceneGpuResources {
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    draw_uniform_bind_group: wgpu::BindGroup,
    static_shadow_uniform_offset: u32,
    static_sway_shadow_uniform_offset: u32,
    instanced_shadow_uniform_offset: u32,
    tex_set_bind_groups: Vec<wgpu::BindGroup>,
    white_tex_set_idx: usize,
    unique_tex_sets: usize,
    unique_draw_uniforms: usize,
    total_logical_draws: usize,
    /// Preloaded `Maps/Clouds.lbs` camera-following cloud domes `(lowercase_stem, GpuDraw)`
    /// for zero-rebuild live `B`-key weather switching (`CHH_KClouds`).
    cloud_draws: Vec<(String, GpuDraw)>,
    draws: Vec<GpuDraw>,
    sky_solid_range: Range<usize>,
    opaque_range: Range<usize>,
    cutout_solid_range: Range<usize>,
    sky_cutout_range: Range<usize>,
    cutout_alpha_range: Range<usize>,
    transparent_range: Range<usize>,
    car_plastic_range: Range<usize>,
    reflection_range: Range<usize>,
    clip_planes_none_range: Range<usize>,
    clip_planes_ccw_range: Range<usize>,
    particle_occlusion_range: Range<usize>,
    instanced_groups: Vec<GpuInstancedGroup>,
    inst_opaque_range: Range<usize>,
    inst_cutout_solid_range: Range<usize>,
    inst_cutout_alpha_range: Range<usize>,
    authored_prop_ids: HashSet<u32>,
    char_draw_indices: Vec<Vec<usize>>,
    orig_draw_to_sorted: Vec<Option<usize>>,
    headlight_anchors: HeadlightAnchors,
    has_3d_mirror_mesh: bool,
    has_interior_cockpit_draws: bool,
    has_player_car: bool,
}

/// GPU-resident scene and render pipelines backed by `wgpu`.
pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    color_format: wgpu::TextureFormat,
    msaa_samples: u32,
    supports_bc: bool,
    adapter_name: String,

    tex_bgl: wgpu::BindGroupLayout,
    draw_bgl: wgpu::BindGroupLayout,
    /// 3×3 `(Repeat, Mirror, Clamp) × (Repeat, Mirror, Clamp)` sampler pool (`samplers[0]` = Repeat/Repeat; `RR-11`).
    samplers: [wgpu::Sampler; 9],
    default_white_view: wgpu::TextureView,
    default_normal_view: wgpu::TextureView,
    default_black_view: wgpu::TextureView,

    loaded_game_root: Option<PathBuf>,
    pipelines_compiled: u64,
    pipelines_reused: u64,
    scene_reloads: u64,
    game_root_atlas_uploads: u64,

    shadow_opaque_pipeline: wgpu::RenderPipeline,
    shadow_cutout_pipeline: wgpu::RenderPipeline,
    sky_pipeline: wgpu::RenderPipeline,
    /// Camera-following `Maps/Clouds.lbs` alpha-blended dome pipeline (`CHH_KClouds`, `depth_write = false`, `Always`).
    cloud_pipeline: wgpu::RenderPipeline,
    /// Pre-terrain depth-disabled Superbowl sky-dome pipelines (`HedgeHog3D.dll!0x1002f0c0`, `RR-6`).
    superbowl_solid_pipeline: wgpu::RenderPipeline,
    superbowl_cutout_pipeline: wgpu::RenderPipeline,
    opaque_pipeline: wgpu::RenderPipeline,
    double_sided_opaque_pipeline: wgpu::RenderPipeline,
    cutout_depth_pipeline: wgpu::RenderPipeline,
    cutout_pipeline: wgpu::RenderPipeline,
    /// Opacity-mapped `CarPlastic` pipeline (`ZWrite=true, AlphaBlend, Cull=None`; `RR-12`).
    car_plastic_blend_pipeline: wgpu::RenderPipeline,
    transparent_pipeline: wgpu::RenderPipeline,
    /// Backface-culled transparent pipeline for retail `CarGlass` / `CarIntGlass` windows
    /// (`HedgeHog3D.dll!0x1007b930` / `0x1001e168`: `D3DCULL_CW` so exterior and interior glass shells cull cleanly).
    car_transparent_pipeline: wgpu::RenderPipeline,
    /// Depth-only two-sided Z-write pipeline (`CULL=NONE`, `GreaterEqual`, `ColorWrites::empty()`)
    /// used by `.lbs` `(1, 4)` `ClipPlanes` Pass 1 & `.sgc` `pc_e_premove` (`0x10028ed0` / `0x10074ad0`).
    depth_only_none_pipeline: wgpu::RenderPipeline,
    /// Depth-only backface-culled Z-write pipeline (`CULL=CCW`, `GreaterEqual`, `ColorWrites::empty()`)
    /// used by `.lbs` `(1, 4)` `ClipPlanes` Pass 2 (`0x10028ed0`).
    depth_only_ccw_pipeline: wgpu::RenderPipeline,
    /// 1× depth-only `(none, ccw)` pair for rearview mirror & env-cubemap passes when `msaa_samples > 1`.
    depth_only_pipelines_1x: Option<(wgpu::RenderPipeline, wgpu::RenderPipeline)>,
    /// Single-pass 1× LDR cutout pipeline used by the 1× rearview mirror RTT pass.
    mirror_cutout_pipeline_1x: wgpu::RenderPipeline,
    /// 1× LDR pipelines `(sky, cloud, superbowl_solid, superbowl_cutout, opaque, double_sided_opaque)`
    /// used for the 1× rearview mirror & env-cubemap RTT passes when `msaa_samples > 1`.
    mirror_pipelines_1x: Option<(
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
    )>,

    frame_buffer: wgpu::Buffer,
    frame_bind_group: wgpu::BindGroup,
    shadow_frame_bind_group: wgpu::BindGroup,
    /// Extra multi-view uniform buffers + bind groups (reusing `frame_bgl` & `shadow_frame_bgl`,
    /// 0 extra scene pipelines) for `openRBRTriples` side monitors and `openRBRVR` right eye.
    extra_frame_buffers: [wgpu::Buffer; 2],
    extra_frame_bind_groups: [wgpu::BindGroup; 2],
    extra_shadow_frame_bind_groups: [wgpu::BindGroup; 2],
    shadow_cascade_buffers: [wgpu::Buffer; SHADOW_CASCADE_COUNT],
    shadow_cascade_bind_groups: [wgpu::BindGroup; SHADOW_CASCADE_COUNT],
    shadow_cascade_views: [wgpu::TextureView; SHADOW_CASCADE_COUNT],
    shadows_enabled: bool,
    shadow_mode: ShadowMode,
    render_quality_config: RenderQualityConfig,
    windscreen_params_override: Option<WindscreenShaderParams>,
    /// Retail 5-sample car ground-shadow moving average (`HedgeHog3D.dll!0x10001510`).
    car_shadow_ring: CarShadowRingBuffer,
    frustum_culling_enabled: bool,
    lod_culling_enabled: bool,
    high_quality_env_cubemap: bool,
    last_frame_stats: FrameRenderStats,

    scene_gpu: Option<SceneGpuResources>,
    instance_gpu_buffer: wgpu::Buffer,
    instance_gpu_capacity: usize,
    instance_cpu_scratch: Vec<GpuInstance>,
    instance_pass_slices: Vec<InstancedPassSlices>,
    cutout_vis_scratch: Vec<usize>,
    transparent_scratch: Vec<(TransparentItem, f32)>,
    skin_gpu_scratch: Vec<GpuVertex>,
    deform_local_scratch: Vec<[f32; 3]>,
    deform_scrape_scratch: Vec<f32>,
    knocked_props: std::collections::BTreeSet<u32>,
    knocked_prop_deltas: HashMap<u32, glam::Mat4>,
    water_anim_time_s: f32,

    atmosphere: Atmosphere,
    models: [glam::Mat4; MAX_MODEL_SLOTS],
    car_static_body_matrix: glam::Mat4,
    car_is_dynamic: bool,
    car_wheel_pivots: [glam::Vec3; 4],
    car_brakedisc_pivots: [glam::Vec3; 4],
    car_grunk_pivots: [glam::Vec3; 4],
    car_articulated_links: Vec<ArticulatedWheelLink>,
    passenger_gforce_vf: Option<(glam::Vec3, glam::Vec3)>,
    /// Stage A/B fidelity mode governing co-driver G-force shake (`STAGE-B-S2-4`) and 3D particle
    /// wind drag (`STAGE-B-S6-8`).
    fidelity_mode: rbr_formats::FidelityMode,
    pacenote_3d_mgr: PacenoteBillboardManager,
    pacenote_3d_vb: wgpu::Buffer,
    pacenote_3d_ib: wgpu::Buffer,
    pacenote_3d_draw_bg: wgpu::BindGroup,
    pacenote_3d_plate_tex_bg: wgpu::BindGroup,
    pacenote_3d_icon_tex: wgpu::Texture,
    pacenote_3d_icon_tex_bg: wgpu::BindGroup,
    pacenote_3d_plate_indices: u32,
    pacenote_3d_icon_indices: u32,
    car_wheels_centered: bool,
    ghost_wheels_centered: bool,
    car_wheel_camber: [f32; 4],
    car_steering_node_matrix: Option<glam::Mat4>,
    car_interior_steering_node_matrix: Option<glam::Mat4>,
    steer_wheel_angle_rad: f32,
    car_wiper_left_node: Option<(glam::Mat4, f32)>,
    car_wiper_right_node: Option<(glam::Mat4, f32)>,
    car_interior_wiper_left_node: Option<(glam::Mat4, f32)>,
    car_interior_wiper_right_node: Option<(glam::Mat4, f32)>,
    wiper_angle_rad: f32,
    car_panel_pivots: [glam::Vec3; 7],
    car_panel_hinge_pivots: [glam::Vec3; 7],
    car_bonnet_hinge_sign: f32,
    detached_panels: [DetachedPanelPose; 7],
    car_light_flares: Vec<CarLightFlareDef>,
    car_lights: VehicleLightState,
    car_light_damage: CarLightDamageState,
    headlight_damage: [f32; 2],
    /// Live per-wheel brake disc surface temperatures `[LF, RF, LB, RB]` in Kelvin
    /// (`>= 573.15 K` / 300 °C illuminates `e_brakedisc_*_lit` rotor overlays).
    brake_disc_temps_k: [f32; 4],
    car_wear_mud: [f32; 4],
    car_window_cracks: [f32; 4],
    deformable_car_meshes: Vec<DeformableCarMesh>,
    applied_deform_revision: Option<u32>,
    animated_characters: Vec<AnimatedCharacterInstance>,
    fence_cloth_sim: FenceClothSim,
    stage_animation_triggers: Vec<DlsAnimationTrigger>,
    force_birdstrike: bool,
    pending_birdstrike_impacts: Vec<glam::Vec3>,
    last_anim_elapsed_s: f32,
    rescue_heli_pose: Option<RescueHeliPose>,
    prev_rescue_heli_default: Option<glam::Vec3>,
    screen_fade_alpha: f32,
    impact_fade_alpha: f32,
    fps_readout: Option<f32>,
    replay_music_banner: Option<crate::hud::ReplayMusicBannerOverlay>,
    stage_region: String,
    stage_is_snow: bool,
    lm_driver_config: LmDriverConfig,
    driver_anim: DriverAnimInput,
    hide_driver_in_cockpit: bool,
    cockpit_interior_mode: bool,
    bumper_camera_mode: bool,
    cockpit_visibility: crate::scene::CockpitVisibilityOverrides,
    start_clock_matrix: Option<glam::Mat4>,
    start_clock_state: StartClockDisplayState,
    car_interior_mirror_pos: Option<glam::Vec3>,
    has_3d_mirror_mesh: bool,
    mirror_enabled: bool,
    virtual_mirror_visible: bool,
    mirror_renderer: RearviewMirrorRenderer,
    env_cubemap: EnvCubemapRenderer,
    ghost_wheel_pivots: [glam::Vec3; 4],
    frame_targets: Option<FrameTargets>,
    live_world_renderer: LiveWorldRenderer,
    sun_flare_renderer: SunFlareRenderer,
    sun_flares_enabled: bool,
    car_drop_shadow_ground_grid: Option<[[f32; 5]; 9]>,
    car_default_ground_y: f32,
    effects_renderer: EffectsRenderer,
    windscreen_renderer: WindscreenRenderer,
    post_process_renderer: PostProcessRenderer,
    shipped_sprite_textures_loaded: usize,
    hud_renderer: HudRenderer,
    rbrhud_gauge_renderer: RbrHudGaugeRenderer,
    rbrhud_overlay_renderer: RbrHudOverlayRenderer,
    rbrhud_telemetry: RbrHudTelemetrySnapshot,
    rbrhud_phase: RbrHudPhase,
    rbrhud_overlay_pack: RbrHudOverlayPack,
    rbrhud_dt_s: f32,
    frame_dt_s: f32,
    turntable_renderer: CarTurntableRenderer,
    hud_state: Option<HudState>,
    camera_editor_state: Option<crate::hud::CameraEditorOverlay>,
    menu_state: Option<MenuOverlayState>,
    loading_state: Option<LoadingOverlayState>,
    setup_state: Option<SetupOverlayState>,
    triples_state: TriplesRenderState,
    triples_half_hz_cache: TriplesHalfHzCache,
    vr_state: VrRenderState,
    vr_quad_renderer: VrQuadRenderer,
    gauger_state: GaugerOverlayState,
    gauger_telemetry: GaugerTelemetryInput,
}

impl Renderer {
    /// Creates a headless GPU device + renderer and uploads `scene` to VRAM.
    pub fn new_headless(scene: &SceneData) -> Result<Self> {
        Self::new_headless_with_config(scene, RendererConfig::default())
    }

    /// Creates a headless GPU device + renderer with an explicit [`RendererConfig`].
    pub fn new_headless_with_config(
        scene: &SceneData,
        mut config: RendererConfig,
    ) -> Result<Self> {
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
            apply_limit_buckets: false,
        }))
        .map_err(|e| RenderError::Gpu(format!("no compatible GPU adapter found: {e}")))?;

        let (device, queue, supports_bc) = request_device(&adapter)?;
        let adapter_name = format!("{} ({:?})", adapter.get_info().name, adapter.get_info().backend);
        let requested_msaa = sanitize_msaa_samples(config.msaa_samples);
        config.msaa_samples = if requested_msaa > 1
            && adapter_supports_msaa_4x(&adapter, config.color_format)
            && adapter_supports_msaa_4x(&adapter, wgpu::TextureFormat::Rgba8UnormSrgb)
        {
            requested_msaa
        } else {
            1
        };
        Self::from_device(device, queue, supports_bc, adapter_name, config, scene)
    }

    /// Creates a renderer using an externally created device/queue (for interactive `winit` surfaces).
    pub fn from_device(
        device: wgpu::Device,
        queue: wgpu::Queue,
        supports_bc: bool,
        adapter_name: String,
        config: RendererConfig,
        scene: &SceneData,
    ) -> Result<Self> {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });

        // Basic `@binding(0) frame` layout shared by effects & car light flares.
        let shadow_frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow_frame_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        // Shadow depth-pass layout: `@binding(0) frame` + `@binding(3) shadow_cascade` (per-cascade matrix).
        let shadow_pass_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow_pass_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: wgpu::BufferSize::new(
                            std::mem::size_of::<ShadowCascadeUniform>() as u64,
                        ),
                    },
                    count: None,
                },
            ],
        });

        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::Cube,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });

        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tex_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });

        let draw_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("draw_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<DrawUniform>() as u64
                    ),
                },
                count: None,
            }],
        });

        let sky_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky_layout"),
            bind_group_layouts: &[Some(&frame_bgl)],
            immediate_size: 0,
        });
        let shadow_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow_layout"),
            bind_group_layouts: &[Some(&shadow_pass_bgl), Some(&tex_bgl), Some(&draw_bgl)],
            immediate_size: 0,
        });
        let geom_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("geom_layout"),
            bind_group_layouts: &[Some(&frame_bgl), Some(&tex_bgl), Some(&draw_bgl)],
            immediate_size: 0,
        });

        let shadow_depth_state = Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: Some(true),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState {
                constant: 2,
                slope_scale: 2.0,
                clamp: 0.0,
            },
        });
        let shadow_opaque_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("shadow_opaque_pipeline"),
                layout: Some(&shadow_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow"),
                    buffers: &[Some(GpuVertex::LAYOUT), Some(GpuInstance::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: None,
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: shadow_depth_state.clone(),
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            });
        let shadow_cutout_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("shadow_cutout_pipeline"),
                layout: Some(&shadow_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow_cutout"),
                    buffers: &[Some(GpuVertex::LAYOUT), Some(GpuInstance::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_shadow_cutout"),
                    targets: &[],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: shadow_depth_state,
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            });

        let msaa_samples = sanitize_msaa_samples(config.msaa_samples);

        let make_sky_pipeline = |label: &str, sample_count: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&sky_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_sky"),
                    buffers: &[],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_sky"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: config.color_format,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(wgpu::CompareFunction::Always),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: sample_count,
                    ..Default::default()
                },
                multiview_mask: None,
                cache: None,
            })
        };

        let make_geom_pipeline = |label: &str,
                                  frag_entry: &str,
                                  cull_mode: Option<wgpu::Face>,
                                  depth_write: bool,
                                  depth_compare: wgpu::CompareFunction,
                                  write_mask: wgpu::ColorWrites,
                                  blend: Option<wgpu::BlendState>,
                                  sample_count: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&geom_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Some(GpuVertex::LAYOUT), Some(GpuInstance::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(frag_entry),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: config.color_format,
                        blend,
                        write_mask,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(depth_compare),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: sample_count,
                    ..Default::default()
                },
                multiview_mask: None,
                cache: None,
            })
        };

        let sky_pipeline = make_sky_pipeline("sky_pipeline", msaa_samples);
        let cloud_pipeline = make_geom_pipeline(
            "cloud_pipeline",
            "fs_main_opaque",
            None,
            false,
            wgpu::CompareFunction::Always,
            wgpu::ColorWrites::ALL,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            msaa_samples,
        );
        let superbowl_solid_pipeline = make_geom_pipeline(
            "superbowl_solid_pipeline",
            "fs_main_opaque",
            None,
            false,
            wgpu::CompareFunction::Always,
            wgpu::ColorWrites::ALL,
            None,
            msaa_samples,
        );
        let superbowl_cutout_pipeline = make_geom_pipeline(
            "superbowl_cutout_pipeline",
            "fs_main_cutout",
            None,
            false,
            wgpu::CompareFunction::Always,
            wgpu::ColorWrites::ALL,
            None,
            msaa_samples,
        );
        let opaque_pipeline = make_geom_pipeline(
            "opaque_pipeline",
            "fs_main_opaque",
            Some(wgpu::Face::Back),
            true,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::ALL,
            None,
            msaa_samples,
        );
        let double_sided_opaque_pipeline = make_geom_pipeline(
            "double_sided_opaque_pipeline",
            "fs_main_opaque",
            None,
            true,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::ALL,
            None,
            msaa_samples,
        );
        let cutout_depth_pipeline = make_geom_pipeline(
            "cutout_depth_pipeline",
            "fs_cutout_depth",
            None,
            true,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::empty(),
            None,
            msaa_samples,
        );
        let cutout_pipeline = make_geom_pipeline(
            "cutout_pipeline",
            "fs_main_cutout",
            None,
            false,
            wgpu::CompareFunction::Equal,
            wgpu::ColorWrites::ALL,
            None,
            msaa_samples,
        );
        let car_plastic_blend_pipeline = make_geom_pipeline(
            "car_plastic_blend_pipeline",
            "fs_main_cutout",
            None,
            true,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::ALL,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            msaa_samples,
        );
        let transparent_pipeline = make_geom_pipeline(
            "transparent_pipeline",
            "fs_main_opaque",
            None,
            false,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::ALL,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            msaa_samples,
        );
        let car_transparent_pipeline = make_geom_pipeline(
            "car_transparent_pipeline",
            "fs_main_opaque",
            Some(wgpu::Face::Back),
            false,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::ALL,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            msaa_samples,
        );
        let depth_only_none_pipeline = make_geom_pipeline(
            "depth_only_none_pipeline",
            "fs_depth_only",
            None,
            true,
            wgpu::CompareFunction::GreaterEqual,
            wgpu::ColorWrites::empty(),
            None,
            msaa_samples,
        );
        let depth_only_ccw_pipeline = make_geom_pipeline(
            "depth_only_ccw_pipeline",
            "fs_depth_only",
            Some(wgpu::Face::Back),
            true,
            wgpu::CompareFunction::GreaterEqual,
            wgpu::ColorWrites::empty(),
            None,
            msaa_samples,
        );
        let depth_only_pipelines_1x = if msaa_samples > 1 {
            Some((
                make_geom_pipeline(
                    "depth_only_none_pipeline_1x",
                    "fs_depth_only",
                    None,
                    true,
                    wgpu::CompareFunction::GreaterEqual,
                    wgpu::ColorWrites::empty(),
                    None,
                    1,
                ),
                make_geom_pipeline(
                    "depth_only_ccw_pipeline_1x",
                    "fs_depth_only",
                    Some(wgpu::Face::Back),
                    true,
                    wgpu::CompareFunction::GreaterEqual,
                    wgpu::ColorWrites::empty(),
                    None,
                    1,
                ),
            ))
        } else {
            None
        };
        let mirror_cutout_pipeline_1x = make_geom_pipeline(
            "mirror_cutout_pipeline_1x",
            "fs_main_cutout",
            None,
            true,
            wgpu::CompareFunction::Greater,
            wgpu::ColorWrites::ALL,
            None,
            1,
        );
        let mirror_pipelines_1x = if msaa_samples > 1 {
            Some((
                make_sky_pipeline("mirror_sky_pipeline_1x", 1),
                make_geom_pipeline(
                    "mirror_cloud_pipeline_1x",
                    "fs_main_opaque",
                    None,
                    false,
                    wgpu::CompareFunction::Always,
                    wgpu::ColorWrites::ALL,
                    Some(wgpu::BlendState::ALPHA_BLENDING),
                    1,
                ),
                make_geom_pipeline(
                    "mirror_superbowl_solid_pipeline_1x",
                    "fs_main_opaque",
                    None,
                    false,
                    wgpu::CompareFunction::Always,
                    wgpu::ColorWrites::ALL,
                    None,
                    1,
                ),
                make_geom_pipeline(
                    "mirror_superbowl_cutout_pipeline_1x",
                    "fs_main_cutout",
                    None,
                    false,
                    wgpu::CompareFunction::Always,
                    wgpu::ColorWrites::ALL,
                    None,
                    1,
                ),
                make_geom_pipeline(
                    "mirror_opaque_pipeline_1x",
                    "fs_main_opaque",
                    Some(wgpu::Face::Back),
                    true,
                    wgpu::CompareFunction::Greater,
                    wgpu::ColorWrites::ALL,
                    None,
                    1,
                ),
                make_geom_pipeline(
                    "mirror_double_sided_opaque_pipeline_1x",
                    "fs_main_opaque",
                    None,
                    true,
                    wgpu::CompareFunction::Greater,
                    wgpu::ColorWrites::ALL,
                    None,
                    1,
                ),
            ))
        } else {
            None
        };

        // 3-cascade directional CSM shadow map (`2048 × 2048 × 3` `Depth32Float` array).
        let shadow_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow_csm_array_tex"),
            size: wgpu::Extent3d {
                width: SHADOW_MAP_SIZE,
                height: SHADOW_MAP_SIZE,
                depth_or_array_layers: SHADOW_CASCADE_COUNT as u32,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let shadow_array_view = shadow_tex.create_view(&wgpu::TextureViewDescriptor {
            label: Some("shadow_csm_array_view"),
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            base_array_layer: 0,
            array_layer_count: Some(SHADOW_CASCADE_COUNT as u32),
            ..Default::default()
        });
        let shadow_cascade_views: [wgpu::TextureView; SHADOW_CASCADE_COUNT] =
            std::array::from_fn(|layer| {
                shadow_tex.create_view(&wgpu::TextureViewDescriptor {
                    label: Some("shadow_cascade_layer_view"),
                    dimension: Some(wgpu::TextureViewDimension::D2),
                    base_array_layer: layer as u32,
                    array_layer_count: Some(1),
                    ..Default::default()
                })
            });
        let shadow_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow_cmp_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });

        let frame_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("frame_uniform_buf"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shadow_frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow_frame_bg"),
            layout: &shadow_frame_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: frame_buffer.as_entire_binding(),
            }],
        });
        let shadow_cascade_buffers: [wgpu::Buffer; SHADOW_CASCADE_COUNT] =
            std::array::from_fn(|_| {
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("shadow_cascade_uniform_buf"),
                    size: std::mem::size_of::<ShadowCascadeUniform>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            });
        let shadow_cascade_bind_groups: [wgpu::BindGroup; SHADOW_CASCADE_COUNT] =
            std::array::from_fn(|c| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("shadow_cascade_pass_bg"),
                    layout: &shadow_pass_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: frame_buffer.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: shadow_cascade_buffers[c].as_entire_binding(),
                        },
                    ],
                })
            });
        let env_cubemap = EnvCubemapRenderer::new(
            &device,
            &queue,
            &frame_bgl,
            &shadow_array_view,
            &shadow_sampler,
            config.color_format,
            std::mem::size_of::<FrameUniform>() as u64,
        );
        let frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("frame_bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: frame_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&shadow_array_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(&env_cubemap.env_cube_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::Sampler(&env_cubemap.env_sampler),
                },
            ],
        });
        let extra_frame_buffers: [wgpu::Buffer; 2] = std::array::from_fn(|i| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(if i == 0 {
                    "frame_uniform_buf_extra_1"
                } else {
                    "frame_uniform_buf_extra_2"
                }),
                size: std::mem::size_of::<FrameUniform>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        });
        let extra_frame_bind_groups: [wgpu::BindGroup; 2] = std::array::from_fn(|i| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("frame_bg_extra"),
                layout: &frame_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: extra_frame_buffers[i].as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&shadow_array_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::TextureView(&env_cubemap.env_cube_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: wgpu::BindingResource::Sampler(&env_cubemap.env_sampler),
                    },
                ],
            })
        });
        let extra_shadow_frame_bind_groups: [wgpu::BindGroup; 2] = std::array::from_fn(|i| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("shadow_frame_bg_extra"),
                layout: &shadow_frame_bgl,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: extra_frame_buffers[i].as_entire_binding(),
                }],
            })
        });
        let vr_quad_renderer = VrQuadRenderer::new(&device, config.color_format);
        let triples_half_hz_cache = TriplesHalfHzCache::new(&device, config.color_format);

        let samplers: [wgpu::Sampler; 9] = std::array::from_fn(|idx| {
            device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("rbr_sampler"),
                address_mode_u: sampler_wgpu_mode(idx / 3),
                address_mode_v: sampler_wgpu_mode(idx % 3),
                address_mode_w: wgpu::AddressMode::ClampToEdge,
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                mipmap_filter: wgpu::MipmapFilterMode::Linear,
                anisotropy_clamp: 8,
                ..Default::default()
            })
        });

        // Persistent 1×1 neutral fallback textures kept alive across scene swaps so sub-renderers
        // (`LiveWorldRenderer`, `RearviewMirrorRenderer`) never retain stale scene texture views.
        // Upload `<flat_normal>` in linear UNORM space (`[128, 128, 255]` -> `(0, 0, +1)` tangent normal; `RR-5`).
        let default_white_view =
            upload_rgba8(&device, &queue, "<default_white>", 1, 1, &[255, 255, 255, 255]);
        let default_normal_view = upload_rgba8_with_space(
            &device,
            &queue,
            "<flat_normal>",
            1,
            1,
            &[128, 128, 255, 255],
            true,
        );
        let default_black_view =
            upload_rgba8(&device, &queue, "<black>", 1, 1, &[0, 0, 0, 255]);

        let mut rbrhud_gauge_renderer = RbrHudGaugeRenderer::new(&device);
        let mut rbrhud_gauge_views = rbrhud_gauge_renderer.load_for_scene(&device, &queue, scene);
        let mut rbrhud_overlay_renderer = RbrHudOverlayRenderer::new(&device, config.color_format);
        rbrhud_overlay_renderer.set_game_root(scene.game_root.as_deref());

        let scene_gpu = build_scene_gpu_resources(
            &device,
            &queue,
            supports_bc,
            &tex_bgl,
            &draw_bgl,
            &samplers,
            &default_white_view,
            &default_normal_view,
            &default_black_view,
            scene,
            &mut rbrhud_gauge_views,
        );
        let has_3d_mirror_mesh = scene_gpu.has_3d_mirror_mesh;

        let instance_gpu_capacity = INITIAL_INSTANCE_CAPACITY;
        let instance_gpu_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("static_instance_vb"),
            size: (instance_gpu_capacity * std::mem::size_of::<GpuInstance>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(
            &instance_gpu_buffer,
            0,
            bytemuck::bytes_of(&GpuInstance::IDENTITY),
        );

        let prop_draw_uniform = DrawUniform {
            base_color: [1.0, 1.0, 1.0, 1.0],
            flags: [0.0, 0.0, 0.0, 1.0], // lit = 1.0 (uses per-vertex RGB color)
            extra: [0.0, 12.0, 0.0, 0.0], // slot 0 = world space
            spec_color: [1.0, 1.0, 0.15, 0.0],
            inst_flags: [0.0; 4],
            uv_scroll_01: [0.0; 4],
            uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
            car_shader_params: [0.0, 1.0, 3.0, 0.55],
        };
        let clock_draw_uniform = DrawUniform {
            base_color: [1.0, 1.0, 1.0, 1.0],
            flags: [0.0, 0.0, 0.0, 0.0], // opaque unlit LED board (`HedgeHog3D.dll!0x100706c0`)
            extra: [0.0, 0.0, 0.0, 0.0],
            spec_color: [1.0, 1.0, 1.0, 1.25], // self-lit LEDs
            inst_flags: [0.0; 4],
            uv_scroll_01: [0.0; 4],
            uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
            car_shader_params: [0.0, 1.0, 3.0, 0.55],
        };
        let live_world_renderer = LiveWorldRenderer::new(
            &device,
            &queue,
            &shadow_frame_bgl,
            &draw_bgl,
            &tex_bgl,
            &samplers[0],
            &default_white_view,
            config.color_format,
            msaa_samples,
            bytemuck::bytes_of(&prop_draw_uniform),
            bytemuck::bytes_of(&clock_draw_uniform),
            scene.game_root.as_deref(),
        );
        let mirror_renderer = RearviewMirrorRenderer::new(
            &device,
            &frame_bgl,
            &tex_bgl,
            &shadow_array_view,
            &shadow_sampler,
            &env_cubemap.env_cube_view,
            &env_cubemap.env_sampler,
            &samplers[0],
            &default_white_view,
            config.color_format,
            std::mem::size_of::<FrameUniform>() as u64,
        );
        let lm_driver_config = scene
            .game_root
            .as_deref()
            .map(load_lm_driver_config)
            .unwrap_or_default();

        let models = initial_models_for_scene(scene);

        let atlases =
            ShippedSpriteAtlases::load_for_region(scene.game_root.as_deref(), &scene.stage_region);
        let shipped_sprite_textures_loaded = atlases.shipped_textures_loaded;

        // Zero-new-pipeline 3D in-world pacenote billboard resources (`RBR!0x00576680`, `0x00574440`):
        // rendered on existing `&self.transparent_pipeline` (`spec_color.w = 1.0` self-lit).
        let pacenote_3d_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pacenote_3d_vb"),
            size: (PacenoteBillboardManager::MAX_BILLBOARDS * 2 * 4 * std::mem::size_of::<GpuVertex>())
                as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut pn_idx = Vec::with_capacity(PacenoteBillboardManager::MAX_BILLBOARDS * 6);
        for q in 0..PacenoteBillboardManager::MAX_BILLBOARDS as u32 {
            let b = q * 4;
            pn_idx.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let pacenote_3d_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pacenote_3d_ib"),
            size: (pn_idx.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: true,
        });
        pacenote_3d_ib
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped 3d pacenote IB")
            .copy_from_slice(bytemuck::cast_slice(&pn_idx));
        pacenote_3d_ib.unmap();
        let pacenote_3d_draw_uniform = DrawUniform {
            base_color: [1.0, 1.0, 1.0, 1.0],
            flags: [0.0, 0.0, 0.0, 0.0],
            extra: [0.0, 0.0, 0.0, 0.0],
            spec_color: [1.0, 1.0, 1.0, 1.0], // unlit self-illuminated billboard
            // Bit 4096 = `mod_vcol_alpha` (distance-fade alpha `0x00574649`);
            // Bit 128  = disable stage fog (`shader.wgsl:1391`, matching unlit/unfogged `0x005748c9`).
            inst_flags: [0.0, 0.0, 0.0, 4096.0 + 128.0],
            uv_scroll_01: [0.0; 4],
            uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
            car_shader_params: [0.0, 1.0, 3.0, 0.55],
        };
        let pacenote_3d_draw_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pacenote_3d_draw_uniform_buf"),
            size: std::mem::size_of::<DrawUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&pacenote_3d_draw_buf, 0, bytemuck::bytes_of(&pacenote_3d_draw_uniform));
        let pacenote_3d_draw_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pacenote_3d_draw_bg"),
            layout: &draw_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &pacenote_3d_draw_buf,
                    offset: 0,
                    size: std::num::NonZeroU64::new(std::mem::size_of::<DrawUniform>() as u64),
                }),
            }],
        });
        let plate_rgba = generate_rounded_plate_rgba(64);
        let plate_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("pacenote_3d_plate_tex"),
            size: wgpu::Extent3d { width: 64, height: 64, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &plate_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &plate_rgba,
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(64 * 4), rows_per_image: Some(64) },
            wgpu::Extent3d { width: 64, height: 64, depth_or_array_layers: 1 },
        );
        let plate_view = plate_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let pacenote_3d_plate_tex_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pacenote_3d_plate_tex_bg"),
            layout: &tex_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&plate_view) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&default_white_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(&default_white_view) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&default_white_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(&samplers[0]) },
            ],
        });
        let pn_icon_atlas = HudIconAtlas::load(scene.game_root.as_deref());
        let pacenote_3d_icon_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("pacenote_3d_icon_tex"),
            size: wgpu::Extent3d {
                width: pn_icon_atlas.width,
                height: pn_icon_atlas.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &pacenote_3d_icon_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &pn_icon_atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(pn_icon_atlas.width * 4),
                rows_per_image: Some(pn_icon_atlas.height),
            },
            wgpu::Extent3d {
                width: pn_icon_atlas.width,
                height: pn_icon_atlas.height,
                depth_or_array_layers: 1,
            },
        );
        let pn_icon_view = pacenote_3d_icon_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let pacenote_3d_icon_tex_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pacenote_3d_icon_tex_bg"),
            layout: &tex_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&pn_icon_view) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&default_white_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(&default_white_view) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&default_white_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(&samplers[0]) },
            ],
        });
        let mut effects_renderer = EffectsRenderer::new(
            &device,
            &queue,
            &shadow_frame_bgl,
            config.color_format,
            msaa_samples,
            &atlases,
        );
        effects_renderer.set_precipitation(
            scene.atmosphere.weather_kind.is_snow(),
            scene.atmosphere.precipitation_intensity,
        );
        effects_renderer.set_antennas(&scene.car_antenna_chains);
        let sun_flare_renderer = SunFlareRenderer::new(
            &device,
            &queue,
            config.color_format,
            msaa_samples,
            scene.game_root.as_deref(),
        );
        let sun_flares_enabled = scene.game_root.is_some() || scene.atmosphere.scatter_mode >= 1;
        let car_default_ground_y = if scene.car_initial_body_matrix.w_axis.y.is_finite() {
            scene.car_initial_body_matrix.w_axis.y
        } else {
            0.0
        };
        let mut windscreen_renderer =
            WindscreenRenderer::new(&device, &queue, config.color_format, &atlases);
        windscreen_renderer.set_car_windscreen_aspect(scene.windscreen_quad_aspect);
        windscreen_renderer.set_car_wiper_pivots(scene.windscreen_wiper_pivots);
        let post_process_renderer = PostProcessRenderer::new(&device, config.color_format);
        let hud_renderer =
            HudRenderer::new(&device, &queue, config.color_format, scene.game_root.as_deref());
        let turntable_renderer =
            CarTurntableRenderer::new(&device, &queue, config.color_format, msaa_samples);

        // Exact count of `wgpu::RenderPipeline`s compiled in `from_device` across `Renderer` and
        // all persistent sub-renderers (`44` at MSAA 1×, `52` at MSAA 4× with 1× mirror/env variants).
        let core_pipelines = if mirror_pipelines_1x.is_some() { 24u64 } else { 16u64 };
        let sub_pipelines = 2 + 1 + 1 + 1 + 2 + 1 + 3 + 10 + 2 + PostProcessRenderer::PIPELINE_COUNT as u64;
        let pipelines_compiled = core_pipelines + sub_pipelines;
        let loaded_game_root = scene.game_root.clone();
        let game_root_atlas_uploads = u64::from(loaded_game_root.is_some());

        let fence_cloth_sim = build_remapped_fence_sim(&scene.fence_chains, &scene_gpu.orig_draw_to_sorted);
        Ok(Self {
            device,
            queue,
            color_format: config.color_format,
            msaa_samples,
            supports_bc,
            adapter_name,
            tex_bgl,
            draw_bgl,
            samplers,
            default_white_view,
            default_normal_view,
            default_black_view,
            loaded_game_root,
            pipelines_compiled,
            pipelines_reused: 0,
            scene_reloads: 0,
            game_root_atlas_uploads,
            shadow_opaque_pipeline,
            shadow_cutout_pipeline,
            sky_pipeline,
            cloud_pipeline,
            superbowl_solid_pipeline,
            superbowl_cutout_pipeline,
            opaque_pipeline,
            double_sided_opaque_pipeline,
            cutout_depth_pipeline,
            cutout_pipeline,
            car_plastic_blend_pipeline,
            transparent_pipeline,
            car_transparent_pipeline,
            depth_only_none_pipeline,
            depth_only_ccw_pipeline,
            depth_only_pipelines_1x,
            mirror_cutout_pipeline_1x,
            mirror_pipelines_1x,
            frame_buffer,
            frame_bind_group,
            shadow_frame_bind_group,
            extra_frame_buffers,
            extra_frame_bind_groups,
            extra_shadow_frame_bind_groups,
            shadow_cascade_buffers,
            shadow_cascade_bind_groups,
            shadow_cascade_views,
            shadows_enabled: true,
            shadow_mode: scene.shadow_mode,
            render_quality_config: RenderQualityConfig::default(),
            windscreen_params_override: None,
            car_shadow_ring: CarShadowRingBuffer::new(),
            frustum_culling_enabled: true,
            lod_culling_enabled: true,
            high_quality_env_cubemap: config.high_quality_env_cubemap,
            last_frame_stats: FrameRenderStats::default(),
            scene_gpu: Some(scene_gpu),
            instance_gpu_buffer,
            instance_gpu_capacity,
            instance_cpu_scratch: Vec::with_capacity(4096),
            instance_pass_slices: Vec::new(),
            cutout_vis_scratch: Vec::with_capacity(256),
            transparent_scratch: Vec::with_capacity(256),
            skin_gpu_scratch: Vec::new(),
            deform_local_scratch: Vec::new(),
            deform_scrape_scratch: Vec::new(),
            knocked_props: std::collections::BTreeSet::new(),
            knocked_prop_deltas: HashMap::new(),
            water_anim_time_s: 0.0,
            atmosphere: scene.atmosphere,
            models,
            car_static_body_matrix: scene.car_initial_body_matrix,
            car_is_dynamic: scene.car_is_dynamic,
            car_wheel_pivots: scene.car_wheel_pivots,
            car_brakedisc_pivots: scene.car_brakedisc_pivots,
            car_grunk_pivots: scene.car_grunk_pivots,
            car_articulated_links: scene.car_articulated_links.clone(),
            passenger_gforce_vf: None,
            fidelity_mode: rbr_formats::FidelityMode::default(),
            pacenote_3d_mgr: PacenoteBillboardManager::new(),
            pacenote_3d_vb,
            pacenote_3d_ib,
            pacenote_3d_draw_bg,
            pacenote_3d_plate_tex_bg,
            pacenote_3d_icon_tex,
            pacenote_3d_icon_tex_bg,
            pacenote_3d_plate_indices: 0,
            pacenote_3d_icon_indices: 0,
            car_wheels_centered: scene.car_wheels_centered,
            ghost_wheels_centered: scene.ghost_wheels_centered,
            car_wheel_camber: [0.0; 4],
            car_steering_node_matrix: scene.car_steering_node_matrix,
            car_interior_steering_node_matrix: scene.car_interior_steering_node_matrix,
            steer_wheel_angle_rad: 0.0,
            car_wiper_left_node: scene.car_wiper_left_node,
            car_wiper_right_node: scene.car_wiper_right_node,
            car_interior_wiper_left_node: scene.car_interior_wiper_left_node,
            car_interior_wiper_right_node: scene.car_interior_wiper_right_node,
            wiper_angle_rad: 0.0,
            car_panel_pivots: scene.car_panel_pivots,
            car_panel_hinge_pivots: scene.car_panel_hinge_pivots,
            car_bonnet_hinge_sign: scene.car_bonnet_hinge_sign,
            detached_panels: [DetachedPanelPose::default(); 7],
            car_light_flares: scene.car_light_flares.clone(),
            car_lights: VehicleLightState::default(),
            car_light_damage: CarLightDamageState::default(),
            headlight_damage: [0.0; 2],
            brake_disc_temps_k: [293.15; 4],
            car_wear_mud: [0.056, 0.037, 0.013, 0.0],
            car_window_cracks: [0.0; 4],
            deformable_car_meshes: scene.deformable_car_meshes.clone(),
            applied_deform_revision: Some(0),
            animated_characters: scene.animated_characters.clone(),
            fence_cloth_sim,
            stage_animation_triggers: scene.stage_animation_triggers.clone(),
            force_birdstrike: false,
            pending_birdstrike_impacts: Vec::new(),
            last_anim_elapsed_s: 0.0,
            rescue_heli_pose: None,
            prev_rescue_heli_default: None,
            screen_fade_alpha: 0.0,
            impact_fade_alpha: 0.0,
            fps_readout: None,
            replay_music_banner: None,
            stage_region: scene.stage_region.clone(),
            stage_is_snow: scene.atmosphere.weather_kind.is_snow(),
            lm_driver_config,
            driver_anim: DriverAnimInput::default(),
            hide_driver_in_cockpit: false,
            cockpit_interior_mode: false,
            bumper_camera_mode: false,
            cockpit_visibility: crate::scene::CockpitVisibilityOverrides::default(),
            start_clock_matrix: scene.start_clock_matrix,
            start_clock_state: StartClockDisplayState::default(),
            car_interior_mirror_pos: scene.car_crew_anchors.interior_mirror_pos,
            has_3d_mirror_mesh,
            mirror_enabled: true,
            virtual_mirror_visible: false,
            mirror_renderer,
            env_cubemap,
            ghost_wheel_pivots: scene.ghost_wheel_pivots,
            frame_targets: None,
            live_world_renderer,
            sun_flare_renderer,
            sun_flares_enabled,
            car_drop_shadow_ground_grid: None,
            car_default_ground_y,
            effects_renderer,
            windscreen_renderer,
            post_process_renderer,
            shipped_sprite_textures_loaded,
            hud_renderer,
            rbrhud_gauge_renderer,
            rbrhud_overlay_renderer,
            rbrhud_telemetry: RbrHudTelemetrySnapshot::default(),
            rbrhud_phase: RbrHudPhase::InRace,
            rbrhud_overlay_pack: RbrHudOverlayPack::Off,
            rbrhud_dt_s: 0.0,
            frame_dt_s: 0.0,
            turntable_renderer,
            hud_state: None,
            camera_editor_state: None,
            menu_state: None,
            loading_state: None,
            setup_state: None,
            triples_state: TriplesRenderState::default(),
            triples_half_hz_cache,
            vr_state: VrRenderState::default(),
            vr_quad_renderer,
            gauger_state: GaugerOverlayState::default(),
            gauger_telemetry: GaugerTelemetryInput::default(),
        })
    }

    /// Swaps the active stage/car GPU scene in place while reusing all compiled render pipelines,
    /// bind group layouts, samplers, shadow CSM targets, direct-LDR MSAA frame targets, mirror
    /// RTT, HUD font/icon atlases, and shipped sprite arrays (zero pipeline recompilation and
    /// zero peak-VRAM doubling).
    pub fn reload_scene(&mut self, scene: &SceneData) {
        self.reload_scene_inner(scene, true);
    }

    /// Swaps the active 3D Launcher/Service Park/Podium backdrop scene in place with **zero**
    /// pipeline recompilation while preserving `turntable_renderer` and `menu_state` so the live
    /// 3D turntable showroom card stays uninterrupted across backdrop transitions.
    pub fn reload_scene_keep_turntable(&mut self, scene: &SceneData) {
        self.reload_scene_inner(scene, false);
    }

    fn reload_scene_inner(&mut self, scene: &SceneData, clear_turntable_and_overlays: bool) {
        // 1. Release old stage/car GPU buffers & textures BEFORE allocating the new scene so
        //    switching between heavy BTB stages never doubles peak VRAM.
        self.scene_gpu = None;
        let _ = self.device.poll(wgpu::PollType::Poll);

        // 2. Lazily upgrade/refresh the 4 game-root-backed atlases if `scene.game_root` transitioned
        //    (e.g. interactive startup `SceneData::new()` (`None`) -> first loaded stage (`Some`)).
        if scene.game_root.is_some() && scene.game_root != self.loaded_game_root {
            let root = scene.game_root.as_deref();
            let atlases = ShippedSpriteAtlases::load_for_region(root, &scene.stage_region);
            self.shipped_sprite_textures_loaded = atlases.shipped_textures_loaded;
            self.effects_renderer.reload_atlases(&self.queue, &atlases);
            self.windscreen_renderer.reload_atlases(&self.queue, &atlases);
            self.live_world_renderer.reload_start_clock_texture(
                &self.device,
                &self.queue,
                &self.tex_bgl,
                &self.samplers[0],
                &self.default_white_view,
                root,
            );
            self.sun_flare_renderer.reload_assets(&self.queue, root);
            self.hud_renderer.reload_icon_atlas(&self.queue, root);
            self.hud_renderer.reload_countdown_atlas(&self.queue, root);
            let pn_icon_atlas = HudIconAtlas::load(root);
            self.queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &self.pacenote_3d_icon_tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &pn_icon_atlas.rgba,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(pn_icon_atlas.width * 4),
                    rows_per_image: Some(pn_icon_atlas.height),
                },
                wgpu::Extent3d {
                    width: pn_icon_atlas.width,
                    height: pn_icon_atlas.height,
                    depth_or_array_layers: 1,
                },
            );
            self.rbrhud_overlay_renderer.set_game_root(root);
            self.lm_driver_config = root.map(load_lm_driver_config).unwrap_or_default();
            self.loaded_game_root = scene.game_root.clone();
            self.game_root_atlas_uploads += 1;
        } else if scene.game_root.is_some() && scene.stage_region != self.stage_region {
            // Regional `Misc/particletextures.ini` sprite refresh (`0x005ef450`, 0 new GPU pipelines).
            let atlases = ShippedSpriteAtlases::load_for_region(
                scene.game_root.as_deref(),
                &scene.stage_region,
            );
            self.effects_renderer.reload_atlases(&self.queue, &atlases);
        }

        // 3. Upload only per-scene GPU resources (VB/IB/DrawUniforms/scene textures/sorted draws).
        let mut rbrhud_gauge_views =
            self.rbrhud_gauge_renderer
                .load_for_scene(&self.device, &self.queue, scene);
        let scene_gpu = build_scene_gpu_resources(
            &self.device,
            &self.queue,
            self.supports_bc,
            &self.tex_bgl,
            &self.draw_bgl,
            &self.samplers,
            &self.default_white_view,
            &self.default_normal_view,
            &self.default_black_view,
            scene,
            &mut rbrhud_gauge_views,
        );
        let fence_cloth_sim =
            build_remapped_fence_sim(&scene.fence_chains, &scene_gpu.orig_draw_to_sorted);
        self.has_3d_mirror_mesh = scene_gpu.has_3d_mirror_mesh;
        self.scene_gpu = Some(scene_gpu);

        // Ensure slot 0 of the persistent instance VB remains valid `IDENTITY` for non-instanced draws.
        self.queue.write_buffer(
            &self.instance_gpu_buffer,
            0,
            bytemuck::bytes_of(&GpuInstance::IDENTITY),
        );

        // 4. Exhaustive stale-state reset preventing any cross-stage/cross-car state leaks.
        self.instance_cpu_scratch.clear();
        self.instance_pass_slices.clear();
        self.cutout_vis_scratch.clear();
        self.transparent_scratch.clear();
        self.skin_gpu_scratch.clear();
        self.deform_local_scratch.clear();
        self.deform_scrape_scratch.clear();
        self.knocked_props.clear();
        self.knocked_prop_deltas.clear();
        self.water_anim_time_s = 0.0;
        self.last_frame_stats = FrameRenderStats::default();

        self.atmosphere = scene.atmosphere;
        self.shadow_mode = scene.shadow_mode;
        self.models = initial_models_for_scene(scene);
        self.car_static_body_matrix = scene.car_initial_body_matrix;
        self.car_is_dynamic = scene.car_is_dynamic;
        self.car_wheel_pivots = scene.car_wheel_pivots;
        self.car_brakedisc_pivots = scene.car_brakedisc_pivots;
        self.car_grunk_pivots = scene.car_grunk_pivots;
        self.car_articulated_links = scene.car_articulated_links.clone();
        self.passenger_gforce_vf = None;
        self.pacenote_3d_mgr.clear();
        self.pacenote_3d_plate_indices = 0;
        self.pacenote_3d_icon_indices = 0;
        self.car_wheels_centered = scene.car_wheels_centered;
        self.ghost_wheels_centered = scene.ghost_wheels_centered;
        self.car_wheel_camber = [0.0; 4];
        self.car_steering_node_matrix = scene.car_steering_node_matrix;
        self.car_interior_steering_node_matrix = scene.car_interior_steering_node_matrix;
        self.steer_wheel_angle_rad = 0.0;
        self.car_wiper_left_node = scene.car_wiper_left_node;
        self.car_wiper_right_node = scene.car_wiper_right_node;
        self.car_interior_wiper_left_node = scene.car_interior_wiper_left_node;
        self.car_interior_wiper_right_node = scene.car_interior_wiper_right_node;
        self.wiper_angle_rad = 0.0;
        self.car_panel_pivots = scene.car_panel_pivots;
        self.car_panel_hinge_pivots = scene.car_panel_hinge_pivots;
        self.car_bonnet_hinge_sign = scene.car_bonnet_hinge_sign;
        self.detached_panels = [DetachedPanelPose::default(); 7];
        self.car_light_flares = scene.car_light_flares.clone();
        self.car_lights = VehicleLightState::default();
        self.car_light_damage = CarLightDamageState::default();
        self.headlight_damage = [0.0; 2];
        self.brake_disc_temps_k = [293.15; 4];
        self.car_wear_mud = [0.056, 0.037, 0.013, 0.0];
        self.car_window_cracks = [0.0; 4];
        self.deformable_car_meshes = scene.deformable_car_meshes.clone();
        self.applied_deform_revision = Some(0);
        self.animated_characters = scene.animated_characters.clone();
        self.fence_cloth_sim = fence_cloth_sim;
        self.stage_animation_triggers = scene.stage_animation_triggers.clone();
        self.pending_birdstrike_impacts.clear();
        self.last_anim_elapsed_s = 0.0;
        self.rescue_heli_pose = None;
        self.prev_rescue_heli_default = None;
        self.screen_fade_alpha = 0.0;
        self.impact_fade_alpha = 0.0;
        self.stage_region = scene.stage_region.clone();
        self.stage_is_snow = scene.atmosphere.weather_kind.is_snow();
        self.driver_anim = DriverAnimInput::default();
        self.hide_driver_in_cockpit = false;
        self.cockpit_interior_mode = false;
        self.bumper_camera_mode = false;
        self.start_clock_matrix = scene.start_clock_matrix;
        self.start_clock_state = StartClockDisplayState::default();
        self.car_interior_mirror_pos = scene.car_crew_anchors.interior_mirror_pos;
        self.mirror_enabled = true;
        self.virtual_mirror_visible = false;
        self.ghost_wheel_pivots = scene.ghost_wheel_pivots;

        if clear_turntable_and_overlays {
            self.hud_state = None;
            self.menu_state = None;
            self.loading_state = None;
            self.setup_state = None;
        }

        self.effects_renderer.reset_for_scene(
            scene.atmosphere.weather_kind.is_snow(),
            scene.atmosphere.precipitation_intensity,
        );
        self.effects_renderer.set_antennas(&scene.car_antenna_chains);
        self.windscreen_renderer.reset_for_scene();
        self.windscreen_renderer
            .set_car_windscreen_aspect(scene.windscreen_quad_aspect);
        self.windscreen_renderer
            .set_car_wiper_pivots(scene.windscreen_wiper_pivots);
        self.post_process_renderer.reset_for_scene();
        self.triples_half_hz_cache.invalidate();
        self.live_world_renderer.clear_transient_scene_state();
        self.sun_flare_renderer.reset_for_scene(&self.queue);
        self.frame_dt_s = 0.0;
        self.rbrhud_overlay_renderer.reset_timers();
        self.rbrhud_gauge_renderer.reset_timers();
        self.sun_flares_enabled = scene.game_root.is_some() || scene.atmosphere.scatter_mode >= 1;
        self.car_drop_shadow_ground_grid = None;
        self.car_default_ground_y = if scene.car_initial_body_matrix.w_axis.y.is_finite() {
            scene.car_initial_body_matrix.w_axis.y
        } else {
            0.0
        };
        self.hud_renderer.clear_last_quad_count();
        if clear_turntable_and_overlays {
            self.turntable_renderer.clear_car();
        }
        self.env_cubemap.reset_for_scene();

        self.scene_reloads += 1;
        self.pipelines_reused += self.pipelines_compiled;
    }

    /// Total GPU `wgpu::RenderPipeline`s compiled during `Renderer::from_device`.
    #[must_use]
    pub const fn pipelines_compiled(&self) -> u64 {
        self.pipelines_compiled
    }

    /// Cumulative GPU `wgpu::RenderPipeline` compilations avoided via [`Self::reload_scene`].
    #[must_use]
    pub const fn pipelines_reused(&self) -> u64 {
        self.pipelines_reused
    }

    /// Number of in-place scene swaps completed via [`Self::reload_scene`].
    #[must_use]
    pub const fn scene_reloads(&self) -> u64 {
        self.scene_reloads
    }

    /// Number of times game-root-backed atlases (`particles.dat`, `WS_Broken.dds`,
    /// `start_clock_digits.dds`, `HudIconAtlas`) were uploaded to the GPU.
    #[must_use]
    pub const fn game_root_atlas_uploads(&self) -> u64 {
        self.game_root_atlas_uploads
    }

    /// Merges this renderer's pipeline-reuse counters into a [`LoadCacheStats`] snapshot.
    #[must_use]
    pub const fn merge_cache_stats(&self, mut stats: LoadCacheStats) -> LoadCacheStats {
        stats.pipelines_compiled = self.pipelines_compiled;
        stats.pipelines_reused = self.pipelines_reused;
        stats.scene_reloads = self.scene_reloads;
        stats
    }

    /// Enables or disables real-time 3-cascade directional sunlight shadow maps.
    pub fn set_shadows_enabled(&mut self, enabled: bool) {
        self.shadows_enabled = enabled;
    }

    /// Returns the active renderer configuration (color format and MSAA sample count).
    #[must_use]
    pub const fn config(&self) -> RendererConfig {
        RendererConfig {
            color_format: self.color_format,
            msaa_samples: self.msaa_samples,
            high_quality_env_cubemap: self.high_quality_env_cubemap,
        }
    }

    /// Returns the active 3D scene MSAA sample count (`4` or `1`).
    #[must_use]
    pub const fn msaa_samples(&self) -> u32 {
        self.msaa_samples
    }

    fn ensure_frame_targets(&mut self, width: u32, height: u32) {
        let w = width.max(1);
        let h = height.max(1);
        if self
            .frame_targets
            .as_ref()
            .is_some_and(|t| t.width == w && t.height == h)
        {
            return;
        }
        let msaa_view = if self.msaa_samples > 1 {
            let tex = self.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("rbr_msaa_color"),
                size: wgpu::Extent3d {
                    width: w,
                    height: h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: self.msaa_samples,
                dimension: wgpu::TextureDimension::D2,
                format: self.color_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });
            Some(tex.create_view(&wgpu::TextureViewDescriptor::default()))
        } else {
            None
        };
        let depth_tex = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rbr_depth"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: self.msaa_samples,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());
        self.sun_flare_renderer
            .update_depth_view(&self.device, &depth_view);
        self.frame_targets = Some(FrameTargets {
            width: w,
            height: h,
            msaa_view,
            depth_view,
        });
    }

    /// Enables or disables 6-plane AABB frustum and distance-LOD culling (enabled by default).
    pub fn set_culling_enabled(&mut self, enabled: bool) {
        self.frustum_culling_enabled = enabled;
        self.lod_culling_enabled = enabled;
    }

    /// Enables or disables 6-plane AABB frustum culling independently of retail distance-LOD culling.
    pub fn set_frustum_culling_enabled(&mut self, enabled: bool) {
        self.frustum_culling_enabled = enabled;
    }

    /// Enables or disables retail `LODIn`/`LODOut` distance culling independently of frustum culling.
    pub fn set_lod_culling_enabled(&mut self, enabled: bool) {
        self.lod_culling_enabled = enabled;
    }

    /// Returns draw/triangle submission and frustum/LOD culling telemetry from the most recent frame.
    #[must_use]
    pub fn last_frame_stats(&self) -> FrameRenderStats {
        self.last_frame_stats
    }

    /// Updates dynamic tyre skidmark ribbons and surface-aware dust/gravel/snow/water/smoke
    /// wheel-spray particles for the latest simulation step.
    pub fn update_effects(&mut self, wheels: &[WheelEffectInput; 4], dt: f32) {
        self.effects_renderer.update(wheels, dt);
    }

    /// Updates per-wheel brake rotor surface temperatures `[LF, RF, LB, RB]` in Kelvin,
    /// toggling thermal `e_brakedisc_*_lit` overlays above `573.15 K` (`300 °C`).
    pub fn set_brake_disc_temps(&mut self, temps_k: [f32; 4]) {
        for (dst, &t) in self.brake_disc_temps_k.iter_mut().zip(temps_k.iter()) {
            *dst = if t.is_finite() { t.clamp(200.0, 2000.0) } else { 293.15 };
        }
    }

    /// Emits car exhaust smoke/soot and ALS backfire pop flames (`RBR!0x005dea10`).
    #[allow(clippy::too_many_arguments)]
    pub fn emit_car_exhaust(
        &mut self,
        tips_world: &[glam::Vec3],
        car_pos_r: glam::Vec3,
        car_vel_r: glam::Vec3,
        car_ang_vel_r: glam::Vec3,
        car_back_dir_r: glam::Vec3,
        rpm_norm: f32,
        throttle: f32,
        cyl_damage_sum: f32,
        backfire_pop: f32,
        is_arctic: bool,
        dt: f32,
    ) {
        self.effects_renderer.emit_car_exhaust(
            tips_world,
            car_pos_r,
            car_vel_r,
            car_ang_vel_r,
            car_back_dir_r,
            rpm_norm,
            throttle,
            cyl_damage_sum,
            backfire_pop,
            is_arctic,
            dt,
        );
    }

    /// Emits radiator boiling steam and 5%-roll catastrophic engine fire/smoke (`RBR!0x005e2eef`/`0x004ef680`).
    #[allow(clippy::too_many_arguments)]
    pub fn emit_engine_steam_and_fire(
        &mut self,
        bonnet_center_r: glam::Vec3,
        car_right_r: glam::Vec3,
        car_fwd_r: glam::Vec3,
        car_up_r: glam::Vec3,
        car_vel_r: glam::Vec3,
        radiator_damage: f32,
        coolant_temp_k: f32,
        water_splash_boost: f32,
        engine_killed: bool,
        dt: f32,
    ) {
        self.effects_renderer.emit_engine_steam_and_fire(
            bonnet_center_r,
            car_right_r,
            car_fwd_r,
            car_up_r,
            car_vel_r,
            radiator_damage,
            coolant_temp_k,
            water_splash_boost,
            engine_killed,
            dt,
        );
    }

    /// Forces engine bay fire active (deterministic test helper for `RBR!0x004ef680`).
    pub fn trigger_engine_fire(&mut self) {
        self.effects_renderer.trigger_engine_fire();
    }

    /// Emits retail 8-knot LUT crash debris shards + smoke (`RBR!0x005df5f0`/`0x005df570`).
    pub fn emit_crash_debris(
        &mut self,
        impact_pos_r: glam::Vec3,
        ground_y_r: f32,
        car_vel_r: glam::Vec3,
        car_up_r: glam::Vec3,
        damage_impulse_ns: f32,
    ) {
        self.effects_renderer.emit_crash_debris(
            impact_pos_r,
            ground_y_r,
            car_vel_r,
            car_up_r,
            damage_impulse_ns,
        );
    }

    /// Steps dynamic roof whip antennas (`HedgeHog3D.dll!0x10019280`/`0x10019000`).
    pub fn update_car_antennas(&mut self, car_world: glam::Mat4, exterior_visible: bool, dt: f32) {
        self.effects_renderer
            .update_antennas(car_world, exterior_visible, dt);
    }

    /// Returns current car-local tip positions of active dynamic roof whip antennas.
    #[must_use]
    pub fn antenna_tip_positions(&self) -> Vec<glam::Vec3> {
        self.effects_renderer.antenna_tip_positions()
    }

    /// Hides static stage prop draw surfaces whose `source_prop_id` has been knocked loose into
    /// dynamic tumbling prop rendering.
    pub fn set_knocked_props(&mut self, props: &std::collections::BTreeSet<u32>) {
        if &self.knocked_props != props {
            self.knocked_props.clone_from(props);
        }
    }

    /// Updates live world-space delta transforms `(source_prop_id, live_world * init_world_inv)`
    /// for knocked breakable stage props that have authored instanced stage geometry (`RR-10`).
    pub fn set_knocked_prop_deltas(&mut self, deltas: &[(u32, glam::Mat4)]) {
        self.knocked_prop_deltas.clear();
        for &(pid, mat) in deltas {
            self.knocked_prop_deltas.insert(pid, mat);
        }
    }

    /// Returns `true` when the active scene contains authored instanced geometry tagged with
    /// `prop_id`, allowing knocked props to tumble with their real authored stage mesh (`RR-10`).
    #[must_use]
    pub fn has_authored_prop_id(&self, prop_id: u32) -> bool {
        self.scene_gpu
            .as_ref()
            .is_some_and(|s| s.authored_prop_ids.contains(&prop_id))
    }

    /// Sets the simulation clock (seconds) driving animated `.lbs` `(1, 8)` water UV scrolling (`RR-4`).
    pub fn set_sim_time(&mut self, sim_time_s: f32) {
        if sim_time_s.is_finite() {
            self.water_anim_time_s = sim_time_s;
        }
    }

    /// Clears all persistent skidmarks, particle trails, dynamic tumbling props, knocked-prop hide
    /// flags, triggered trackside character timers, and 2D windscreen droplets (e.g. stage restart).
    pub fn clear_effects(&mut self) {
        self.effects_renderer.clear();
        self.windscreen_renderer.clear();
        self.live_world_renderer.clear_dynamic_props();
        self.knocked_props.clear();
        self.knocked_prop_deltas.clear();
        self.reset_triggered_characters();
        self.reset_fence_cloth();
        self.hide_car_flip();
        self.set_rescue_helicopter_state(false, 0.0, glam::Vec3::ZERO, 0.0);
        self.rbrhud_overlay_renderer.reset_timers();
        self.rbrhud_gauge_renderer.reset_timers();
        self.screen_fade_alpha = 0.0;
        self.impact_fade_alpha = 0.0;
        self.brake_disc_temps_k = [293.15; 4];
        self.env_cubemap.reset_for_scene();
    }

    /// Updates live telemetry and overlay settings feeding RSF `Plugins/RBRHUD/` 3D gauges and
    /// 2D screen overlays for the upcoming rendered frame.
    pub fn set_rbrhud_telemetry(
        &mut self,
        telemetry: RbrHudTelemetrySnapshot,
        phase: RbrHudPhase,
        overlay_pack: RbrHudOverlayPack,
        dt_s: f32,
    ) {
        self.rbrhud_telemetry = telemetry;
        self.rbrhud_phase = phase;
        self.rbrhud_overlay_pack = overlay_pack;
        self.rbrhud_dt_s = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.25)
        } else {
            0.0
        };
    }

    /// Provides real-time frame delta time (seconds) for continuous camera-space visual slew
    /// (such as retail sun-flare occlusion fade in paused Replay Director / FreeFly, `Audit C L1`).
    pub fn set_frame_dt(&mut self, dt_s: f32) {
        self.frame_dt_s = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.25)
        } else {
            0.0
        };
    }

    /// Cycles the active 3D cockpit gauge display mode (`1..=max_mode`, `End` key in retail RBRHUD).
    pub fn cycle_rbrhud_gauge_mode(&mut self) -> u32 {
        self.rbrhud_gauge_renderer.cycle_mode()
    }

    /// Explicitly sets the active 3D cockpit gauge display mode (clamped to `1..=max_mode`).
    pub fn set_rbrhud_gauge_mode(&mut self, mode: u32) {
        self.rbrhud_gauge_renderer.set_mode(mode);
    }

    /// Active 3D cockpit gauge display mode (`1..=max_mode`).
    #[must_use]
    pub fn rbrhud_gauge_active_mode(&self) -> u32 {
        self.rbrhud_gauge_renderer.active_mode
    }

    /// Maximum 3D cockpit gauge display mode supported by the loaded car (`>= 1`).
    #[must_use]
    pub fn rbrhud_gauge_max_mode(&self) -> u32 {
        self.rbrhud_gauge_renderer.max_mode
    }

    /// Number of active live 3D cockpit gauge offscreen RT targets on the loaded car.
    #[must_use]
    pub fn rbrhud_gauge_target_count(&self) -> usize {
        self.rbrhud_gauge_renderer.target_count()
    }

    /// Number of textured vertices emitted by 3D cockpit gauges on the previous frame.
    #[must_use]
    pub fn rbrhud_gauge_last_vertex_count(&self) -> usize {
        self.rbrhud_gauge_renderer.last_vertex_count
    }

    /// Number of textured vertices emitted by 2D RBRHUD overlays on the previous frame.
    #[must_use]
    pub fn rbrhud_overlay_last_vertex_count(&self) -> usize {
        self.rbrhud_overlay_renderer.last_vertex_count
    }

    /// Number of PNG/DDS overlay atlases currently cached on GPU (`0` while `Off`).
    #[must_use]
    pub fn rbrhud_overlay_cached_atlas_count(&self) -> usize {
        self.rbrhud_overlay_renderer.cached_atlas_count()
    }

    /// Reads back the live GPU offscreen texture of 3D gauge target `target_idx` (for tests).
    #[must_use]
    pub fn readback_rbrhud_gauge_rgba8(&self, target_idx: usize) -> Option<(u32, u32, Vec<u8>)> {
        self.rbrhud_gauge_renderer
            .readback_target_rgba8(&self.device, &self.queue, target_idx)
    }

    /// Sets the retail full-screen black fade overlay alpha (`0.0..=1.0`, used by Call-for-Help
    /// car-flip `0..4.5 s` envelope and Rescue Helicopter `0.5 s` fade-in/out).
    pub fn set_screen_fade_alpha(&mut self, alpha: f32) {
        self.screen_fade_alpha = if alpha.is_finite() {
            alpha.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }

    /// Sets the retail full-screen red impact fade alpha (`0.0..=1.0`, `RBR!0x00573630`).
    pub fn set_impact_fade_alpha(&mut self, alpha: f32) {
        self.impact_fade_alpha = if alpha.is_finite() {
            alpha.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }

    /// Sets the live FPS readout displayed when `HudCustomization::show_fps` is enabled (`RBR!0x0044d152`).
    pub fn set_fps_readout(&mut self, fps: Option<f32>) {
        self.fps_readout = fps.filter(|v| v.is_finite() && *v > 0.0);
    }

    /// Sets the active Replay music track overlay banner (`RBR!0x004b4490` / `0x004dc2b0`),
    /// displayed only in Replay mode outside Clean-Video mode.
    pub fn set_replay_music_banner(
        &mut self,
        banner: Option<crate::hud::ReplayMusicBannerOverlay>,
    ) {
        self.replay_music_banner = banner;
    }

    /// Selects the active retail `filter.rbz` post-processing image filter (`RBR!0x00622a40`).
    /// Setting `RetailImageFilter::Off` immediately frees any offscreen post-process targets.
    pub fn set_image_filter(&mut self, filter: RetailImageFilter) {
        self.post_process_renderer.set_filter(filter);
    }

    /// Cycles the active retail `filter.rbz` post-processing filter (`0..=6 -> 0`, `RBR!0x00621770`).
    pub fn cycle_image_filter(&mut self) -> RetailImageFilter {
        let next = self.post_process_renderer.active_filter().next();
        self.post_process_renderer.set_filter(next);
        next
    }

    #[must_use]
    pub const fn image_filter(&self) -> RetailImageFilter {
        self.post_process_renderer.active_filter()
    }

    /// Updates live vehicle speed (m/s) for `CRadialFilter` (`Warp Speed`, `RBR!0x006249c0`).
    pub fn set_image_filter_speed_mps(&mut self, speed_mps: f32) {
        self.post_process_renderer.set_car_speed_mps(speed_mps);
    }

    /// Reports a chassis collision impulse (N·s) for `CTrailFilter` (`Fake motion blur`, `> 7000 -> 4.0 s`).
    pub fn notify_image_filter_crash_impulse(&mut self, impulse_ns: f32) {
        self.post_process_renderer
            .notify_crash_impulse(impulse_ns);
    }

    /// Returns `true` when offscreen post-process render targets are currently allocated (`false` when `Off`).
    #[must_use]
    pub const fn post_process_has_allocated_targets(&self) -> bool {
        self.post_process_renderer.has_allocated_targets()
    }

    /// Remaining retail `CTrailFilter` crash-trail countdown in seconds (`0.0` when idle, `4.0` right after `>7000 N·s`).
    #[must_use]
    pub const fn image_filter_crash_trail_timer_s(&self) -> f32 {
        self.post_process_renderer.crash_trail_timer_s()
    }

    /// Applies runtime retail `HedgeHog3D.dll` quality/LOD presets and toggles (`[Settings]`).
    pub fn set_render_quality_config(&mut self, cfg: RenderQualityConfig) {
        self.render_quality_config = cfg;
    }

    #[must_use]
    pub const fn render_quality_config(&self) -> RenderQualityConfig {
        self.render_quality_config
    }

    /// Forces all stage `load_birdstrike.lua` placements to arm (`100%`) regardless of the
    /// retail global `1/200` probability roll (for CLI/testing).
    pub fn set_force_birdstrike(&mut self, force: bool) {
        self.force_birdstrike = force;
    }

    /// Drains any world-space birdstrike windscreen impact points fired during the most recent
    /// [`Self::update_animated_characters`] tick (`RBR!0x005f7670`).
    pub fn drain_birdstrike_impacts(&mut self) -> Vec<glam::Vec3> {
        std::mem::take(&mut self.pending_birdstrike_impacts)
    }

    /// Advances dynamic tearing `.fnc` cloth chains (`NStickSystem`, `RBR!0x00602240`) and
    /// streams only awake dirty chains into VRAM via `queue.write_buffer`.
    pub fn update_fence_cloth(
        &mut self,
        dt: f32,
        car: Option<&FenceCarCollider>,
        wind_render: glam::Vec3,
    ) -> FenceClothStepReport {
        let (report, uploads) = self.fence_cloth_sim.step(dt, car, wind_render);
        self.apply_fence_vertex_uploads(&uploads);
        report
    }

    /// Resets all torn/deformed `.fnc` cloth chains back to exact rest pose in VRAM (on restart,
    /// quick rewind, or replay backward seek).
    pub fn reset_fence_cloth(&mut self) {
        let uploads = self.fence_cloth_sim.reset();
        self.apply_fence_vertex_uploads(&uploads);
    }

    /// Number of dynamic `.fnc` cloth chains loaded for the current stage.
    #[must_use]
    pub fn fence_cloth_chain_count(&self) -> usize {
        self.fence_cloth_sim.chain_count()
    }

    /// Returns true if `.fnc` chain `chain_idx` has torn.
    #[must_use]
    pub fn is_fence_chain_torn(&self, chain_idx: usize) -> bool {
        self.fence_cloth_sim.is_chain_torn(chain_idx)
    }

    fn apply_fence_vertex_uploads(&mut self, uploads: &[FenceVertexUpload]) {
        if uploads.is_empty() {
            return;
        }
        let Some(scene_gpu) = self.scene_gpu.as_mut() else {
            return;
        };
        let vstride = std::mem::size_of::<GpuVertex>() as u64;
        for up in uploads {
            if up.vertices.is_empty() {
                continue;
            }
            let byte_offset = u64::from(up.vertex_start) * vstride;
            self.queue.write_buffer(
                &scene_gpu.vertex_buffer,
                byte_offset,
                bytemuck::cast_slice(&up.vertices),
            );
            if let Some(d) = scene_gpu.draws.get_mut(up.draw_idx)
                && up.bounds_min.is_finite()
                && up.bounds_max.is_finite()
            {
                let pad = glam::Vec3::splat(0.35);
                let bmin = up.bounds_min - pad;
                let bmax = up.bounds_max + pad;
                d.bounds_min = bmin;
                d.bounds_max = bmax;
                d.bounds_center = (bmin + bmax) * 0.5;
                d.bounds_half = (bmax - bmin) * 0.5;
            }
        }
    }

    /// Spawns the 3 retail regional car-flip spectators around the reset car (`RBR!0x0043d550`):
    /// - `flip_mode == 1` (rollover): slots `{0, 1, 2}` at `yaw`
    /// - `flip_mode == 2` (roadside push): slots `{2, 3, 4}` at `yaw`
    /// - `flip_mode == 3` (opposite roadside push): slots `{2, 3, 4}` at `yaw + π`
    pub fn trigger_car_flip<F>(
        &mut self,
        car_pos_render: glam::Vec3,
        car_fwd_render: glam::Vec3,
        flip_mode: u8,
        ground_y_at: F,
    ) where
        F: Fn(f32, f32, f32) -> f32,
    {
        let Some(scene_gpu) = self.scene_gpu.as_mut() else {
            return;
        };
        let fwd_xz = glam::Vec3::new(car_fwd_render.x, 0.0, car_fwd_render.z).normalize_or(glam::Vec3::NEG_Z);
        let base_yaw = fwd_xz.x.atan2(fwd_xz.z);
        let yaw = if flip_mode == 3 {
            base_yaw + std::f32::consts::PI
        } else {
            base_yaw
        };
        let gy = ground_y_at(car_pos_render.x, car_pos_render.z, car_pos_render.y);
        let pos = glam::Vec3::new(car_pos_render.x, gy, car_pos_render.z);
        let world_mat = glam::Mat4::from_rotation_translation(glam::Quat::from_rotation_y(yaw), pos);

        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            let CharacterBehaviorKind::CarFlipSpectator { slot } = ch.behavior else {
                continue;
            };
            let show = match flip_mode {
                1 => matches!(slot, 0..=2),
                _ => matches!(slot, 2..=4),
            };
            ch.hidden = !show;
            ch.event_elapsed_s = 0.0;
            ch.triggered_elapsed_s = show.then_some(0.0);
            if show {
                ch.world_matrix = world_mat;
            }
            if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                for &di in indices {
                    if let Some(d) = scene_gpu.draws.get_mut(di) {
                        d.hidden = ch.hidden;
                    }
                }
            }
        }
    }

    /// Hides all 5 preloaded car-flip spectator slots (`RBR!0x0043d550` `is_end = 1`).
    pub fn hide_car_flip(&mut self) {
        let Some(scene_gpu) = self.scene_gpu.as_mut() else {
            return;
        };
        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            if matches!(ch.behavior, CharacterBehaviorKind::CarFlipSpectator { .. }) {
                ch.hidden = true;
                ch.event_elapsed_s = 0.0;
                ch.triggered_elapsed_s = None;
                if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                    for &di in indices {
                        if let Some(d) = scene_gpu.draws.get_mut(di) {
                            d.hidden = true;
                        }
                    }
                }
            }
        }
    }

    /// Activates, updates, or hides the 3D Rescue Helicopter rig (`SGS/rescuechopper.sgs`,
    /// `RBR!0x0049bc90` / `0x0049c170`: root placed at `(car_x, ground_y + 10.0, car_z)` with
    /// seeded `yaw_rad`, playing `fly_in` `0..21.333 s` -> `takeoff` `21.333..24.0 s` -> `idle`).
    pub fn set_rescue_helicopter_state(
        &mut self,
        active: bool,
        elapsed_s: f32,
        anchor_render: glam::Vec3,
        yaw_rad: f32,
    ) {
        let Some(scene_gpu) = self.scene_gpu.as_mut() else {
            return;
        };
        if !active {
            self.rescue_heli_pose = None;
            self.prev_rescue_heli_default = None;
        }
        let world_mat = glam::Mat4::from_rotation_translation(
            glam::Quat::from_rotation_y(yaw_rad),
            anchor_render,
        );
        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            if !matches!(ch.behavior, CharacterBehaviorKind::RescueHelicopter) {
                continue;
            }
            ch.hidden = !active;
            ch.event_elapsed_s = if elapsed_s.is_finite() {
                elapsed_s.max(0.0)
            } else {
                0.0
            };
            if active {
                ch.world_matrix = world_mat;
            }
            if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                for &di in indices {
                    if let Some(d) = scene_gpu.draws.get_mut(di) {
                        d.hidden = ch.hidden;
                    }
                }
            }
        }
    }

    /// Returns live world-space `"default"` & `"Stretcher"` bone positions and fuselage velocity
    /// of the active Rescue Helicopter (for Mode-8 camera tracking, 3D `heli_g.wav`, and downwash dust).
    #[must_use]
    pub fn rescue_heli_world_poses(&self) -> Option<RescueHeliPose> {
        self.rescue_heli_pose
    }

    /// Emits Rescue Helicopter rotor-downwash dust plumes beneath the live `"default"` bone when
    /// `heli_agl < 30.0 m`, scaled by retail regional intensity (`RBR!0x0049bde2` / `0x0049bf90`).
    pub fn update_rescue_helicopter_downwash<F>(&mut self, dt: f32, ground_y_at: F)
    where
        F: Fn(f32, f32, f32) -> f32,
    {
        let Some(pose) = self.rescue_heli_pose else {
            return;
        };
        let gy = ground_y_at(pose.default_world.x, pose.default_world.z, pose.default_world.y);
        let agl = pose.default_world.y - (gy + 0.1);
        if agl >= 30.0 || agl < -2.0 {
            return;
        }
        let regional_scale = match self.stage_region.as_str() {
            "arctic" => 0.70,
            "pirelli" => 0.40,
            "canberra" => 0.25,
            "montblanc" => 0.075,
            "hokkaido" | "ramada" => 0.20,
            _ => 0.35,
        };
        let intensity = (1.0 - (agl.max(0.0) / 30.0)).clamp(0.0, 1.0) * regional_scale;
        self.effects_renderer.emit_helicopter_downwash(
            glam::Vec3::new(pose.default_world.x, gy, pose.default_world.z),
            intensity,
            self.stage_is_snow,
            dt,
        );
    }

    /// Breaks continuous skidmark ribbon anchors across vehicle teleports (Call-for-Help /
    /// spectator recovery) so grounded wheels never bridge a stretched skidmark across the jump.
    pub fn break_skid_anchors(&mut self) {
        self.effects_renderer.break_skid_anchors();
        self.env_cubemap.reset_for_scene();
    }

    /// Resets proximity-triggered trackside character/wildlife timestamps (e.g. on stage restart
    /// or replay discontinuity/rewind) so characters re-trigger cleanly at earlier timestamps,
    /// and immediately re-skins any previously triggered character back to its idle pose/AABB so
    /// characters currently beyond the 125 m skinning radius do not remain frozen at their bolted
    /// end-pose.
    pub fn reset_triggered_characters(&mut self) {
        let Some(scene_gpu) = self.scene_gpu.as_mut() else {
            return;
        };
        self.pending_birdstrike_impacts.clear();
        self.rescue_heli_pose = None;
        self.prev_rescue_heli_default = None;
        self.last_anim_elapsed_s = 0.0;
        let vstride = std::mem::size_of::<GpuVertex>() as u64;
        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            match ch.behavior {
                CharacterBehaviorKind::CarFlipSpectator { .. }
                | CharacterBehaviorKind::RescueHelicopter => {
                    ch.hidden = true;
                    ch.event_elapsed_s = 0.0;
                    ch.triggered_elapsed_s = None;
                    ch.world_matrix = ch.rest_world_matrix;
                    if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                        for &di in indices {
                            if let Some(d) = scene_gpu.draws.get_mut(di) {
                                d.hidden = true;
                            }
                        }
                    }
                    continue;
                }
                CharacterBehaviorKind::BirdStrike { .. } => {
                    ch.hidden = true;
                    ch.birdstrike_stage = 0;
                    ch.event_elapsed_s = 0.0;
                    ch.triggered_elapsed_s = None;
                    ch.world_matrix = ch.rest_world_matrix;
                    if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                        for &di in indices {
                            if let Some(d) = scene_gpu.draws.get_mut(di) {
                                d.hidden = true;
                            }
                        }
                    }
                    continue;
                }
                _ => {}
            }
            if ch.triggered_elapsed_s.take().is_none() {
                continue;
            }
            let posed_meshes =
                ch.character
                    .evaluate_pose(ch.animation.as_ref(), ch.time_offset_s, true, ch.unit_scale);
            let world_det = ch.world_matrix.determinant();
            let normal_mat = if world_det.is_finite() && world_det.abs() > 1e-8 {
                glam::Mat3::from_mat4(ch.world_matrix).inverse().transpose()
            } else {
                glam::Mat3::IDENTITY
            };
            let mut char_min = glam::Vec3::splat(f32::INFINITY);
            let mut char_max = glam::Vec3::splat(f32::NEG_INFINITY);

            for (mesh_idx, vstart, base_verts) in &ch.mesh_slices {
                let Some(posed) = posed_meshes.get(*mesh_idx) else {
                    continue;
                };
                let n = posed.positions.len().min(base_verts.len());
                if n == 0 {
                    continue;
                }
                self.skin_gpu_scratch.clear();
                self.skin_gpu_scratch.reserve(n);
                for ((&base_v, &pos), &norm) in base_verts
                    .iter()
                    .zip(posed.positions.iter())
                    .zip(posed.normals.iter())
                    .take(n)
                {
                    let mut v = base_v;
                    let wp = ch.world_matrix.transform_point3(glam::Vec3::from(pos));
                    if wp.is_finite() {
                        char_min = char_min.min(wp);
                        char_max = char_max.max(wp);
                    }
                    let wn = normal_mat.mul_vec3(glam::Vec3::from(norm));
                    v.position = wp.to_array();
                    v.normal = wn.normalize_or(glam::Vec3::Y).to_array();
                    self.skin_gpu_scratch.push(v);
                }
                let byte_offset = u64::from(*vstart) * vstride;
                self.queue.write_buffer(
                    &scene_gpu.vertex_buffer,
                    byte_offset,
                    bytemuck::cast_slice(&self.skin_gpu_scratch),
                );
            }

            if ch.transform_slot == 0 && char_min.is_finite() && char_max.is_finite() {
                let pad = glam::Vec3::splat(0.45);
                let bmin = char_min - pad;
                let bmax = char_max + pad;
                let bctr = (bmin + bmax) * 0.5;
                let bhalf = (bmax - bmin) * 0.5;
                if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                    for &di in indices {
                        if let Some(d) = scene_gpu.draws.get_mut(di) {
                            d.bounds_min = bmin;
                            d.bounds_max = bmax;
                            d.bounds_center = bctr;
                            d.bounds_half = bhalf;
                        }
                    }
                }
            }
        }
    }

    /// Advances 2D interior windscreen raindrop accumulation, airflow streaking, wiper clearing,
    /// and cracked-glass overlay (`RBR!0x00451770`, `0x005f23f0`, `0x005f3960`, `0x005f5960`).
    pub fn update_windscreen(&mut self, dt: f32, input: WindscreenOverlayInput) {
        self.windscreen_renderer.step(dt, input);
    }

    /// Clears all active 2D windscreen droplets and fading wiper trails.
    pub fn clear_windscreen(&mut self) {
        self.windscreen_renderer.clear();
    }

    /// Returns the number of active 2D raindrops/snowflakes currently clinging to the windscreen.
    #[must_use]
    pub fn windscreen_drop_count(&self) -> usize {
        self.windscreen_renderer.active_drop_count()
    }

    /// Returns the cumulative number of windscreen droplets cleared by sweeping wiper blades.
    #[must_use]
    pub const fn windscreen_wiped_total(&self) -> u64 {
        self.windscreen_renderer.wiped_count_total()
    }

    /// Returns the loaded car's bonnet hinge lift rotation sign (`+1.0` cowl-hinged, `-1.0`
    /// front-hinged/mid-engine) so loose bonnets always lift upward away from the engine bay.
    #[must_use]
    pub const fn bonnet_hinge_lift_sign(&self) -> f32 {
        self.car_bonnet_hinge_sign
    }

    /// Updates `[NGP]` `fixAspectRatio && highQualityCubicEnvironmentMaps` live (e.g. after a
    /// first-run Setup or live game-folder switch) without rebuilding GPU pipelines.
    pub fn set_high_quality_env_cubemap(&mut self, enabled: bool) {
        if self.high_quality_env_cubemap != enabled {
            self.high_quality_env_cubemap = enabled;
            self.env_cubemap.reset_for_scene();
        }
    }

    /// Returns how many authentic shipped sprite textures were decoded from
    /// `Textures/particles.dat`, `Textures/splashalpha.tga`, and windscreen textures
    /// (`20` when all shipped assets load).
    #[must_use]
    pub const fn shipped_sprite_textures_loaded(&self) -> usize {
        self.shipped_sprite_textures_loaded
    }

    /// Returns `(skid_segment_count, active_particle_count)` for diagnostics and verification.
    #[must_use]
    pub fn effect_counts(&self) -> (usize, usize) {
        self.effects_renderer.counts()
    }

    /// Sets or clears the 2D GPU rally HUD overlay drawn on top of subsequent frames.
    pub fn set_hud(&mut self, hud: Option<HudState>) {
        self.hud_state = hud;
    }

    /// Sets or clears the interactive native GPU Stage & Car Launcher menu overlay.
    pub fn set_menu(&mut self, menu: Option<MenuOverlayState>) {
        self.menu_state = menu;
    }

    /// Sets or clears the full-screen async loading progress overlay.
    pub fn set_loading(&mut self, loading: Option<LoadingOverlayState>) {
        self.loading_state = loading;
    }

    /// Sets or clears the full-screen Game-Folder Setup & Asset Validation overlay.
    pub fn set_setup(&mut self, setup: Option<SetupOverlayState>) {
        self.setup_state = setup;
    }

    /// Uploads an isolated preview car onto the Launcher/Garage 3D studio turntable without
    /// modifying any loaded stage geometry, textures, or dynamic vehicle matrices.
    pub fn set_turntable_car(
        &mut self,
        key: TurntableCarKey,
        scene: &SceneData,
        bounds: (glam::Vec3, glam::Vec3),
    ) {
        self.turntable_renderer.set_car(
            &self.device,
            &self.queue,
            self.supports_bc,
            key,
            scene,
            bounds,
        );
    }

    /// Releases the turntable preview car's GPU buffers and offscreen RTT targets immediately
    /// (called on menu close or stage launch for `0` driving VRAM / GPU overhead).
    pub fn clear_turntable_car(&mut self) {
        self.turntable_renderer.clear_car();
    }

    /// Updates live 3D turntable orbit yaw/pitch/zoom, headlights, and Garage camber/ride stance.
    pub fn set_turntable_pose(&mut self, pose: TurntablePose) {
        self.turntable_renderer.set_pose(pose);
    }

    /// Returns the `(sgc_path, tyre)` key currently loaded on the turntable, if any.
    #[must_use]
    pub fn turntable_car_key(&self) -> Option<&TurntableCarKey> {
        self.turntable_renderer.car_key()
    }

    /// Returns `true` if a preview car is currently uploaded to the isolated turntable renderer.
    #[must_use]
    pub const fn has_turntable_car(&self) -> bool {
        self.turntable_renderer.has_car()
    }

    /// Updates per-wheel dynamic camber angles `[LF, RF, LB, RB]` (radians; negative = top inward)
    /// applied to wheels and hub-mounted `e_brakedisc_*` assemblies (`RR-2`).
    pub fn set_vehicle_wheel_camber(&mut self, camber_rad: [f32; 4]) {
        self.car_wheel_camber = camber_rad.map(|c| {
            if c.is_finite() {
                c.clamp(-0.45, 0.45)
            } else {
                0.0
            }
        });
    }

    /// Updates dynamic vehicle body, 4-wheel (`[LF, RF, LB, RB]`), and brake-disc transforms.
    ///
    /// - `body_mat`: car-to-world transform in LH Y-up render space (`det = +1`)
    /// - `wheel_steer`: road-wheel steer angle in radians (positive turns left)
    /// - `wheel_spin`: accumulated wheel rotation in radians (positive rolls forward)
    /// - `wheel_jounce`: suspension vertical offset from static ride height in meters (positive moves wheel up)
    pub fn set_vehicle_pose(
        &mut self,
        body_mat: glam::Mat4,
        wheel_steer: [f32; 4],
        wheel_spin: [f32; 4],
        wheel_jounce: [f32; 4],
    ) {
        self.models[0] = glam::Mat4::IDENTITY;
        self.models[1] = body_mat;
        if !self.car_is_dynamic {
            self.car_static_body_matrix = body_mat;
        }
        let mut local_grunks = [glam::Mat4::IDENTITY; 4];
        for i in 0..4 {
            let pivot = self.car_wheel_pivots[i];
            let camber_z = if i % 2 == 0 {
                -self.car_wheel_camber[i]
            } else {
                self.car_wheel_camber[i]
            };
            let wheel_rot = glam::Mat4::from_rotation_y(-wheel_steer[i])
                * glam::Mat4::from_rotation_z(camber_z)
                * glam::Mat4::from_rotation_x(-wheel_spin[i]);
            let local_wheel = if self.car_wheels_centered {
                glam::Mat4::from_translation(pivot + glam::Vec3::Y * wheel_jounce[i]) * wheel_rot
            } else {
                glam::Mat4::from_translation(pivot + glam::Vec3::Y * wheel_jounce[i])
                    * wheel_rot
                    * glam::Mat4::from_translation(-pivot)
            };
            self.models[2 + i] = body_mat * local_wheel;

            let bd_pivot = self.car_brakedisc_pivots[i];
            let local_bd = glam::Mat4::from_translation(bd_pivot + glam::Vec3::Y * wheel_jounce[i])
                * glam::Mat4::from_rotation_y(-wheel_steer[i])
                * glam::Mat4::from_rotation_z(camber_z)
                * glam::Mat4::from_translation(-bd_pivot);
            self.models[BRAKEDISC_SLOT_BASE as usize + i] = body_mat * local_bd;

            // Unsprung knuckle/upright (`e_wheelgrunk_*`, `locomotion_dll:0x1001ba50`).
            let gr_pivot = self.car_grunk_pivots[i];
            let local_gr = glam::Mat4::from_translation(gr_pivot + glam::Vec3::Y * wheel_jounce[i])
                * glam::Mat4::from_rotation_y(-wheel_steer[i])
                * glam::Mat4::from_rotation_z(camber_z)
                * glam::Mat4::from_translation(-gr_pivot);
            local_grunks[i] = local_gr;
            self.models[GRUNK_SLOT_BASE as usize + i] = body_mat * local_gr;
            for part in 0..4usize {
                self.models[SUSP_LINK_SLOT_BASE as usize + i * 4 + part] = body_mat;
            }
        }
        // 16 articulated 2-point aim suspension linkages (`e_wheel{hang,prop,stag,susp}_*`).
        for link in &self.car_articulated_links {
            let ci = link.corner as usize;
            if ci < 4 && link.part < 4 {
                let local_link = eval_articulated_link_local_matrix(link, local_grunks[ci]);
                let slot = SUSP_LINK_SLOT_BASE as usize + ci * 4 + link.part as usize;
                self.models[slot] = body_mat * local_link;
            }
        }
        self.refresh_steering_and_panel_models();
    }

    /// Applies parsed `Misc/Part2D.ini` 12-channel windscreen parameters (`RBR!0x005f7d40`).
    pub fn set_part2d_config(&mut self, cfg: rbr_formats::ini::Part2DConfig) {
        self.windscreen_renderer.set_part2d_config(cfg);
    }

    /// Configures Mode-7 external camera lens rain & dirt (`RBR!0x005f6ef0`, `0x005f7040`).
    pub fn set_windscreen_camera_lens(&mut self, active: bool, dirt_rate: f32) {
        self.windscreen_renderer
            .set_camera_lens_mode(active, dirt_rate);
    }

    /// Sets live stage wind vector in LH Y-up render space (`RBR!0x004a8fb0` -> `0x005d8b00`).
    pub fn set_wind_render(&mut self, wind_render: glam::Vec3) {
        self.effects_renderer.set_wind_render(wind_render);
    }

    /// Installs stage `Maps/PS_*.ini` + NGP 6-category fallback skidmark presets (`ngp_dll:0x10038ba0`).
    pub fn set_skidmark_table(&mut self, table: Option<SkidmarkTable>) {
        self.effects_renderer.set_skidmark_table(table);
    }

    /// Installs up to `64` stage DLS Section-4 particle emitters (`RBR!0x005e96f0`).
    pub fn set_dls_stage_emitters(&mut self, specs: Vec<DlsStageEmitterSpec>) {
        self.effects_renderer.set_dls_stage_emitters(specs);
    }

    /// Installs stage `Misc/track_w.ini` precipitation emitter configs (`RBR!0x004a0910`).
    pub fn set_precip_emitter_configs(
        &mut self,
        rain: rbr_formats::ini::PrecipEmitterConfig,
        snow: rbr_formats::ini::PrecipEmitterConfig,
    ) {
        self.effects_renderer.set_precip_emitter_configs(rain, snow);
    }

    /// Advances stage DLS Section-4 emitters (`RBR!0x005e9490`, full 3D `cam_fwd` cull `0x005d9040`).
    pub fn step_dls_stage_emitters(&mut self, cam_pos: glam::Vec3, cam_fwd: glam::Vec3, dt: f32) {
        self.effects_renderer
            .step_dls_stage_emitters(cam_pos, cam_fwd, dt);
    }

    /// Configures dual headlight cones for quartic-radius rain/snow beams (`RBR!0x005df0c0`)
    /// from the active car's `scene_gpu.headlight_anchors` gated by per-bulb `headlight_works[0/1]`.
    pub fn sync_headlight_beams_from_car(&mut self, active: bool, body_mat: glam::Mat4) {
        if !active {
            self.effects_renderer.set_headlight_beams(
                false,
                false,
                glam::Vec3::ZERO,
                glam::Vec3::NEG_Z,
                glam::Vec3::ZERO,
                glam::Vec3::NEG_Z,
            );
            return;
        }
        let anchors = self.scene_gpu.as_ref().map_or(
            HeadlightAnchors {
                left_local: glam::Vec3::new(0.55, 0.62, -1.95),
                right_local: glam::Vec3::new(-0.55, 0.62, -1.95),
                beam_rgb: [1.0, 0.96, 0.86],
            },
            |s| s.headlight_anchors,
        );
        let pos_l = body_mat.transform_point3(anchors.left_local);
        let pos_r = body_mat.transform_point3(anchors.right_local);
        let dir_l = body_mat
            .transform_vector3(glam::Vec3::new(0.04, -0.08, -1.0))
            .normalize_or(glam::Vec3::NEG_Z);
        let dir_r = body_mat
            .transform_vector3(glam::Vec3::new(-0.04, -0.08, -1.0))
            .normalize_or(glam::Vec3::NEG_Z);
        let left_ok = self.car_light_damage.headlight_works[0] && self.headlight_damage[0] < 0.99;
        let right_ok = self.car_light_damage.headlight_works[1] && self.headlight_damage[1] < 0.99;
        self.effects_renderer
            .set_headlight_beams(left_ok, right_ok, pos_l, dir_l, pos_r, dir_r);
    }

    /// Configures dual headlight cones for quartic-radius rain/snow beams (`RBR!0x005df0c0`).
    pub fn set_headlight_beams(
        &mut self,
        active: bool,
        pos_l: glam::Vec3,
        dir_l: glam::Vec3,
        pos_r: glam::Vec3,
        dir_r: glam::Vec3,
    ) {
        self.effects_renderer
            .set_headlight_beams(active, active, pos_l, dir_l, pos_r, dir_r);
    }

    /// Sets retail `CAttractDaemon` pulsing `"DEMO"` / `"PRESS ESCAPE TO CONTINUE"` overlay (`0x00544ad0`).
    pub fn set_attract_overlay(&mut self, overlay: Option<AttractModeOverlay>) {
        self.hud_renderer.set_attract_overlay(overlay);
    }

    /// Sets retail 3.0 s screenshot confirmation toast at `(10, 10)` (`RBR!0x0044a954`).
    pub fn set_screenshot_toast(&mut self, toast: Option<String>) {
        self.hud_renderer.set_screenshot_toast(toast);
    }

    /// Feeds exact 2-body `CPassenger` car-local G-force displacements `(torso_pos_vf, head_pos_vf)`
    /// (`RBR!0x00523210` -> `LocoMotion.dll!0x10023000`) into interior crew bone animation.
    pub fn set_passenger_gforce_vf(&mut self, vf: Option<(glam::Vec3, glam::Vec3)>) {
        self.passenger_gforce_vf = vf;
    }

    /// Updates Stage A/B fidelity mode across the renderer and particle effects (`STAGE-B-S2-4`,
    /// `STAGE-B-S6-8`).
    pub fn set_fidelity_mode(&mut self, mode: rbr_formats::FidelityMode) {
        self.fidelity_mode = mode;
        self.effects_renderer.set_fidelity_mode(mode);
    }

    /// Returns the active renderer Stage A/B fidelity mode.
    #[must_use]
    pub const fn fidelity_mode(&self) -> rbr_formats::FidelityMode {
        self.fidelity_mode
    }

    /// Updates and uploads 3D in-world floating pacenote billboards (`RBR!0x00576680`, `0x00574440`)
    /// rendered on existing `&self.transparent_pipeline` (`0` new GPU pipelines).
    pub fn set_3d_pacenote_billboards(
        &mut self,
        notes: &[PacenoteBillboardInput],
        car_dist_m: f32,
        cam_fwd: glam::Vec3,
    ) {
        self.pacenote_3d_mgr.build_billboards(notes, car_dist_m, cam_fwd);
        let p_quads = (self.pacenote_3d_mgr.plate_verts.len() / 4)
            .min(PacenoteBillboardManager::MAX_BILLBOARDS);
        let i_quads = (self.pacenote_3d_mgr.icon_verts.len() / 4)
            .min(PacenoteBillboardManager::MAX_BILLBOARDS);
        self.pacenote_3d_plate_indices = (p_quads * 6) as u32;
        self.pacenote_3d_icon_indices = (i_quads * 6) as u32;
        if p_quads > 0 {
            self.queue.write_buffer(
                &self.pacenote_3d_vb,
                0,
                bytemuck::cast_slice(&self.pacenote_3d_mgr.plate_verts[..p_quads * 4]),
            );
        }
        if i_quads > 0 {
            let icon_byte_off = (PacenoteBillboardManager::MAX_BILLBOARDS
                * 4
                * std::mem::size_of::<GpuVertex>()) as u64;
            self.queue.write_buffer(
                &self.pacenote_3d_vb,
                icon_byte_off,
                bytemuck::cast_slice(&self.pacenote_3d_mgr.icon_verts[..i_quads * 4]),
            );
        }
    }

    /// Triggers an animated stage character matching DLS Section-9 `node_id` (`RBR!0x005fe890` /
    /// `0x00443d00`), starting its action animation if not already triggered.
    pub fn trigger_animated_character_by_node_id(&mut self, node_id: u32) -> bool {
        let mut hit = false;
        for ch in &mut self.animated_characters {
            if ch.node_id == Some(node_id) && ch.triggered_elapsed_s.is_none() {
                ch.triggered_elapsed_s = Some(self.last_anim_elapsed_s);
                hit = true;
            }
        }
        hit
    }

    /// Queries the active `RescueHelicopter`'s named bone world position (`"default"` body bone
    /// `RBR!0x004525d0` or `"Stretcher"` bone `0x00452610`).
    #[must_use]
    pub fn rescue_helicopter_bone_world_pos(&self, bone_name: &str) -> Option<glam::Vec3> {
        let ch = self.animated_characters.iter().find(|c| {
            matches!(c.behavior, CharacterBehaviorKind::RescueHelicopter) && !c.hidden
        })?;
        eval_character_bone_world_pos(ch, bone_name, self.last_anim_elapsed_s)
    }

    /// Updates cockpit/exterior steering wheel rotation (`±270°` per `Misc/LM_Driver.ini.sample`).
    /// Positive `steer_wheel_angle_rad` turns the top of the wheel left (`+X` in `.sgc` LH space).
    pub fn set_steering_wheel_angle(&mut self, steer_wheel_angle_rad: f32) {
        self.steer_wheel_angle_rad = if steer_wheel_angle_rad.is_finite() {
            steer_wheel_angle_rad.clamp(-std::f32::consts::TAU, std::f32::consts::TAU)
        } else {
            0.0
        };
        self.refresh_steering_and_panel_models();
    }

    /// Updates animated left/right windshield wiper sweep angle (`0.0..=1.38 rad`, `RBR!0x005f4840`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005f4840, rbr_sse_non4gb:0x005f4a30
    pub fn set_wiper_angle(&mut self, angle_rad: f32) {
        self.wiper_angle_rad = if angle_rad.is_finite() {
            angle_rad.clamp(0.0, 1.65)
        } else {
            0.0
        };
        self.refresh_steering_and_panel_models();
    }

    /// Applies a `Maps/TrackSettings*.ini` weather, fog, wet-surface specular, and precipitation
    /// preset live (`HedgeHog3D.dll!0x100526f0`, `RBR!0x005e2850`).
    ///
    /// Provenance: hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10067930, rbr_sse_non4gb:0x005e2850
    pub fn set_weather_preset(&mut self, preset: &TrackWeatherPreset) {
        self.atmosphere.apply_weather_preset(preset);
        self.effects_renderer
            .set_precipitation(preset.kind.is_snow(), self.atmosphere.precipitation_intensity);
    }

    /// Updates live 3D precipitation intensity (`[0.0, 1.0]`, e.g. from `DynamicWeatherDaemon`
    /// `0x004a9b80`) without replacing active stage fog or lighting parameters.
    pub fn set_precipitation_intensity(&mut self, is_snow: bool, intensity: f32) {
        let clamped = if intensity.is_finite() {
            intensity.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.atmosphere.precipitation_intensity = clamped;
        self.effects_renderer.set_precipitation(is_snow, clamped);
    }

    /// Selects the directional shadow strategy (`ShadowMode::RetailClassic` vs `ShadowMode::FullCsm`).
    pub fn set_shadow_mode(&mut self, mode: ShadowMode) {
        self.shadow_mode = mode;
    }

    /// Returns the active directional shadow strategy.
    #[must_use]
    pub const fn shadow_mode(&self) -> ShadowMode {
        self.shadow_mode
    }

    /// Overrides RSF `RBRHUD` `CarGlassInternal.pso` windscreen opacity controls (`None` reverts to
    /// `Plugins/RBRHUD/config.ini` loaded by `RbrHudOverlayRenderer`).
    pub fn set_windscreen_params(&mut self, params: Option<WindscreenShaderParams>) {
        self.windscreen_params_override = params;
    }

    /// Returns the active RSF `RBRHUD` windscreen opacity override, if set.
    #[must_use]
    pub const fn windscreen_params_override(&self) -> Option<WindscreenShaderParams> {
        self.windscreen_params_override
    }

    /// Primes the 5-sample car ground-shadow ring buffer at stage load (`HedgeHog3D.dll!0x10001510`).
    pub fn prime_car_shadow_sample(&mut self, sample: f32) {
        self.car_shadow_ring.prime(sample);
    }

    /// Pushes a live per-frame car ground-shadow luminance sample (`HedgeHog3D.dll!0x10001510`,
    /// gated by `0.0 < height_above_ground < 5.0` per `0x10069538..0x1006955b`).
    pub fn push_car_shadow_sample(&mut self, sample: f32, height_above_ground_m: f32) {
        if height_above_ground_m > 0.0 && height_above_ground_m < 5.0 {
            self.car_shadow_ring.push(sample);
        }
    }

    /// Returns the current unconditioned 5-sample car ground-shadow factor (`0.0..=1.0`).
    #[must_use]
    pub const fn car_shadow_factor(&self) -> f32 {
        self.car_shadow_ring.shadow_factor()
    }

    /// Enables or disables the retail `Misc/PCFlares.ini` sun lens-flare chain & dazzle pass.
    pub fn set_sun_flares_enabled(&mut self, enabled: bool) {
        self.sun_flares_enabled = enabled;
    }

    /// Returns whether the retail sun lens-flare pass is currently enabled.
    #[must_use]
    pub const fn sun_flares_enabled(&self) -> bool {
        self.sun_flares_enabled
    }

    /// Number of shipped `Textures/flare/{sunflare02,flare02,flare03,flare04}.dds` sprites decoded.
    #[must_use]
    pub const fn sun_flare_shipped_dds_loaded(&self) -> usize {
        self.sun_flare_renderer.shipped_dds_loaded()
    }

    /// Returns whether shipped `Textures/car_dpshad2.tga` was decoded for the under-car drop shadow.
    #[must_use]
    pub const fn car_drop_shadow_shipped_tga_loaded(&self) -> bool {
        self.live_world_renderer.drop_shadow_shipped_tga_loaded()
    }

    /// Returns whether the under-car drop shadow emitted geometry on the most recent frame.
    #[must_use]
    pub const fn car_drop_shadow_active(&self) -> bool {
        self.live_world_renderer.drop_shadow_active()
    }

    /// Returns `(sunflare02_dds_loaded, reflection_flare_tga_loaded)` for car/wet lamp flares.
    #[must_use]
    pub const fn flare_shipped_textures_loaded(&self) -> (bool, bool) {
        self.live_world_renderer.flare_shipped_textures_loaded()
    }

    /// Returns the number of active 3D twin-curtain water-crossing splash ribbon indices uploaded.
    #[must_use]
    pub const fn active_water_splash_indices(&self) -> u32 {
        self.effects_renderer.active_splash_indices()
    }

    /// Samples a `5×9` terrain-conforming ground-height grid beneath the active vehicle pose so
    /// `Textures/car_dpshad2.tga` hugs crests, cambers, and attenuates cleanly during jumps
    /// (`RBR!0x00601a60`, `0x00603fe0`, `0x00605670`).
    pub fn update_car_drop_shadow_ground<F>(&mut self, mut ground_y_at: F)
    where
        F: FnMut(f32, f32, f32) -> f32,
    {
        let body_mat = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };
        let car_pos = body_mat.w_axis.truncate();
        if !car_pos.is_finite() || body_mat.w_axis.w < 0.5 {
            self.car_drop_shadow_ground_grid = None;
            return;
        }
        let right_xz =
            glam::Vec3::new(body_mat.x_axis.x, 0.0, body_mat.x_axis.z).normalize_or(glam::Vec3::X);
        let raw_back = glam::Vec3::new(body_mat.z_axis.x, 0.0, body_mat.z_axis.z);
        let back_xz = (raw_back - right_xz * raw_back.dot(right_xz))
            .normalize_or(glam::Vec3::new(-right_xz.z, 0.0, right_xz.x));
        let mut grid = [[self.car_default_ground_y; 5]; 9];
        for (iz, row) in grid.iter_mut().enumerate() {
            let v = iz as f32 / 8.0;
            let lz = -2.3 + v * 4.2;
            for (ix, cell) in row.iter_mut().enumerate() {
                let u = ix as f32 / 4.0;
                let lx = -1.0 + u * 2.0;
                let wp = car_pos + right_xz * lx + back_xz * lz;
                let gy = ground_y_at(wp.x, wp.z, car_pos.y);
                *cell = if gy.is_finite() {
                    gy
                } else {
                    self.car_default_ground_y
                };
            }
        }
        self.car_drop_shadow_ground_grid = Some(grid);
    }

    /// Clears any custom per-vertex ground height grid, reverting the drop shadow to the flat
    /// spawn plane (`car_default_ground_y`).
    pub fn clear_car_drop_shadow_ground(&mut self) {
        self.car_drop_shadow_ground_grid = None;
    }

    /// Advances falling 3D rain streaks or swirling snowflakes (`RBR!0x005e2850`).
    pub fn update_precipitation(&mut self, dt: f32, vehicle_vel_render: glam::Vec3) {
        self.effects_renderer
            .step_precipitation(dt, vehicle_vel_render);
    }

    /// Returns whether left/right animated `.sgc` windshield wiper nodes were bound on the active car.
    #[must_use]
    pub fn has_wipers(&self) -> bool {
        self.car_wiper_left_node.is_some() || self.car_wiper_right_node.is_some()
    }

    /// Returns the number of active falling precipitation billboards submitted on the last frame.
    #[must_use]
    pub fn active_precip_count(&self) -> usize {
        self.effects_renderer.active_precip_count()
    }

    /// Updates active brake, reverse, and headlight illumination states (`HedgeHog3D.dll!0x10068e30`).
    pub fn set_vehicle_lights(&mut self, lights: VehicleLightState) {
        self.car_lights = lights;
    }

    /// Sets dusk/night atmospheric darkness (`0.0` daylight .. `0.7` twilight .. `1.0` full night).
    pub fn set_night_dusk(&mut self, factor: f32) {
        self.atmosphere.night_dusk_factor = if factor.is_finite() {
            factor.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }

    /// Returns the active dusk/night atmospheric darkness factor (`0.0..=1.0`).
    #[must_use]
    pub const fn night_dusk(&self) -> f32 {
        self.atmosphere.night_dusk_factor
    }

    /// Sets left and right headlamp damage attenuation (`0.0` intact .. `1.0` smashed).
    pub fn set_headlight_damage(&mut self, left_dmg: f32, right_dmg: f32) {
        let l = if left_dmg.is_finite() {
            left_dmg.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let r = if right_dmg.is_finite() {
            right_dmg.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.headlight_damage = [l, r];
        self.car_light_damage.headlight_works = [l < 0.99, r < 0.99];
        self.car_light_damage.headlight_glass_intact = [l < 0.99, r < 0.99];
    }

    /// Updates per-lamp retail `CCarLightSystem` bulb & glass-lens integrity
    /// (`RBR!0x004f20c0..0x004f22a0`, `RR-12`).
    pub fn set_car_light_damage(&mut self, damage: CarLightDamageState) {
        self.car_light_damage = damage;
        if !damage.headlight_works[0] {
            self.headlight_damage[0] = 1.0;
        } else if self.headlight_damage[0] >= 0.99 {
            self.headlight_damage[0] = 0.0;
        }
        if !damage.headlight_works[1] {
            self.headlight_damage[1] = 1.0;
        } else if self.headlight_damage[1] >= 0.99 {
            self.headlight_damage[1] = 0.0;
        }
    }

    /// Updates the live localized UI chrome labels rendered by the 2D HUD / Launcher overlay.
    pub fn set_ui_locale(&mut self, labels: UiLocaleLabels) {
        self.hud_renderer.set_ui_locale(labels);
    }

    /// Current GPU quad buffer capacity of the 2D HUD / menu overlay renderer.
    #[must_use]
    pub const fn hud_quad_capacity(&self) -> usize {
        self.hud_renderer.quad_capacity()
    }

    /// Number of 2D HUD / menu quads emitted on the most recent rendered frame.
    #[must_use]
    pub const fn last_hud_quad_count(&self) -> usize {
        self.hud_renderer.last_quad_count()
    }

    /// Number of additive car/start-clock light flare quads emitted on the most recent frame.
    #[must_use]
    pub const fn last_flare_quad_count(&self) -> u32 {
        self.live_world_renderer.active_flare_quads()
    }

    /// Computes world-space left & right dynamic car headlight spotlight uniforms
    /// (`RBRHUD.dll!0x103698e0` RSF world spotlight cones) using precomputed scene headlight anchors.
    fn compute_headlight_uniforms(&self) -> HeadlightUniforms {
        let night = self.atmosphere.night_dusk_factor.clamp(0.0, 1.0);
        let base_on = self.car_lights.headlights;
        let body_mat = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };
        let anchors = self.scene_gpu.as_ref().map_or(
            HeadlightAnchors {
                left_local: glam::Vec3::new(0.55, 0.62, -1.95),
                right_local: glam::Vec3::new(-0.55, 0.62, -1.95),
                beam_rgb: [1.0, 0.96, 0.86],
            },
            |s| s.headlight_anchors,
        );
        let left_local = anchors.left_local;
        let right_local = anchors.right_local;
        let beam_rgb = anchors.beam_rgb;

        // Aim beams slightly downward onto the road ahead (~4.5 deg pitch) with gentle left/right spread.
        let aim_l_world = body_mat
            .transform_vector3(glam::Vec3::new(0.04, -0.08, -1.0))
            .normalize_or(glam::Vec3::Z);
        let aim_r_world = body_mat
            .transform_vector3(glam::Vec3::new(-0.04, -0.08, -1.0))
            .normalize_or(glam::Vec3::Z);
        let pos_l_world = body_mat.transform_point3(left_local);
        let pos_r_world = body_mat.transform_point3(right_local);

        // Boost perceived beam punch cleanly in dusk/night/fog/rain while keeping daylight realistic.
        let env_boost = 1.0 + night * 1.15 + self.atmosphere.overcast_factor * 0.25;
        let int_l = if base_on && self.car_light_damage.headlight_works[0] {
            ((1.0 - self.headlight_damage[0]) * env_boost).max(0.0)
        } else {
            0.0
        };
        let int_r = if base_on && self.car_light_damage.headlight_works[1] {
            ((1.0 - self.headlight_damage[1]) * env_boost).max(0.0)
        } else {
            0.0
        };
        let range = 95.0f32;
        let outer_cos = 26.0f32.to_radians().cos();
        let inner_cos = 11.0f32.to_radians().cos();

        HeadlightUniforms {
            pos_l: [pos_l_world.x, pos_l_world.y, pos_l_world.z, int_l],
            dir_l: [aim_l_world.x, aim_l_world.y, aim_l_world.z, range],
            pos_r: [pos_r_world.x, pos_r_world.y, pos_r_world.z, int_r],
            dir_r: [aim_r_world.x, aim_r_world.y, aim_r_world.z, range],
            color: [beam_rgb[0], beam_rgb[1], beam_rgb[2], outer_cos],
            params: [inner_cos, night, self.atmosphere.wetness, 0.0],
        }
    }

    /// Updates the 7 detachable car body panel transforms (`RBR!0x0046b160`, `0x0051fd00`).
    /// Attached panels move with the car body; detached panels render their actual `.sgc` panel
    /// geometry at their live 6-DOF tumbling rigid-body pose!
    pub fn set_detached_panels(&mut self, panels: [DetachedPanelPose; 7]) {
        self.detached_panels = panels;
        self.refresh_steering_and_panel_models();
    }

    fn refresh_steering_and_panel_models(&mut self) {
        let body_mat = self.models[1];
        // Exact `LocoMotion.dll!0x10020ad8` (`D4-12`): scale visual steering wheel rotation from
        // `±270°` physics lock into `±LM_Driver.ini Max Steeringwheel degrees` so the wheel mesh
        // stays locked in step with the driver's hands across the entire steering sweep.
        let visual_steer_rad = crate::driver_ik::visual_steer_wheel_angle_rad(
            self.steer_wheel_angle_rad,
            &self.lm_driver_config,
        );
        // Exterior `e_*` (`11, 20, 21`) and interior `i_*` (`22, 23, 24`) steering/wiper models
        // occupy dedicated slots so Cockpit mode never overwrites CSM shadow-casting `e_*` slots.
        if let Some(node_m) = self.car_steering_node_matrix {
            // In LH `.sgc` space (+X left, +Y up, -Z forward), rotating around +Z by `-angle`
            // moves the top of the steering wheel (+Y) toward +X (left).
            self.models[STEERING_WHEEL_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(-visual_steer_rad);
        } else {
            self.models[STEERING_WHEEL_SLOT as usize] = body_mat;
        }
        if let Some(node_m) = self
            .car_interior_steering_node_matrix
            .or(self.car_steering_node_matrix)
        {
            self.models[INTERIOR_STEERING_WHEEL_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(-visual_steer_rad);
        } else {
            self.models[INTERIOR_STEERING_WHEEL_SLOT as usize] = body_mat;
        }
        for pi in 0..7 {
            let slot = DETACHABLE_PANEL_SLOT_BASE as usize + pi;
            let state = self.detached_panels[pi];
            if state.detached {
                self.models[slot] = match state.world_matrix {
                    Some(prop_world) => {
                        prop_world * glam::Mat4::from_translation(-self.car_panel_pivots[pi])
                    }
                    None => glam::Mat4::ZERO,
                };
            } else if let Some(local_delta) = state.local_offset {
                let p = self.car_panel_hinge_pivots[pi];
                self.models[slot] = body_mat
                    * glam::Mat4::from_translation(p)
                    * local_delta
                    * glam::Mat4::from_translation(-p);
            } else {
                self.models[slot] = body_mat;
            }
        }
        if let Some((node_m, sign)) = self.car_wiper_left_node {
            self.models[WIPER_LEFT_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(sign * self.wiper_angle_rad);
        } else {
            self.models[WIPER_LEFT_SLOT as usize] = body_mat;
        }
        if let Some((node_m, sign)) = self
            .car_interior_wiper_left_node
            .or(self.car_wiper_left_node)
        {
            self.models[INTERIOR_WIPER_LEFT_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(sign * self.wiper_angle_rad);
        } else {
            self.models[INTERIOR_WIPER_LEFT_SLOT as usize] = body_mat;
        }
        if let Some((node_m, sign)) = self.car_wiper_right_node {
            self.models[WIPER_RIGHT_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(sign * self.wiper_angle_rad);
        } else {
            self.models[WIPER_RIGHT_SLOT as usize] = body_mat;
        }
        if let Some((node_m, sign)) = self
            .car_interior_wiper_right_node
            .or(self.car_wiper_right_node)
        {
            self.models[INTERIOR_WIPER_RIGHT_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(sign * self.wiper_angle_rad);
        } else {
            self.models[INTERIOR_WIPER_RIGHT_SLOT as usize] = body_mat;
        }
    }

    /// Forces the next [`Self::update_car_deformation`] call to re-evaluate and re-upload GPU
    /// mesh vertices even if the restored `VehicleDamageState::deform_revision` matches the
    /// previously uploaded revision (e.g. after branching from a checkpoint into a different dent).
    pub fn invalidate_car_deformation(&mut self) {
        self.applied_deform_revision = None;
    }

    /// Sets live progressive car mud accumulation (`0.0..=0.9`, `HedgeHog3D.dll!0x10001420`),
    /// sRGB mud color tint (`HedgeHog3D.dll!0x10001230`), and 3D window crack intensities
    /// `[front, rear, left, right]` (`0.0..=1.0`, `HedgeHog3D.dll!0x10017f50`).
    pub fn set_car_wear(
        &mut self,
        mud_amount: f32,
        mud_rgb_srgb: [f32; 3],
        window_cracks: [f32; 4],
    ) {
        let lin = |c: f32| {
            if c.is_finite() {
                c.clamp(0.0, 1.0).powf(2.2)
            } else {
                0.0
            }
        };
        let mud = if mud_amount.is_finite() {
            mud_amount.clamp(0.0, 0.9)
        } else {
            0.0
        };
        self.car_wear_mud = [
            lin(mud_rgb_srgb[0]),
            lin(mud_rgb_srgb[1]),
            lin(mud_rgb_srgb[2]),
            mud,
        ];
        self.car_window_cracks = window_cracks.map(|c| {
            if c.is_finite() {
                c.clamp(0.0, 1.0)
            } else {
                0.0
            }
        });
    }

    /// Re-evaluates live `.sgc` car body vertex deformation (`HedgeHog3D.dll!0x10003b80`) whenever
    /// `revision` changes and streams updated vertices directly into the GPU vertex buffer.
    ///
    /// Returns the maximum vertex displacement applied (in meters), or `0.0` if unchanged.
    ///
    /// Provenance: hedgehog3d_dll:0x10003b80, hedgehog3d_dll:0x1000acf0
    pub fn update_car_deformation(&mut self, zone_damage: &[f32; 64], revision: u32) -> f32 {
        if self.applied_deform_revision == Some(revision) || self.deformable_car_meshes.is_empty() {
            return 0.0;
        }
        let Some(scene_gpu) = self.scene_gpu.as_ref() else {
            return 0.0;
        };
        self.applied_deform_revision = Some(revision);

        let mut max_disp = 0.0f32;
        let vstride = std::mem::size_of::<GpuVertex>() as u64;

        for mesh in &self.deformable_car_meshes {
            let n = mesh.base_vertices.len().min(mesh.local_base_positions.len());
            if n == 0 {
                continue;
            }
            self.deform_local_scratch.resize(n, [0.0; 3]);
            self.deform_scrape_scratch.resize(n, 0.0);
            let disp = mesh.deform.evaluate_with_scrape(
                &mesh.local_base_positions[..n],
                zone_damage,
                &mut self.deform_local_scratch,
                &mut self.deform_scrape_scratch,
            );
            max_disp = max_disp.max(disp);

            self.skin_gpu_scratch.clear();
            self.skin_gpu_scratch.reserve(n);
            for (((&base_v, &local_p), &base_local_p), &scrape_w) in mesh
                .base_vertices
                .iter()
                .zip(self.deform_local_scratch.iter())
                .zip(mesh.local_base_positions.iter())
                .zip(self.deform_scrape_scratch.iter())
                .take(n)
            {
                let mut v = base_v;
                let lp = glam::Vec3::from(local_p);
                let base_lp = glam::Vec3::from(base_local_p);
                let delta = (lp - base_lp).length();
                v.position = mesh.mesh_mat.transform_point3(lp).to_array();
                v.uv3[0] = scrape_w;
                if delta > 0.002 {
                    // Subtle crease darkening proportional to local metal crumple (`<= 28%`).
                    let shade = (1.0 - (delta * 2.2).min(0.28)).clamp(0.72, 1.0);
                    v.color = [shade, shade, shade, v.color[3]];
                }
                self.skin_gpu_scratch.push(v);
            }

            let byte_offset = u64::from(mesh.vertex_start) * vstride;
            self.queue.write_buffer(
                &scene_gpu.vertex_buffer,
                byte_offset,
                bytemuck::cast_slice(&self.skin_gpu_scratch),
            );
        }
        max_disp
    }

    /// Uploads live 6-DOF tumbling non-car breakable prop boxes (knocked fence posts & props).
    pub fn update_dynamic_props(&mut self, items: &[DynamicPropRenderItem]) {
        self.live_world_renderer
            .update_dynamic_props(&self.queue, items);
    }

    /// Sets the live 3D stage-start digital countdown clock state (`HedgeHog3D.dll!0x100706c0`,
    /// `0x10070b20`, `Textures/start_clock_digits.dds`).
    pub fn set_start_clock_state(&mut self, state: StartClockDisplayState) {
        self.start_clock_state = state;
    }

    /// Controls whether the interior driver mesh (`CrewRole::Driver`) is hidden to prevent
    /// camera clipping in driver-eye `Cockpit` view (`HedgeHog3D.dll!0x10007620`).
    pub fn set_hide_driver_in_cockpit(&mut self, hide: bool) {
        self.hide_driver_in_cockpit = hide;
    }

    /// Switches between retail exterior (`e_*`) and high-LOD interior (`i_*`) car model buckets
    /// (`HedgeHog3D.dll!0x1001e090`), automatically falling back to exterior draws if the active
    /// scene contains zero `InteriorOnly` draws. Also updates steering wheel & wiper spindle slots
    /// (`11, 20, 21`) to the active `e_*` vs `i_*` `NodeTM`.
    pub fn set_cockpit_interior_mode(&mut self, interior: bool) {
        self.cockpit_interior_mode = interior;
        self.refresh_steering_and_panel_models();
    }

    /// Marks whether a car-hidden bumper camera (`HedgeHog3D!0x10066d20` `[world+0x64c] == 2`) is
    /// active so `pc_e_premove` cabin particle occlusion is skipped per `0x10076965`.
    pub fn set_bumper_camera_mode(&mut self, bumper: bool) {
        self.bumper_camera_mode = bumper;
    }

    /// Sets `NGPCarMenu` per-part cockpit visibility overrides (`CockpitSteeringWheel`,
    /// `CockpitWipers`, `CockpitWindscreen`), applied cleanly during cockpit/interior rendering.
    pub fn set_cockpit_visibility(
        &mut self,
        overrides: crate::scene::CockpitVisibilityOverrides,
    ) {
        self.cockpit_visibility = overrides;
    }

    /// Sets or clears the live in-stage `PaceNote.dll` Camera & Seat Editor overlay (`[F6]`).
    pub fn set_camera_editor(&mut self, state: Option<crate::hud::CameraEditorOverlay>) {
        self.camera_editor_state = state;
    }

    /// Returns whether the active scene contains dedicated `i_*` interior cockpit draws.
    #[must_use]
    pub fn has_interior_cockpit(&self) -> bool {
        self.scene_gpu
            .as_ref()
            .is_some_and(|s| s.has_interior_cockpit_draws)
    }

    /// Returns whether retail `i_*` interior cockpit mode is currently requested.
    #[must_use]
    pub const fn cockpit_interior_mode(&self) -> bool {
        self.cockpit_interior_mode
    }

    /// Returns the active GPU model transform matrix for dynamic slot `slot` (`0..MAX_MODEL_SLOTS`).
    #[must_use]
    pub fn model_slot_matrix(&self, slot: usize) -> glam::Mat4 {
        self.models.get(slot).copied().unwrap_or(glam::Mat4::IDENTITY)
    }

    /// Returns whether `Plugins/RBRCountdown/` digit/dot sprites were loaded into the HUD atlas.
    #[must_use]
    pub const fn has_rbr_countdown_atlas(&self) -> bool {
        self.hud_renderer.countdown_available()
    }

    /// Returns the active NGP `[NGP] gearChangeIndicatorDeltaRPM` loaded from `RichardBurnsRally.ini`.
    #[must_use]
    pub const fn ngp_shift_delta_rpm(&self) -> f32 {
        self.hud_renderer.ngp_shift_delta_rpm()
    }

    /// Enables or disables the offscreen rearview mirror RTT pass and top-center virtual interior
    /// mirror overlay.
    pub fn set_rearview_mirror(&mut self, enabled: bool, show_virtual_overlay: bool) {
        self.mirror_enabled = enabled;
        self.virtual_mirror_visible = show_virtual_overlay;
    }

    /// Returns total retail gear-shift Bezier duration (`len_steer_to_gear * 2 + len_gear_to_pushed`,
    /// `0.80 s` with shipped `Misc/LM_Driver.ini`; `D4-4`).
    #[must_use]
    pub fn driver_shift_total_duration_s(&self) -> f32 {
        let lm = &self.lm_driver_config;
        (lm.len_steer_to_gear.max(0.05) * 2.0 + lm.len_gear_to_pushed.max(0.05)).max(0.25)
    }

    /// Updates live steering, gearshift, and handbrake inputs for `Misc/LM_Driver.ini` interior
    /// driver animation (`LocoMotion.dll!0x1001ea00`).
    pub fn set_driver_anim_input(&mut self, input: DriverAnimInput) {
        self.driver_anim = input;
    }

    /// Returns whether the loaded stage contains a 3D `START_CLOCK` prop (`HedgeHog3D.dll!0x100706c0`).
    #[must_use]
    pub const fn has_start_clock(&self) -> bool {
        self.start_clock_matrix.is_some()
    }

    /// Returns whether `Textures/start_clock_digits.dds` was loaded from shipped game assets.
    #[must_use]
    pub const fn start_clock_shipped_dds_loaded(&self) -> bool {
        self.live_world_renderer.start_clock_shipped_dds_loaded()
    }

    /// Returns the number of loaded interior crew characters (`Driver` + `CoDriver`).
    #[must_use]
    pub fn crew_character_count(&self) -> usize {
        self.animated_characters
            .iter()
            .filter(|c| {
                matches!(
                    c.behavior,
                    CharacterBehaviorKind::InteriorDriver | CharacterBehaviorKind::InteriorCoDriver
                )
            })
            .count()
    }

    /// Returns how many reactive trackside spectators/marshals/wildlife have triggered from car proximity.
    #[must_use]
    pub fn triggered_character_count(&self) -> usize {
        self.animated_characters
            .iter()
            .filter(|c| c.triggered_elapsed_s.is_some())
            .count()
    }

    /// Evaluates `.dls` `AnimationTrigger` velocity-lead triggers (`RBR!0x00477ff0`, `RR-13`):
    /// fires any trackside animated character whose `.lbs` `(2, 14)` `node_id` matches a trigger
    /// where `driveline_dist_m > trigger.distance_m - trigger.lead_s * speed_mps.max(0.0)`.
    pub fn evaluate_stage_animation_triggers(
        &mut self,
        driveline_dist_m: f32,
        speed_mps: f32,
        elapsed_s: f32,
    ) {
        if self.stage_animation_triggers.is_empty() || self.animated_characters.is_empty() {
            return;
        }
        let v = if speed_mps.is_finite() {
            speed_mps.max(0.0)
        } else {
            0.0
        };
        if !driveline_dist_m.is_finite() {
            return;
        }
        for tr in &self.stage_animation_triggers {
            let trigger_at = tr.distance_m - tr.lead_s.max(0.0) * v;
            if driveline_dist_m > trigger_at && driveline_dist_m <= tr.distance_m + 100.0 {
                for ch in &mut self.animated_characters {
                    if ch.node_id == Some(tr.object_id) && ch.triggered_elapsed_s.is_none() {
                        ch.triggered_elapsed_s = Some(elapsed_s);
                    }
                }
            }
        }
    }

    /// Evaluates `.sga`-driven linear-blend skinning (`HedgeHog3D.dll!0x1007f4c0`) for interior
    /// driver/co-driver crew (`Misc/LM_Driver.ini`, `LocoMotion.dll!0x1001ea00`) and nearby
    /// trackside marshals, photographers, and wildlife hazards (`HedgeHog3D.dll!0x10059230`),
    /// streaming updated vertex poses directly into VRAM.
    ///
    /// Provenance: hedgehog3d_dll:0x10005890, hedgehog3d_dll:0x1007f4c0, locomotion_dll:0x10018130, locomotion_dll:0x1001ea00
    pub fn update_animated_characters(&mut self, elapsed_s: f32) {
        if elapsed_s.is_finite() {
            self.water_anim_time_s = elapsed_s;
        }
        if self.animated_characters.is_empty() {
            return;
        }
        let Some(scene_gpu) = self.scene_gpu.as_mut() else {
            return;
        };
        let vstride = std::mem::size_of::<GpuVertex>() as u64;
        let body_mat = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };
        let car_pos = body_mat.w_axis.truncate();
        let dt_anim = if elapsed_s.is_finite() {
            (elapsed_s - self.last_anim_elapsed_s).clamp(0.0, 0.1)
        } else {
            0.0
        };
        if elapsed_s.is_finite() {
            self.last_anim_elapsed_s = elapsed_s;
        }
        let lm = &self.lm_driver_config;
        let drv = self.driver_anim;
        let force_birdstrike = self.force_birdstrike;

        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            // Handle dynamic living-world set-pieces (`BirdStrike`, `CarFlipSpectator`, `RescueHelicopter`)
            // before generic trackside proximity culling.
            match ch.behavior {
                CharacterBehaviorKind::BirdStrike { .. } => {
                    let armed = ch.birdstrike_armed || force_birdstrike;
                    if !armed || ch.birdstrike_stage >= 3 {
                        continue;
                    }
                    if ch.birdstrike_stage == 0 {
                        let rest_pos = ch.rest_world_matrix.w_axis.truncate();
                        let triggered = ch.triggered_elapsed_s.is_some()
                            || (ch.trigger_radius_m > 0.0
                                && rest_pos.distance(car_pos) <= ch.trigger_radius_m);
                        if !triggered {
                            continue;
                        }
                        ch.birdstrike_stage = 1;
                        ch.event_elapsed_s = 0.0;
                        ch.hidden = false;
                        if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                            for &di in indices {
                                if let Some(d) = scene_gpu.draws.get_mut(di) {
                                    d.hidden = false;
                                }
                            }
                        }
                    } else {
                        ch.event_elapsed_s += dt_anim;
                    }

                    // Retail `NParticleSystem2D` (`0x005f68e6` + `0x00443c6c`): track live windscreen
                    // world position (`local -Z` is forward in RBR `.sgc` space, matching `D_path`
                    // approaching from `z = -24.08 m -> 0.0`).
                    let u = ch.birdstrike_uv[0];
                    let v = ch.birdstrike_uv[1];
                    let ws_local = glam::Vec3::new((u - 0.5) * 1.10, 1.05 + (1.0 - v) * 0.35, -0.55);
                    let ws_world = body_mat.transform_point3(ws_local);
                    let (_, car_rot, _) = body_mat.to_scale_rotation_translation();
                    ch.world_matrix = glam::Mat4::from_rotation_translation(car_rot, ws_world);

                    let strike_a_dur = ch
                        .action_animation
                        .as_ref()
                        .map_or(0.5, |a| a.duration().max(0.1));
                    let strike_b_dur = ch
                        .secondary_action_animation
                        .as_ref()
                        .map_or(1.5, |a| a.duration().max(0.1));

                    if ch.birdstrike_stage == 1 && ch.event_elapsed_s >= strike_a_dur {
                        ch.birdstrike_stage = 2;
                        self.pending_birdstrike_impacts.push(ws_world);
                    }
                    if ch.birdstrike_stage == 2 && ch.event_elapsed_s >= strike_a_dur + strike_b_dur {
                        ch.birdstrike_stage = 3;
                        ch.hidden = true;
                        if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                            for &di in indices {
                                if let Some(d) = scene_gpu.draws.get_mut(di) {
                                    d.hidden = true;
                                }
                            }
                        }
                        continue;
                    }
                }
                CharacterBehaviorKind::CarFlipSpectator { .. } => {
                    if ch.hidden {
                        continue;
                    }
                    ch.event_elapsed_s += dt_anim;
                }
                CharacterBehaviorKind::RescueHelicopter => {
                    if ch.hidden {
                        continue;
                    }
                }
                _ => {
                    // Distance-cull CPU skinning for distant world-static trackside characters (`> 125m`)
                    // so 40+ authored stage characters stay fast at 60+ fps.
                    if ch.transform_slot == 0 {
                        let ch_pos = ch.world_matrix.w_axis.truncate();
                        let dist = ch_pos.distance(car_pos);
                        if ch.trigger_radius_m > 0.0
                            && ch.triggered_elapsed_s.is_none()
                            && dist <= ch.trigger_radius_m
                        {
                            ch.triggered_elapsed_s = Some(elapsed_s);
                        }
                        if !ch.no_cull && dist > 125.0 {
                            continue;
                        }
                    }
                }
            }

            let mut use_elapsed = false;
            let mut active_anim: Option<&rbr_formats::sga::SgaAnimation> = None;
            let mut sample_time = 0.0f32;
            let mut looping = false;
            let posed_meshes = match ch.behavior {
                CharacterBehaviorKind::InteriorDriver => {
                    // Exact `LocoMotion.dll!0x10022e30` / `0x10022b90` / `0x10022380` / `0x10023000`:
                    // keeps left hand locked to steering wheel, drives right arm along `LM_Driver.ini`
                    // cubic Bezier curves, applies clamped `CSigIncarShake` / `CPassenger` to spine/head,
                    // and re-anchors both hands with analytical 2-bone arm IK.
                    crate::driver_ik::evaluate_driver_pose_with_ik_and_passenger(
                        &ch.character,
                        ch.animation.as_ref(),
                        lm,
                        drv,
                        ch.driver_anchors.as_ref(),
                        ch.unit_scale,
                        self.passenger_gforce_vf,
                    )
                }
                CharacterBehaviorKind::InteriorCoDriver => {
                    // Exact `LocoMotion.dll!0x1001e360` (`14.133 s` wrap): retail `RBR!0x00523210`
                    // hardcodes `car_id = 0` leaving the co-driver's shake buffer zeroed in Stage A;
                    // Stage B (`STAGE-B-S2-4`) restores live co-driver G-force shake (`0x10023000`).
                    crate::driver_ik::evaluate_codriver_pose_with_fidelity(
                        &ch.character,
                        ch.animation.as_ref(),
                        elapsed_s,
                        ch.time_offset_s,
                        drv,
                        ch.unit_scale,
                        self.passenger_gforce_vf,
                        self.fidelity_mode,
                    )
                }
                _ => {
                    let (anim_ref, t_s, lp) = match ch.behavior {
                        CharacterBehaviorKind::TracksideReactive
                        | CharacterBehaviorKind::WildlifeHazard => {
                            if let (Some(trig_t), Some(act)) =
                                (ch.triggered_elapsed_s, ch.action_animation.as_ref())
                            {
                                let dt_trig = (elapsed_s - trig_t).max(0.0);
                                (Some(act), dt_trig, false)
                            } else {
                                (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                            }
                        }
                        CharacterBehaviorKind::StartMarshal => {
                            if self.start_clock_state.active {
                                let dur =
                                    ch.animation.as_ref().map_or(0.0, |a| a.duration().max(0.0));
                                if self.start_clock_state.green_light {
                                    (ch.animation.as_ref(), dur, false)
                                } else {
                                    let rem_s = self.start_clock_state.minutes as f32 * 60.0
                                        + self.start_clock_state.seconds as f32
                                        + self.start_clock_state.centiseconds as f32 * 0.01;
                                    let frac = (1.0 - rem_s.clamp(0.0, 5.0) / 5.0).clamp(0.0, 1.0);
                                    (ch.animation.as_ref(), frac * dur, false)
                                }
                            } else {
                                (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                            }
                        }
                        CharacterBehaviorKind::StaticLoop => {
                            (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                        }
                        CharacterBehaviorKind::CarFlipSpectator { .. } => {
                            let dur = ch
                                .action_animation
                                .as_ref()
                                .map_or(3.0, |a| a.duration().max(0.1));
                            if ch.event_elapsed_s < dur || ch.animation.is_none() {
                                (
                                    ch.action_animation.as_ref(),
                                    ch.event_elapsed_s.min(dur),
                                    false,
                                )
                            } else {
                                (ch.animation.as_ref(), ch.event_elapsed_s - dur, true)
                            }
                        }
                        CharacterBehaviorKind::BirdStrike { .. } => {
                            let strike_a_dur = ch
                                .action_animation
                                .as_ref()
                                .map_or(0.5, |a| a.duration().max(0.1));
                            if ch.birdstrike_stage == 1 {
                                (ch.action_animation.as_ref(), ch.event_elapsed_s, false)
                            } else if ch.birdstrike_stage == 2 {
                                (
                                    ch.secondary_action_animation.as_ref(),
                                    (ch.event_elapsed_s - strike_a_dur).max(0.0),
                                    false,
                                )
                            } else {
                                (ch.animation.as_ref(), 0.0, false)
                            }
                        }
                        CharacterBehaviorKind::RescueHelicopter => {
                            use_elapsed = true;
                            let fly_in_dur = ch
                                .action_animation
                                .as_ref()
                                .map_or(21.333, |a| a.duration().max(1.0));
                            let takeoff_dur = ch
                                .secondary_action_animation
                                .as_ref()
                                .map_or(16.0, |a| a.duration().max(1.0));
                            if ch.event_elapsed_s < fly_in_dur {
                                (ch.action_animation.as_ref(), ch.event_elapsed_s, false)
                            } else if ch.event_elapsed_s < fly_in_dur + takeoff_dur
                                && ch.secondary_action_animation.is_some()
                            {
                                (
                                    ch.secondary_action_animation.as_ref(),
                                    ch.event_elapsed_s - fly_in_dur,
                                    false,
                                )
                            } else {
                                (ch.animation.as_ref(), ch.event_elapsed_s, true)
                            }
                        }
                        CharacterBehaviorKind::InteriorDriver
                        | CharacterBehaviorKind::InteriorCoDriver => unreachable!(),
                    };
                    active_anim = anim_ref;
                    sample_time = t_s;
                    looping = lp;
                    if use_elapsed {
                        ch.character
                            .evaluate_pose_elapsed(active_anim, sample_time, looping, ch.unit_scale)
                    } else {
                        ch.character
                            .evaluate_pose(active_anim, sample_time, looping, ch.unit_scale)
                    }
                }
            };

            // Cache live world-space `"default"` and `"Stretcher"` bone poses for Rescue Helicopter.
            if matches!(ch.behavior, CharacterBehaviorKind::RescueHelicopter) {
                let def_local = ch
                    .character
                    .bone_world_position_elapsed(
                        active_anim,
                        sample_time,
                        looping,
                        ch.unit_scale,
                        "default",
                    )
                    .map(glam::Vec3::from)
                    .unwrap_or(glam::Vec3::ZERO);
                let str_local = ch
                    .character
                    .bone_world_position_elapsed(
                        active_anim,
                        sample_time,
                        looping,
                        ch.unit_scale,
                        "Stretcher",
                    )
                    .map(glam::Vec3::from)
                    .unwrap_or(def_local);
                let default_world = ch.world_matrix.transform_point3(def_local);
                let stretcher_world = ch.world_matrix.transform_point3(str_local);
                let velocity_world = if dt_anim > 1e-4
                    && let Some(prev) = self.prev_rescue_heli_default
                {
                    (default_world - prev) / dt_anim
                } else {
                    glam::Vec3::ZERO
                };
                self.prev_rescue_heli_default = Some(default_world);
                self.rescue_heli_pose = Some(RescueHeliPose {
                    default_world,
                    stretcher_world,
                    velocity_world,
                });
            }
            let world_det = ch.world_matrix.determinant();
            let normal_mat = if world_det.is_finite() && world_det.abs() > 1e-8 {
                glam::Mat3::from_mat4(ch.world_matrix).inverse().transpose()
            } else {
                glam::Mat3::IDENTITY
            };
            let mut char_min = glam::Vec3::splat(f32::INFINITY);
            let mut char_max = glam::Vec3::splat(f32::NEG_INFINITY);

            for (mesh_idx, vstart, base_verts) in &ch.mesh_slices {
                let Some(posed) = posed_meshes.get(*mesh_idx) else {
                    continue;
                };
                let n = posed.positions.len().min(base_verts.len());
                if n == 0 {
                    continue;
                }
                self.skin_gpu_scratch.clear();
                self.skin_gpu_scratch.reserve(n);
                for ((&base_v, &pos), &norm) in base_verts
                    .iter()
                    .zip(posed.positions.iter())
                    .zip(posed.normals.iter())
                    .take(n)
                {
                    let mut v = base_v;
                    let wp = ch.world_matrix.transform_point3(glam::Vec3::from(pos));
                    if wp.is_finite() {
                        char_min = char_min.min(wp);
                        char_max = char_max.max(wp);
                    }
                    let wn = normal_mat.mul_vec3(glam::Vec3::from(norm));
                    v.position = wp.to_array();
                    v.normal = wn.normalize_or(glam::Vec3::Y).to_array();
                    self.skin_gpu_scratch.push(v);
                }
                let byte_offset = u64::from(*vstart) * vstride;
                self.queue.write_buffer(
                    &scene_gpu.vertex_buffer,
                    byte_offset,
                    bytemuck::cast_slice(&self.skin_gpu_scratch),
                );
            }

            // Keep world-space culling AABB synchronized with live root motion (birds flying
            // up to 147 m, bolting deer 14 m, dodging marshals 6-8 m).
            if ch.transform_slot == 0 && char_min.is_finite() && char_max.is_finite() {
                let pad = glam::Vec3::splat(0.45);
                let bmin = char_min - pad;
                let bmax = char_max + pad;
                let bctr = (bmin + bmax) * 0.5;
                let bhalf = (bmax - bmin) * 0.5;
                if let Some(indices) = scene_gpu.char_draw_indices.get(char_idx) {
                    for &di in indices {
                        if let Some(d) = scene_gpu.draws.get_mut(di) {
                            d.bounds_min = bmin;
                            d.bounds_max = bmax;
                            d.bounds_center = bctr;
                            d.bounds_half = bhalf;
                        }
                    }
                }
            }
        }
    }

    /// Returns `(deformable_car_meshes, animated_characters, active_dynamic_props, active_light_flares)`
    /// for telemetry and verification tests.
    #[must_use]
    pub fn live_world_stats(&self) -> (usize, usize, usize, usize) {
        (
            self.deformable_car_meshes.len(),
            self.animated_characters.len(),
            self.live_world_renderer.active_prop_count(),
            self.live_world_renderer.active_flare_count(),
        )
    }

    /// Updates or hides the translucent ghost car transforms (slots `6..=10`).
    pub fn set_ghost_pose(
        &mut self,
        visible: bool,
        body_mat: glam::Mat4,
        wheel_steer: [f32; 4],
        wheel_spin: [f32; 4],
        wheel_jounce: [f32; 4],
    ) {
        if !visible {
            for m in &mut self.models[6..11] {
                *m = glam::Mat4::ZERO;
            }
            return;
        }
        self.models[6] = body_mat;
        for i in 0..4 {
            let pivot = self.ghost_wheel_pivots[i];
            let wheel_rot = glam::Mat4::from_rotation_y(-wheel_steer[i])
                * glam::Mat4::from_rotation_x(-wheel_spin[i]);
            let local_wheel = if self.ghost_wheels_centered {
                glam::Mat4::from_translation(pivot + glam::Vec3::Y * wheel_jounce[i]) * wheel_rot
            } else {
                glam::Mat4::from_translation(pivot + glam::Vec3::Y * wheel_jounce[i])
                    * wheel_rot
                    * glam::Mat4::from_translation(-pivot)
            };
            self.models[7 + i] = body_mat * local_wheel;
        }
    }

    #[must_use]
    pub fn device(&self) -> &wgpu::Device {
        &self.device
    }

    #[must_use]
    pub fn queue(&self) -> &wgpu::Queue {
        &self.queue
    }

    #[must_use]
    pub fn supports_bc(&self) -> bool {
        self.supports_bc
    }

    #[must_use]
    pub fn adapter_name(&self) -> &str {
        &self.adapter_name
    }

    /// Sets the `openRBRTriples` multi-viewport state (`enabled = false` by default).
    pub fn set_triples_state(&mut self, state: TriplesRenderState) {
        let half_hz_active = state.enabled
            && match state.config.half_hz_mode() {
                rbr_formats::triples::TriplesHalfHzMode::Off => false,
                rbr_formats::triples::TriplesHalfHzMode::On => true,
                rbr_formats::triples::TriplesHalfHzMode::BtbOnly => state.is_btb_stage,
            };
        if !half_hz_active {
            self.triples_half_hz_cache.release();
        } else if self.triples_state.enabled != state.enabled
            || self.triples_state.config != state.config
            || (self.triples_state.car_cam_horizon_adj - state.car_cam_horizon_adj).abs() > 1e-6
        {
            self.triples_half_hz_cache.invalidate();
        }
        if self.triples_state.enabled != state.enabled
            || self.triples_state.config != state.config
        {
            self.post_process_renderer.invalidate_trail_history();
        }
        self.triples_state = state;
    }

    /// Returns whether the lazy `openRBRTriples` `side_monitors_half_hz` retention cache is
    /// currently allocated (`false` => `0 B` VRAM when Triples or `half_hz` is off).
    #[must_use]
    pub const fn has_triples_half_hz_allocated(&self) -> bool {
        self.triples_half_hz_cache.is_allocated()
    }

    #[must_use]
    pub const fn triples_state(&self) -> &TriplesRenderState {
        &self.triples_state
    }

    pub fn triples_state_mut(&mut self) -> &mut TriplesRenderState {
        &mut self.triples_state
    }

    /// Returns the center monitor pixel viewport `[x, y, w, h]` when `openRBRTriples` is active
    /// (and VR is off), used by interactive callers to clamp 2D cursor hit-testing.
    #[must_use]
    pub fn triples_center_viewport(
        &self,
        width: u32,
        height: u32,
        camera: &Camera,
    ) -> Option<[u32; 4]> {
        if self.vr_state.output_mode.is_active() || !self.triples_state.enabled {
            return None;
        }
        Some(build_triples_frame_plan(&self.triples_state, camera, width, height).center_ui_viewport)
    }

    /// Sets the `openRBRVR` stereo/mirror state (`VrOutputMode::Off` by default).
    pub fn set_vr_state(&mut self, state: VrRenderState) {
        if !state.output_mode.is_active() {
            self.vr_quad_renderer.release_overlay_target();
        } else {
            self.triples_half_hz_cache.release();
        }
        if self.vr_state.output_mode != state.output_mode {
            self.post_process_renderer.invalidate_trail_history();
        }
        self.vr_state = state;
    }

    #[must_use]
    pub const fn vr_state(&self) -> &VrRenderState {
        &self.vr_state
    }

    pub fn vr_state_mut(&mut self) -> &mut VrRenderState {
        &mut self.vr_state
    }

    /// Returns whether the lazy VR floating-quad offscreen texture is currently allocated
    /// (`false` => `0 B` VR VRAM when VR is off).
    #[must_use]
    pub const fn has_vr_overlay_target_allocated(&self) -> bool {
        self.vr_quad_renderer.is_allocated()
    }

    /// Sets the `GaugerPlugin` 2-column telemetry bar-graph overlay state (`enabled = false` default).
    pub fn set_gauger_state(&mut self, state: GaugerOverlayState) {
        self.gauger_state = state;
    }

    #[must_use]
    pub const fn gauger_state(&self) -> &GaugerOverlayState {
        &self.gauger_state
    }

    pub fn gauger_state_mut(&mut self) -> &mut GaugerOverlayState {
        &mut self.gauger_state
    }

    /// Updates live telemetry feeding `GaugerPlugin`.
    pub fn set_gauger_telemetry(&mut self, input: GaugerTelemetryInput) {
        self.gauger_telemetry = input;
    }

    #[must_use]
    pub const fn rbrhud_telemetry(&self) -> &RbrHudTelemetrySnapshot {
        &self.rbrhud_telemetry
    }

    /// Renders one frame into `target_view` of dimensions `width × height`.
    pub fn render_to_view(
        &mut self,
        target_view: &wgpu::TextureView,
        width: u32,
        height: u32,
        camera: &Camera,
    ) {
        // Fast path during full-screen async loading or desktop Game-Folder Setup: clear directly
        // to dark slate and render the SDF overlay card without burning shadow or 3D scene passes.
        if self.loading_state.is_some() || self.setup_state.is_some() {
            let mut encoder = self
                .device
                .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                    label: Some("rbr_fullscreen_overlay_encoder"),
                });
            let suppress_vr_loading = self.vr_state.output_mode.is_active()
                && self.loading_state.is_some()
                && !self.vr_state.config.draw_loading_screen;
            {
                let clear_rgb = if suppress_vr_loading {
                    (0.0, 0.0, 0.0)
                } else if self.color_format.has_srgb_suffix() {
                    (0.006, 0.010, 0.018)
                } else {
                    let enc = |c: f64| -> f64 {
                        let x = c.clamp(0.0, 1.0);
                        if x <= 0.003_130_8 {
                            12.92 * x
                        } else {
                            1.055 * x.powf(1.0 / 2.4) - 0.055
                        }
                    };
                    (enc(0.006), enc(0.010), enc(0.018))
                };
                let _clear = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_fullscreen_overlay_clear"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: target_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color {
                                r: clear_rgb.0,
                                g: clear_rgb.1,
                                b: clear_rgb.2,
                                a: 1.0,
                            }),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
            }
            if !suppress_vr_loading {
                if self.vr_state.output_mode == VrOutputMode::SideBySide {
                    let vr_plan = build_vr_frame_plan(&self.vr_state, camera, width, height);
                    let ov_w = (width / 2).clamp(320, 1280);
                    let ov_h = height.clamp(240, 1080);
                    let ov_view = self
                        .vr_quad_renderer
                        .ensure_overlay_target(&self.device, ov_w, ov_h);
                    {
                        let _clear_ov = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                            label: Some("rbr_vr_loading_overlay_clear"),
                            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                                view: ov_view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                                    store: wgpu::StoreOp::Store,
                                },
                            })],
                            depth_stencil_attachment: None,
                            timestamp_writes: None,
                            occlusion_query_set: None,
                            multiview_mask: None,
                        });
                    }
                    self.hud_renderer.render(
                        &self.device,
                        &self.queue,
                        &mut encoder,
                        ov_view,
                        (ov_w, ov_h),
                        None,
                        None,
                        None,
                        self.loading_state.as_ref(),
                        self.setup_state.as_ref(),
                        None,
                        0.0,
                        0.0,
                        None,
                        None,
                        None,
                        None,
                        None,
                    );
                    let ov_aspect = ov_w as f32 / ov_h.max(1) as f32;
                    let geom = VrQuadGeometry::menu_quad(ov_aspect, self.vr_state.config.menu_size);
                    self.vr_quad_renderer.composite_into_eyes(
                        &self.queue,
                        &mut encoder,
                        target_view,
                        &vr_plan.views,
                        geom,
                    );
                } else {
                    let ui_vp = self.triples_center_viewport(width, height, camera);
                    self.hud_renderer.render(
                        &self.device,
                        &self.queue,
                        &mut encoder,
                        target_view,
                        (width, height),
                        ui_vp,
                        None,
                        None,
                        self.loading_state.as_ref(),
                        self.setup_state.as_ref(),
                        None,
                        0.0,
                        0.0,
                        None,
                        None,
                        None,
                        None,
                        None,
                    );
                }
            }
            self.last_frame_stats = FrameRenderStats::default();
            self.queue.submit(std::iter::once(encoder.finish()));
            return;
        }

        self.ensure_frame_targets(width, height);

        // Plan single-view (Stage A baseline), `openRBRTriples` (up to 3 off-axis monitors),
        // or `openRBRVR` (2 stereo eyes SBS or cropped desktop mirror).
        struct ActiveMainView {
            uniform_slot: usize,
            viewport: [u32; 4],
            camera: Camera,
            view_proj: glam::Mat4,
            inv_view_proj: glam::Mat4,
            frustum: FrustumPlanes,
            triples_slot: Option<TriplesScreenSlot>,
            skip_scene_render: bool,
        }

        let vr_plan_opt = if self.vr_state.output_mode.is_active() {
            Some(build_vr_frame_plan(&self.vr_state, camera, width, height))
        } else {
            self.vr_quad_renderer.release_overlay_target();
            None
        };
        let triples_plan_opt = if vr_plan_opt.is_none() && self.triples_state.enabled {
            let plan = build_triples_frame_plan(&self.triples_state, camera, width, height);
            self.triples_state.frame_counter = self.triples_state.frame_counter.wrapping_add(1);
            Some(plan)
        } else {
            None
        };
        let triples_half_hz_active = triples_plan_opt.as_ref().is_some_and(|p| {
            p.views.len() > 1
                && match self.triples_state.config.half_hz_mode() {
                    rbr_formats::triples::TriplesHalfHzMode::Off => false,
                    rbr_formats::triples::TriplesHalfHzMode::On => true,
                    rbr_formats::triples::TriplesHalfHzMode::BtbOnly => {
                        self.triples_state.is_btb_stage
                    }
                }
        });
        if !triples_half_hz_active {
            self.triples_half_hz_cache.release();
        }
        let half_hz_primed = if triples_half_hz_active {
            self.triples_half_hz_cache.primed_for(width, height)
        } else {
            [false, false]
        };

        let mut active_views: Vec<ActiveMainView> = Vec::with_capacity(3);
        let ui_viewport_rect: Option<[u32; 4]>;
        if let Some(ref vr_plan) = vr_plan_opt {
            for (idx, v) in vr_plan.views.iter().enumerate().take(3) {
                active_views.push(ActiveMainView {
                    uniform_slot: idx,
                    viewport: v.viewport,
                    camera: v.camera,
                    view_proj: v.view_proj,
                    inv_view_proj: v.inv_view_proj,
                    frustum: v.frustum,
                    triples_slot: None,
                    skip_scene_render: false,
                });
            }
            ui_viewport_rect = None;
        } else if let Some(ref t_plan) = triples_plan_opt {
            for (idx, v) in t_plan.views.iter().enumerate().take(3) {
                let skip_scene_render = v.half_hz_deferred
                    && match v.slot {
                        TriplesScreenSlot::Left => half_hz_primed[0],
                        TriplesScreenSlot::Right => half_hz_primed[1],
                        TriplesScreenSlot::Center => false,
                    };
                active_views.push(ActiveMainView {
                    uniform_slot: idx,
                    viewport: v.viewport,
                    camera: v.camera,
                    view_proj: v.view_proj,
                    inv_view_proj: v.inv_view_proj,
                    frustum: v.frustum,
                    triples_slot: Some(v.slot),
                    skip_scene_render,
                });
            }
            ui_viewport_rect = Some(t_plan.center_ui_viewport);
        } else {
            let aspect = width as f32 / height.max(1) as f32;
            let vp_single = camera.view_projection(aspect);
            active_views.push(ActiveMainView {
                uniform_slot: 0,
                viewport: [0, 0, width, height],
                camera: *camera,
                view_proj: vp_single,
                inv_view_proj: vp_single.inverse(),
                frustum: FrustumPlanes::from_reversed_z_view_proj(vp_single),
                triples_slot: None,
                skip_scene_render: false,
            });
            ui_viewport_rect = None;
        }

        let vp = active_views[0].view_proj;
        let inv_vp = active_views[0].inv_view_proj;
        let v0_cam = active_views[0].camera;
        let v0_fwd = v0_cam.forward();

        let atmo = self.atmosphere;
        let sun_dir = atmo
            .sun_to_dir
            .normalize_or(glam::Vec3::new(0.55, 0.72, -0.42).normalize());
        // Ensure sun has reasonable elevation so shadows project cleanly onto roads & terrain.
        let shadow_sun_dir = if sun_dir.y < 0.25 {
            glam::Vec3::new(sun_dir.x, 0.45, sun_dir.z).normalize_or(glam::Vec3::Y)
        } else {
            sun_dir
        };

        // 0. Build 3 world-anchored, texel-snapped directional CSM shadow cascades (skip uniform
        //    uploads when shadows are disabled).
        let car_pos = self.models[1].w_axis.truncate();
        let has_car = self.models[1].w_axis.w > 0.5
            && (self.models[1] != glam::Mat4::IDENTITY || car_pos.length_squared() > 1e-4);
        let cam_fwd = camera.forward();
        let cam_fwd_flat = glam::Vec3::new(cam_fwd.x, 0.0, cam_fwd.z).normalize_or(glam::Vec3::Z);
        let base_focus = if has_car && car_pos.distance(camera.eye) < 110.0 {
            car_pos
        } else {
            camera.eye
        };
        let quality_cutoffs = self.render_quality_config.lod_cutoffs();
        let geom_near_sq = quality_cutoffs.geom_high_lod_m * quality_cutoffs.geom_high_lod_m;
        let geom_far_dist = (quality_cutoffs.geom_high_lod_m - 50.0).max(50.0);
        let geom_far_sq = geom_far_dist * geom_far_dist;
        let interactive_obj_sq =
            quality_cutoffs.interactive_obj_m * quality_cutoffs.interactive_obj_m;
        let objblock_primary_sq =
            quality_cutoffs.objblock_primary_m * quality_cutoffs.objblock_primary_m;
        let objblock_detail_sq =
            quality_cutoffs.objblock_detail_m * quality_cutoffs.objblock_detail_m;
        let skip_detail_objblocks = quality_cutoffs.skip_detail_objblocks;
        let shadows_active = self.shadows_enabled
            && self.render_quality_config.render_car_shadow
            && (self.shadow_mode == ShadowMode::FullCsm || atmo.car_shadow_alpha > 0.005);
        let shadow_cascade_count = if self.shadow_mode == ShadowMode::RetailClassic {
            1
        } else {
            SHADOW_CASCADE_COUNT
        };
        let mut cascade_vps = [glam::Mat4::IDENTITY; SHADOW_CASCADE_COUNT];
        let mut cascade_frustums = [FrustumPlanes::from_standard_ortho_view_proj(glam::Mat4::IDENTITY); SHADOW_CASCADE_COUNT];
        if shadows_active {
            for c in 0..shadow_cascade_count {
                let fwd_off = if c == 0 && !(has_car && car_pos.distance(camera.eye) < 110.0) {
                    10.0
                } else {
                    SHADOW_CASCADE_FWD_OFFSETS[c]
                };
                let focus = base_focus + cam_fwd_flat * fwd_off;
                let (depth_back, depth_front) = SHADOW_CASCADE_DEPTH_SPANS[c];
                cascade_vps[c] = compute_shadow_view_proj(
                    focus,
                    shadow_sun_dir,
                    SHADOW_CASCADE_HALF_EXTENTS[c],
                    depth_back,
                    depth_front,
                );
                cascade_frustums[c] = FrustumPlanes::from_standard_ortho_view_proj(cascade_vps[c]);
                let cascade_u = ShadowCascadeUniform {
                    light_view_proj: cascade_vps[c].to_cols_array_2d(),
                    meta: [c as u32, 0, 0, 0],
                };
                self.queue.write_buffer(
                    &self.shadow_cascade_buffers[c],
                    0,
                    bytemuck::bytes_of(&cascade_u),
                );
            }
        }

        let overlay_active = self.menu_state.is_some() || self.loading_state.is_some();
        let pacenote_editor_active = self
            .hud_state
            .as_ref()
            .is_some_and(|h| h.pacenote_editor.is_some());
        let hud_allows_virtual_mirror = self
            .hud_state
            .as_ref()
            .is_none_or(|h| h.hud_config.show_virtual_mirror);
        let virtual_mirror_drawn = self.virtual_mirror_visible
            && hud_allows_virtual_mirror
            && !overlay_active
            && !pacenote_editor_active;
        let render_mirror_rtt = self.mirror_enabled
            && (virtual_mirror_drawn || self.has_3d_mirror_mesh)
            && (self.car_is_dynamic || self.car_static_body_matrix != glam::Mat4::IDENTITY);
        let hl = self.compute_headlight_uniforms();
        let use_env_cube = self.render_quality_config.effective_cubic_env_maps()
            && self.scene_gpu.as_ref().is_some_and(|s| s.has_player_car);
        let sc = atmo.scattering;
        let ws = self.windscreen_params_override.unwrap_or_else(|| {
            WindscreenShaderParams::from_rbrhud_config(self.rbrhud_overlay_renderer.config())
        });
        // When `VrOutputMode::BonnetMirror` overrides the rendered view with the exterior bonnet
        // camera, force exterior car shell & driver visibility so Cockpit/Backseat mode does not
        // cull the hood/bonnet mesh (`VR-R2-M3`).
        let bonnet_mirror_ext = self.vr_state.output_mode == VrOutputMode::BonnetMirror
            && self.vr_state.bonnet_camera.is_some();
        let eff_cockpit_interior_mode = self.cockpit_interior_mode && !bonnet_mirror_ext;
        let eff_hide_driver_in_cockpit = self.hide_driver_in_cockpit && !bonnet_mirror_ext;
        let is_internal_cam = eff_cockpit_interior_mode || eff_hide_driver_in_cockpit;
        let mut frame_models = self.models.map(|m| m.to_cols_array_2d());
        frame_models[CAMERA_FOLLOW_SLOT as usize] =
            glam::Mat4::from_translation(v0_cam.eye).to_cols_array_2d();
        let frame_u = FrameUniform {
            view_proj: vp.to_cols_array_2d(),
            inv_view_proj: inv_vp.to_cols_array_2d(),
            cascade_view_proj: cascade_vps.map(|m| m.to_cols_array_2d()),
            cascade_splits: [
                SHADOW_CASCADE_HALF_EXTENTS[0],
                SHADOW_CASCADE_HALF_EXTENTS[1],
                SHADOW_CASCADE_HALF_EXTENTS[2],
                shadow_cascade_count as f32,
            ],
            eye_pos: v0_cam.eye.extend(1.0).to_array(),
            // `sun_dir.w = 1.0` enables software sRGB encoding on non-sRGB targets (`Audit C M9b`).
            sun_dir: sun_dir
                .extend(if self.color_format.has_srgb_suffix() {
                    0.0
                } else {
                    1.0
                })
                .to_array(),
            ambient_color: [
                atmo.ambient_color[0],
                atmo.ambient_color[1],
                atmo.ambient_color[2],
                atmo.car_ambient_scale,
            ],
            diffuse_color: [
                atmo.diffuse_color[0],
                atmo.diffuse_color[1],
                atmo.diffuse_color[2],
                atmo.car_diffuse_scale,
            ],
            fog_color: [
                atmo.fog_color[0],
                atmo.fog_color[1],
                atmo.fog_color[2],
                atmo.fog_start,
            ],
            fog_params: [
                atmo.fog_end,
                atmo.fog_density,
                atmo.overcast_factor,
                atmo.sun_intensity,
            ],
            sky_zenith: [atmo.sky_zenith[0], atmo.sky_zenith[1], atmo.sky_zenith[2], 1.0],
            sky_horizon: [
                atmo.sky_horizon[0],
                atmo.sky_horizon[1],
                atmo.sky_horizon[2],
                1.0,
            ],
            shadow_params: [
                if shadows_active { 1.0 } else { 0.0 },
                1.0 / SHADOW_MAP_SIZE as f32,
                atmo.car_shadow_alpha,
                0.042,
            ],
            weather_params: [
                atmo.wetness,
                atmo.specular_alpha,
                atmo.specular_glossiness,
                atmo.terrain_reflectance,
            ],
            headlight_pos_l: hl.pos_l,
            headlight_dir_l: hl.dir_l,
            headlight_pos_r: hl.pos_r,
            headlight_dir_r: hl.dir_r,
            headlight_color: hl.color,
            headlight_params: [
                hl.params[0],
                hl.params[1],
                hl.params[2],
                if render_mirror_rtt { 1.0 } else { 0.0 },
            ],
            car_wear_mud: self.car_wear_mud,
            car_window_cracks: self.car_window_cracks,
            env_params: if use_env_cube {
                [1.0, ENV_CUBE_MAX_MIP, 1.0, self.water_anim_time_s]
            } else {
                [0.0, 0.0, 0.0, self.water_anim_time_s]
            },
            models: frame_models,
            cam_fwd: [v0_fwd.x, v0_fwd.y, v0_fwd.z, atmo.scatter_mode as f32],
            scatter_sun_c41: [
                sc.sun_dir_c41[0],
                sc.sun_dir_c41[1],
                sc.sun_dir_c41[2],
                sc.extinction,
            ],
            scatter_sun_c55: sc.sun_trans_c55,
            scatter_terr_c56: [
                sc.terr_refl_c56[0],
                sc.terr_refl_c56[1],
                sc.terr_refl_c56[2],
                sc.inscattering,
            ],
            scatter_beta_dr_c59: [
                sc.beta_dr_c59[0],
                sc.beta_dr_c59[1],
                sc.beta_dr_c59[2],
                sc.skybox_scale,
            ],
            scatter_beta_dm_c60: [
                sc.beta_dm_c60[0],
                sc.beta_dm_c60[1],
                sc.beta_dm_c60[2],
                sc.cloud_scale,
            ],
            scatter_brm_c61: [
                sc.brm_c61[0],
                sc.brm_c61[1],
                sc.brm_c61[2],
                sc.superbowl_scale,
            ],
            scatter_hg_c63: [
                sc.hg_c63[0],
                sc.hg_c63[1],
                sc.hg_c63[2],
                sc.raw_skybox_saturation,
            ],
            retail_fog_color: [
                sc.raw_fog_rgb[0],
                sc.raw_fog_rgb[1],
                sc.raw_fog_rgb[2],
                sc.raw_fog_start,
            ],
            retail_fog_params: [
                sc.raw_fog_end,
                sc.superbowl_fog_start,
                sc.superbowl_fog_end,
                if sc.raw_use_fog { 1.0 } else { 0.0 },
            ],
            windscreen_params: [
                ws.opacity,
                ws.transparency_threshold,
                if ws.transparent_regions_only { 1.0 } else { 0.0 },
                if is_internal_cam { 1.0 } else { 0.0 },
            ],
            car_shadow_params: [
                condition_car_shadow_factor(
                    self.car_shadow_ring.shadow_factor(),
                    atmo.car_diffuse_scale,
                ),
                0.0,
                0.0,
                0.0,
            ],
        };
        self.queue
            .write_buffer(&self.frame_buffer, 0, bytemuck::bytes_of(&frame_u));
        for extra_v in active_views.iter().skip(1) {
            let mut v_u = frame_u;
            let v_fwd = extra_v.camera.forward();
            v_u.view_proj = extra_v.view_proj.to_cols_array_2d();
            v_u.inv_view_proj = extra_v.inv_view_proj.to_cols_array_2d();
            v_u.eye_pos = extra_v.camera.eye.extend(1.0).to_array();
            v_u.cam_fwd = [v_fwd.x, v_fwd.y, v_fwd.z, atmo.scatter_mode as f32];
            v_u.models[CAMERA_FOLLOW_SLOT as usize] =
                glam::Mat4::from_translation(extra_v.camera.eye).to_cols_array_2d();
            self.queue.write_buffer(
                &self.extra_frame_buffers[extra_v.uniform_slot - 1],
                0,
                bytemuck::bytes_of(&v_u),
            );
        }
        let fx_cam = if active_views.len() == 1 {
            &v0_cam
        } else {
            camera
        };
        let mut extra_view_fwds = [glam::Vec3::ZERO; 3];
        let mut extra_view_fwd_n = 0usize;
        if active_views.len() > 1 {
            for v in active_views.iter().take(3) {
                extra_view_fwds[extra_view_fwd_n] = v.camera.forward();
                extra_view_fwd_n += 1;
            }
        }
        self.effects_renderer.upload(
            &self.queue,
            fx_cam,
            &extra_view_fwds[..extra_view_fwd_n],
        );
        let flare_body = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };
        self.live_world_renderer.update_start_clock(
            &self.queue,
            self.start_clock_matrix,
            self.start_clock_state,
        );
        self.live_world_renderer.update_light_flares(
            &self.queue,
            fx_cam,
            flare_body,
            &self.car_light_flares,
            self.car_lights,
            self.car_light_damage,
            self.headlight_damage,
            atmo.wetness,
            self.car_drop_shadow_ground_grid.as_ref(),
            self.start_clock_matrix,
            self.start_clock_state,
        );
        let has_real_car_chassis = self.car_is_dynamic
            || self.car_static_body_matrix != glam::Mat4::IDENTITY
            || self
                .car_wheel_pivots
                .iter()
                .any(|p| p.length_squared() > 1e-4);
        if has_real_car_chassis {
            self.live_world_renderer.update_car_drop_shadow(
                &self.queue,
                flare_body,
                atmo.car_deep_shadow_alpha,
                self.car_drop_shadow_ground_grid.as_ref(),
                self.car_default_ground_y,
            );
        } else {
            self.live_world_renderer.update_car_drop_shadow(
                &self.queue,
                glam::Mat4::ZERO,
                0.0,
                None,
                0.0,
            );
        }

        let mirror_cam_info = if render_mirror_rtt {
            let mirror_cam = compute_rearview_camera(flare_body, self.car_interior_mirror_pos);
            let mirror_aspect = MIRROR_RTT_WIDTH as f32 / MIRROR_RTT_HEIGHT as f32;
            let mirror_vp = mirror_cam.view_projection(mirror_aspect);
            let mirror_frustum = FrustumPlanes::from_reversed_z_view_proj(mirror_vp);
            let mirror_fwd = mirror_cam.forward();
            let mut mirror_u = frame_u;
            mirror_u.view_proj = mirror_vp.to_cols_array_2d();
            mirror_u.inv_view_proj = mirror_vp.inverse().to_cols_array_2d();
            mirror_u.eye_pos = mirror_cam.eye.extend(1.0).to_array();
            mirror_u.env_params = [0.0, 0.0, 0.0, self.water_anim_time_s];
            mirror_u.cam_fwd = [
                mirror_fwd.x,
                mirror_fwd.y,
                mirror_fwd.z,
                atmo.scatter_mode as f32,
            ];
            mirror_u.models[CAMERA_FOLLOW_SLOT as usize] =
                glam::Mat4::from_translation(mirror_cam.eye).to_cols_array_2d();
            mirror_u.windscreen_params[3] = 0.0;
            self.queue.write_buffer(
                &self.mirror_renderer.frame_buffer,
                0,
                bytemuck::bytes_of(&mirror_u),
            );
            Some((mirror_cam.eye, mirror_frustum))
        } else {
            None
        };

        // Dynamic 128×128 HDR car environment cubemap scheduling & per-face uniform upload
        // (`HedgeHog3D.dll!0x10047c70..0x1006a2a0`): 6-face prime on load/teleport/weather change,
        // 1 face/frame round-robin otherwise (`0` while full-screen menu/loading overlay is active).
        let env_cube_probe_pos = {
            let probe_body = if self.models[1].w_axis.w > 0.5 {
                self.models[1]
            } else {
                flare_body
            };
            let p = probe_body.transform_point3(glam::Vec3::new(0.0, 0.95, 0.0));
            if p.is_finite() { p } else { camera.eye }
        };
        let env_cube_plan: [Option<(usize, FrustumPlanes)>; 6] = if use_env_cube {
            let faces = self.env_cubemap.plan_faces(
                env_cube_probe_pos,
                AtmosphereCubeKey::from_atmosphere(&atmo),
                overlay_active,
            );
            let mut out = [None; 6];
            for (slot_idx, face_opt) in faces.into_iter().enumerate() {
                if let Some(face) = face_opt {
                    let face_vp = compute_env_face_view_proj(env_cube_probe_pos, face);
                    let face_frustum = FrustumPlanes::from_reversed_z_view_proj(face_vp);
                    let face_fwd = ENV_CUBE_FACE_DIRS[face].0;
                    let mut face_u = frame_u;
                    face_u.view_proj = face_vp.to_cols_array_2d();
                    face_u.inv_view_proj = face_vp.inverse().to_cols_array_2d();
                    face_u.eye_pos = env_cube_probe_pos.extend(1.0).to_array();
                    // Env cubemap is linear `Rgba16Float` — never software sRGB-encode it.
                    face_u.sun_dir[3] = 0.0;
                    face_u.shadow_params[0] = 0.0;
                    face_u.env_params = [0.0, 0.0, 0.0, self.water_anim_time_s];
                    face_u.cam_fwd = [
                        face_fwd.x,
                        face_fwd.y,
                        face_fwd.z,
                        atmo.scatter_mode as f32,
                    ];
                    face_u.models[CAMERA_FOLLOW_SLOT as usize] =
                        glam::Mat4::from_translation(env_cube_probe_pos).to_cols_array_2d();
                    face_u.windscreen_params[3] = 0.0;
                    self.queue.write_buffer(
                        &self.env_cubemap.face_frame_buffers[face],
                        0,
                        bytemuck::bytes_of(&face_u),
                    );
                    out[slot_idx] = Some((face, face_frustum));
                }
            }
            out
        } else {
            [None; 6]
        };

        let Some(scene_gpu) = self.scene_gpu.as_ref() else {
            self.last_frame_stats = FrameRenderStats::default();
            return;
        };

        let mut stats = FrameRenderStats {
            total_draws: scene_gpu.total_logical_draws,
            unique_tex_sets: scene_gpu.unique_tex_sets,
            unique_draw_uniforms: scene_gpu.unique_draw_uniforms,
            ..FrameRenderStats::default()
        };

        // Pre-pass Model A chunked CPU culling for all instanced groups across Shadow (×3),
        // Mirror RTT, and Main passes packed into ONE persistent `instance_cpu_scratch` buffer
        // (`[0] = GpuInstance::IDENTITY`) + ONE `queue.write_buffer` before command encoding.
        let has_knocked = !self.knocked_props.is_empty();
        let has_knocked_deltas = !self.knocked_prop_deltas.is_empty();
        self.instance_cpu_scratch.clear();
        self.instance_cpu_scratch.push(GpuInstance::IDENTITY);
        self.instance_pass_slices.clear();
        if !scene_gpu.instanced_groups.is_empty() {
            self.instance_pass_slices
                .resize(scene_gpu.instanced_groups.len(), InstancedPassSlices::default());
            let frustum_culling = self.frustum_culling_enabled;
            let lod_culling = self.lod_culling_enabled;
            let resolve_inst = |inst: &GpuCulledInstance| -> Option<(GpuInstance, glam::Vec3, glam::Vec3, glam::Vec3, glam::Vec3)> {
                if let Some(pid) = inst.source_prop_id {
                    if let Some(&delta) = self.knocked_prop_deltas.get(&pid) {
                        let live_mat = delta * glam::Mat4::from_cols_array_2d(&inst.gpu.model);
                        let (bmin, bmax) = transform_aabb(delta, inst.bounds_min, inst.bounds_max);
                        let bctr = (bmin + bmax) * 0.5;
                        let bhalf = (bmax - bmin) * 0.5;
                        return Some((GpuInstance::from_mat4(live_mat), bctr, bhalf, bmin, bmax));
                    }
                    if has_knocked && self.knocked_props.contains(&pid) {
                        return None;
                    }
                }
                Some((
                    inst.gpu,
                    inst.bounds_center,
                    inst.bounds_half,
                    inst.bounds_min,
                    inst.bounds_max,
                ))
            };
            for (gi, g) in scene_gpu.instanced_groups.iter().enumerate() {
                let slices = &mut self.instance_pass_slices[gi];
                if shadows_active && self.shadow_mode == ShadowMode::FullCsm {
                    for (c, c_frustum) in cascade_frustums.iter().enumerate() {
                        let start = self.instance_cpu_scratch.len() as u32;
                        let skip_short_c2 = c == 2 && g.alpha_cutout;
                        for ch in &g.chunks {
                            if !ch.has_non_far {
                                continue;
                            }
                            let bypass_chunk_aabb = ch.has_breakable_prop && has_knocked_deltas;
                            if frustum_culling
                                && !bypass_chunk_aabb
                                && !c_frustum
                                    .intersects_aabb_center_extents(ch.bounds_center, ch.bounds_half)
                            {
                                continue;
                            }
                            let slice = &g.instances[ch.first_inst..ch.first_inst + ch.inst_count];
                            for inst in slice {
                                if inst.lod == LodClass::Far {
                                    continue;
                                }
                                let Some((gpu, bctr, bhalf, bmin, bmax)) = resolve_inst(inst) else {
                                    continue;
                                };
                                if lod_culling {
                                    if skip_short_c2
                                        && inst.max_draw_dist_sq > 0.0
                                        && inst.max_draw_dist_sq <= 225.0 * 225.0
                                    {
                                        continue;
                                    }
                                    if inst.min_draw_dist_sq > 0.0
                                        && aabb_distance_sq(camera.eye, bmin, bmax)
                                            < inst.min_draw_dist_sq
                                    {
                                        continue;
                                    }
                                }
                                if frustum_culling
                                    && !c_frustum.intersects_aabb_center_extents(bctr, bhalf)
                                {
                                    continue;
                                }
                                self.instance_cpu_scratch.push(gpu);
                            }
                        }
                        let end = self.instance_cpu_scratch.len() as u32;
                        if end == start {
                            stats.shadow_draws_culled += 1;
                        }
                        slices.shadow[c] = start..end;
                    }
                }

                if let Some((mirror_eye, mirror_frustum)) = mirror_cam_info {
                    let start = self.instance_cpu_scratch.len() as u32;
                    for ch in &g.chunks {
                        if !ch.has_non_far {
                            continue;
                        }
                        let bypass_chunk_aabb = ch.has_breakable_prop && has_knocked_deltas;
                        if !bypass_chunk_aabb {
                            if frustum_culling
                                && !mirror_frustum
                                    .intersects_aabb_center_extents(ch.bounds_center, ch.bounds_half)
                            {
                                continue;
                            }
                            let ch_d2 = aabb_distance_sq(mirror_eye, ch.bounds_min, ch.bounds_max);
                            if ch_d2 > 420.0 * 420.0 {
                                continue;
                            }
                            if lod_culling && ch.max_draw_dist_sq > 0.0 && ch_d2 > ch.max_draw_dist_sq {
                                continue;
                            }
                        }
                        let slice = &g.instances[ch.first_inst..ch.first_inst + ch.inst_count];
                        for inst in slice {
                            if inst.lod == LodClass::Far {
                                continue;
                            }
                            let Some((gpu, bctr, bhalf, bmin, bmax)) = resolve_inst(inst) else {
                                continue;
                            };
                            if frustum_culling
                                && !mirror_frustum.intersects_aabb_center_extents(bctr, bhalf)
                            {
                                continue;
                            }
                            let d2 = aabb_distance_sq(mirror_eye, bmin, bmax);
                            if d2 > 420.0 * 420.0 {
                                continue;
                            }
                            if lod_culling
                                && inst.min_draw_dist_sq > 0.0
                                && d2 < inst.min_draw_dist_sq
                            {
                                continue;
                            }
                            if lod_culling
                                && inst.max_draw_dist_sq > 0.0
                                && d2 > inst.max_draw_dist_sq
                            {
                                continue;
                            }
                            self.instance_cpu_scratch.push(gpu);
                        }
                    }
                    slices.mirror = start..(self.instance_cpu_scratch.len() as u32);
                }

                let env_dist_sq_cap = if g.alpha_cutout {
                    90.0 * 90.0
                } else {
                    220.0 * 220.0
                };
                if !self.high_quality_env_cubemap && g.alpha_cutout {
                    for &(face, _) in env_cube_plan.iter().flatten() {
                        let start = self.instance_cpu_scratch.len() as u32;
                        slices.env_cube[face] = start..start;
                    }
                } else {
                    for &(face, face_frustum) in env_cube_plan.iter().flatten() {
                        let start = self.instance_cpu_scratch.len() as u32;
                        for ch in &g.chunks {
                            if self.high_quality_env_cubemap {
                                if !ch.has_non_far {
                                    continue;
                                }
                            } else if !ch.has_non_near {
                                continue;
                            }
                            let bypass_chunk_aabb = ch.has_breakable_prop && has_knocked_deltas;
                            if !bypass_chunk_aabb {
                                if frustum_culling
                                    && !face_frustum.intersects_aabb_center_extents(
                                        ch.bounds_center,
                                        ch.bounds_half,
                                    )
                                {
                                    continue;
                                }
                                let ch_d2 = aabb_distance_sq(
                                    env_cube_probe_pos,
                                    ch.bounds_min,
                                    ch.bounds_max,
                                );
                                if ch_d2 > env_dist_sq_cap {
                                    continue;
                                }
                                if lod_culling
                                    && ch.max_draw_dist_sq > 0.0
                                    && ch_d2 > ch.max_draw_dist_sq
                                {
                                    continue;
                                }
                            }
                            let slice = &g.instances[ch.first_inst..ch.first_inst + ch.inst_count];
                            for inst in slice {
                                if self.high_quality_env_cubemap {
                                    if inst.lod == LodClass::Far {
                                        continue;
                                    }
                                } else if inst.lod == LodClass::Near {
                                    continue;
                                }
                                let Some((gpu, bctr, bhalf, bmin, bmax)) = resolve_inst(inst)
                                else {
                                    continue;
                                };
                                if frustum_culling
                                    && !face_frustum.intersects_aabb_center_extents(bctr, bhalf)
                                {
                                    continue;
                                }
                                let d2 = aabb_distance_sq(env_cube_probe_pos, bmin, bmax);
                                if d2 > env_dist_sq_cap {
                                    continue;
                                }
                                if lod_culling
                                    && inst.min_draw_dist_sq > 0.0
                                    && d2 < inst.min_draw_dist_sq
                                {
                                    continue;
                                }
                                if lod_culling
                                    && inst.max_draw_dist_sq > 0.0
                                    && d2 > inst.max_draw_dist_sq
                                {
                                    continue;
                                }
                                self.instance_cpu_scratch.push(gpu);
                            }
                        }
                        slices.env_cube[face] = start..(self.instance_cpu_scratch.len() as u32);
                    }
                }

                // Main camera pass cull (Pass-2 transparent fringe reuses this exact slice!).
                let start = self.instance_cpu_scratch.len() as u32;
                let mut culled_frustum = 0usize;
                let mut culled_lod = 0usize;
                let mut vis_min = glam::Vec3::splat(f32::INFINITY);
                let mut vis_max = glam::Vec3::splat(f32::NEG_INFINITY);
                for ch in &g.chunks {
                    let bypass_chunk_aabb = ch.has_breakable_prop && has_knocked_deltas;
                    if !bypass_chunk_aabb {
                        if frustum_culling
                            && !active_views.iter().any(|v| {
                                v.frustum
                                    .intersects_aabb_center_extents(ch.bounds_center, ch.bounds_half)
                            })
                        {
                            culled_frustum += ch.inst_count;
                            continue;
                        }
                        if (lod_culling && ch.max_draw_dist_sq > 0.0) || !ch.has_always_lod {
                            let ch_d2 = aabb_distance_sq(camera.eye, ch.bounds_min, ch.bounds_max);
                            if lod_culling && ch.max_draw_dist_sq > 0.0 && ch_d2 > ch.max_draw_dist_sq {
                                culled_lod += ch.inst_count;
                                continue;
                            }
                            if !ch.has_always_lod && ch.has_non_far && ch_d2 >= geom_near_sq {
                                // All Near instances in this chunk are >= geom_high_lod_m away; check if any Far exist.
                                let slice = &g.instances[ch.first_inst..ch.first_inst + ch.inst_count];
                                if slice.iter().all(|i| i.lod == LodClass::Near) {
                                    culled_lod += ch.inst_count;
                                    continue;
                                }
                            }
                        }
                    }
                    let slice = &g.instances[ch.first_inst..ch.first_inst + ch.inst_count];
                    for inst in slice {
                        let Some((gpu, bctr, bhalf, bmin, bmax)) = resolve_inst(inst) else {
                            continue;
                        };
                        if frustum_culling
                            && !active_views
                                .iter()
                                .any(|v| v.frustum.intersects_aabb_center_extents(bctr, bhalf))
                        {
                            culled_frustum += 1;
                            continue;
                        }
                        if lod_culling && skip_detail_objblocks && inst.lod == LodClass::ObjBlockDetail {
                            culled_lod += 1;
                            continue;
                        }
                        let need_aabb_d2 = (lod_culling
                            && (inst.max_draw_dist_sq > 0.0
                                || inst.min_draw_dist_sq > 0.0
                                || matches!(
                                    inst.lod,
                                    LodClass::InteractiveObject
                                        | LodClass::ObjBlockPrimary
                                        | LodClass::ObjBlockDetail
                                )))
                            || inst.lod == LodClass::Near;
                        if need_aabb_d2 {
                            let d2 = aabb_distance_sq(camera.eye, bmin, bmax);
                            if lod_culling
                                && inst.min_draw_dist_sq > 0.0
                                && d2 < inst.min_draw_dist_sq
                            {
                                culled_lod += 1;
                                continue;
                            }
                            if lod_culling
                                && inst.max_draw_dist_sq > 0.0
                                && d2 > inst.max_draw_dist_sq
                            {
                                culled_lod += 1;
                                continue;
                            }
                            if inst.lod == LodClass::Near && d2 >= geom_near_sq {
                                culled_lod += 1;
                                continue;
                            }
                            if lod_culling
                                && inst.lod == LodClass::InteractiveObject
                                && d2 >= interactive_obj_sq
                            {
                                culled_lod += 1;
                                continue;
                            }
                            if lod_culling
                                && inst.lod == LodClass::ObjBlockPrimary
                                && objblock_primary_sq > 0.0
                                && d2 >= objblock_primary_sq
                            {
                                culled_lod += 1;
                                continue;
                            }
                            if lod_culling
                                && inst.lod == LodClass::ObjBlockDetail
                                && d2 >= objblock_detail_sq
                            {
                                culled_lod += 1;
                                continue;
                            }
                        } else if inst.lod == LodClass::Far
                            && (bctr - camera.eye).length_squared() <= geom_far_sq
                        {
                            culled_lod += 1;
                            continue;
                        }
                        if g.has_transparent_pass {
                            vis_min = vis_min.min(bmin);
                            vis_max = vis_max.max(bmax);
                        }
                        self.instance_cpu_scratch.push(gpu);
                    }
                }
                let end = self.instance_cpu_scratch.len() as u32;
                stats.instances_culled += culled_frustum + culled_lod;
                if end == start {
                    let logical_n = 1 + usize::from(g.has_transparent_pass);
                    if culled_frustum >= culled_lod {
                        stats.main_draws_culled_frustum += logical_n;
                    } else {
                        stats.main_draws_culled_lod += logical_n;
                    }
                }
                slices.main = start..end;
                slices.main_vis_min = vis_min;
                slices.main_vis_max = vis_max;
            }

            if self.instance_cpu_scratch.len() > self.instance_gpu_capacity {
                let new_cap = self
                    .instance_cpu_scratch
                    .len()
                    .next_power_of_two()
                    .max(self.instance_gpu_capacity * 2);
                self.instance_gpu_buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("static_instance_vb"),
                    size: (new_cap * std::mem::size_of::<GpuInstance>()) as u64,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                self.instance_gpu_capacity = new_cap;
            }
            self.queue.write_buffer(
                &self.instance_gpu_buffer,
                0,
                bytemuck::cast_slice(&self.instance_cpu_scratch),
            );
        }

        let frustum_culling_enabled = self.frustum_culling_enabled;
        let lod_culling_enabled = self.lod_culling_enabled;
        let car_lights = self.car_lights;
        let car_light_damage = self.car_light_damage;
        let headlight_damage = self.headlight_damage;
        let night_dusk = atmo.night_dusk_factor;

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("rbr_frame_encoder"),
            });

        // Update live RSF `Plugins/RBRHUD/gauges/` offscreen RTs BEFORE the 3D scene pass so
        // cockpit cluster surfaces immediately sample fresh gauges this frame.
        self.rbrhud_gauge_renderer.render_frame(
            &self.device,
            &self.queue,
            &mut encoder,
            &self.rbrhud_telemetry,
            self.rbrhud_dt_s,
        );

        let active_cloud_draw: Option<&GpuDraw> = if scene_gpu.cloud_draws.is_empty() {
            None
        } else {
            let want = atmo.cloud_name_str();
            scene_gpu
                .cloud_draws
                .iter()
                .find(|(name, _)| !want.is_empty() && name.eq_ignore_ascii_case(want))
                .or_else(|| scene_gpu.cloud_draws.first())
                .map(|(_, d)| d)
        };

        // 0. Real-time directional sunlight shadow map depth passes (`2048×2048`):
        //    - `ShadowMode::RetailClassic`: cascade 0 car-only when `Car_Shadow_Alpha > 0.005`
        //      (eliminates double-shadowing of baked `.lbs` hills & overcast shadow pass overhead).
        //    - `ShadowMode::FullCsm`: full 3-cascade world + car CSM (BTB stages & CSM tests).
        if shadows_active {
            let retail_car_only = self.shadow_mode == ShadowMode::RetailClassic;
            let opaque_shadow_slice =
                scene_gpu.opaque_range.start..scene_gpu.cutout_solid_range.end;
            let inst_opaque_shadow_slice =
                scene_gpu.inst_opaque_range.start..scene_gpu.inst_cutout_solid_range.end;
            for (c, cascade_frustum) in cascade_frustums[..shadow_cascade_count].iter().enumerate() {
                let mut spass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_shadow_csm_pass"),
                    color_attachments: &[],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &self.shadow_cascade_views[c],
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                spass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                spass.set_vertex_buffer(1, self.instance_gpu_buffer.slice(..));
                spass.set_index_buffer(scene_gpu.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
                spass.set_bind_group(0, &self.shadow_cascade_bind_groups[c], &[]);
                stats.bind_group_switches += 1;
                stats.shadow_bind_group_switches += 1;

                // 0.1 Shadow opaque subpass (`opaque` + `cutout_solid` + instanced opaque/solid):
                // `fragment: None` reads 0 textures -> bind `white_tex_set_idx` ONCE & reuse shared
                // `static_shadow_uniform_offset` / `static_sway_shadow_uniform_offset` / `instanced_shadow_uniform_offset`!
                let mut opaque_pipe_bound = false;
                let mut cur_tex_set: Option<usize> = None;
                let mut cur_uniform_offset: Option<u32> = None;
                for d in &scene_gpu.draws[opaque_shadow_slice.clone()] {
                    if d.lod == LodClass::Far
                        || (6..=10).contains(&d.transform_slot)
                        || d.transform_slot == CAMERA_FOLLOW_SLOT
                        || d.car_view_scope == CarViewScope::InteriorOnly
                    {
                        continue;
                    }
                    if retail_car_only && !d.is_player_car && d.transform_slot == 0 {
                        continue;
                    }
                    if let Some(want_green) = d.start_clock_lamp
                        && (!self.start_clock_state.active
                            || self.start_clock_state.green_light != want_green)
                    {
                        continue;
                    }
                    if has_knocked
                        && let Some(pid) = d.source_prop_id
                        && self.knocked_props.contains(&pid)
                    {
                        continue;
                    }
                    if !is_draw_light_switch_visible(
                        car_lights,
                        car_light_damage,
                        headlight_damage,
                        night_dusk,
                        self.brake_disc_temps_k,
                        d,
                    ) {
                        continue;
                    }
                    if d.transform_slot >= DETACHABLE_PANEL_SLOT_BASE
                        && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                    {
                        continue;
                    }
                    if d.transform_slot == 0 {
                        if lod_culling_enabled
                            && d.min_draw_dist_sq > 0.0
                            && aabb_distance_sq(camera.eye, d.bounds_min, d.bounds_max)
                                < d.min_draw_dist_sq
                        {
                            stats.shadow_draws_culled += 1;
                            continue;
                        }
                        if frustum_culling_enabled
                            && !cascade_frustum
                                .intersects_aabb_center_extents(d.bounds_center, d.bounds_half)
                        {
                            stats.shadow_draws_culled += 1;
                            continue;
                        }
                    }
                    if !opaque_pipe_bound {
                        spass.set_pipeline(&self.shadow_opaque_pipeline);
                        stats.pipeline_switches += 1;
                        spass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[scene_gpu.white_tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.shadow_bind_group_switches += 1;
                        cur_tex_set = Some(scene_gpu.white_tex_set_idx);
                        opaque_pipe_bound = true;
                    }
                    let u_off = if d.transform_slot == 0 {
                        if d.is_foliage_sway {
                            scene_gpu.static_sway_shadow_uniform_offset
                        } else {
                            scene_gpu.static_shadow_uniform_offset
                        }
                    } else {
                        d.uniform_offset
                    };
                    if cur_uniform_offset != Some(u_off) {
                        spass.set_bind_group(2, &scene_gpu.draw_uniform_bind_group, &[u_off]);
                        stats.bind_group_switches += 1;
                        stats.shadow_bind_group_switches += 1;
                        cur_uniform_offset = Some(u_off);
                    }
                    spass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.shadow_cascade_draws[c] += 1;
                }
                if !retail_car_only {
                    for gi in inst_opaque_shadow_slice.clone() {
                        let range = self.instance_pass_slices[gi].shadow[c].clone();
                        if range.is_empty() {
                            continue;
                        }
                        if !opaque_pipe_bound {
                            spass.set_pipeline(&self.shadow_opaque_pipeline);
                            stats.pipeline_switches += 1;
                            spass.set_bind_group(
                                1,
                                &scene_gpu.tex_set_bind_groups[scene_gpu.white_tex_set_idx],
                                &[],
                            );
                            stats.bind_group_switches += 1;
                            stats.shadow_bind_group_switches += 1;
                            cur_tex_set = Some(scene_gpu.white_tex_set_idx);
                            opaque_pipe_bound = true;
                        }
                        let u_off = scene_gpu.instanced_shadow_uniform_offset;
                        if cur_uniform_offset != Some(u_off) {
                            spass.set_bind_group(2, &scene_gpu.draw_uniform_bind_group, &[u_off]);
                            stats.bind_group_switches += 1;
                            stats.shadow_bind_group_switches += 1;
                            cur_uniform_offset = Some(u_off);
                        }
                        let g = &scene_gpu.instanced_groups[gi];
                        spass.draw_indexed(
                            g.first_index..g.first_index + g.index_count,
                            g.vertex_offset,
                            range,
                        );
                        stats.shadow_cascade_draws[c] += 1;
                        stats.shadow_instanced_draws[c] += 1;
                    }
                }

                // 0.2 Shadow alpha-cutout subpass (`cutout_alpha` + `inst_cutout_alpha`):
                let mut cutout_pipe_bound = false;
                for d in &scene_gpu.draws[scene_gpu.cutout_alpha_range.clone()] {
                    if d.lod == LodClass::Far
                        || (6..=10).contains(&d.transform_slot)
                        || d.transform_slot == CAMERA_FOLLOW_SLOT
                        || d.car_view_scope == CarViewScope::InteriorOnly
                    {
                        continue;
                    }
                    if retail_car_only && !d.is_player_car && d.transform_slot == 0 {
                        continue;
                    }
                    if let Some(want_green) = d.start_clock_lamp
                        && (!self.start_clock_state.active
                            || self.start_clock_state.green_light != want_green)
                    {
                        continue;
                    }
                    if has_knocked
                        && let Some(pid) = d.source_prop_id
                        && self.knocked_props.contains(&pid)
                    {
                        continue;
                    }
                    if !is_draw_light_switch_visible(
                        car_lights,
                        car_light_damage,
                        headlight_damage,
                        night_dusk,
                        self.brake_disc_temps_k,
                        d,
                    ) {
                        continue;
                    }
                    if d.transform_slot >= DETACHABLE_PANEL_SLOT_BASE
                        && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                    {
                        continue;
                    }
                    if d.transform_slot == 0 {
                        if lod_culling_enabled {
                            if c == 2
                                && d.max_draw_dist_sq > 0.0
                                && d.max_draw_dist_sq <= 225.0 * 225.0
                            {
                                stats.shadow_draws_culled += 1;
                                continue;
                            }
                            if d.min_draw_dist_sq > 0.0
                                && aabb_distance_sq(camera.eye, d.bounds_min, d.bounds_max)
                                    < d.min_draw_dist_sq
                            {
                                stats.shadow_draws_culled += 1;
                                continue;
                            }
                        }
                        if frustum_culling_enabled
                            && !cascade_frustum
                                .intersects_aabb_center_extents(d.bounds_center, d.bounds_half)
                        {
                            stats.shadow_draws_culled += 1;
                            continue;
                        }
                    }
                    if !cutout_pipe_bound {
                        spass.set_pipeline(&self.shadow_cutout_pipeline);
                        stats.pipeline_switches += 1;
                        cutout_pipe_bound = true;
                    }
                    if cur_tex_set != Some(d.tex_set_idx) {
                        spass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.shadow_bind_group_switches += 1;
                        cur_tex_set = Some(d.tex_set_idx);
                    }
                    if cur_uniform_offset != Some(d.uniform_offset) {
                        spass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[d.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        stats.shadow_bind_group_switches += 1;
                        cur_uniform_offset = Some(d.uniform_offset);
                    }
                    spass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.shadow_cascade_draws[c] += 1;
                }
                if !retail_car_only {
                    for gi in scene_gpu.inst_cutout_alpha_range.clone() {
                        let range = self.instance_pass_slices[gi].shadow[c].clone();
                        if range.is_empty() {
                            continue;
                        }
                        let g = &scene_gpu.instanced_groups[gi];
                        if !cutout_pipe_bound {
                            spass.set_pipeline(&self.shadow_cutout_pipeline);
                            stats.pipeline_switches += 1;
                            cutout_pipe_bound = true;
                        }
                        if cur_tex_set != Some(g.tex_set_idx) {
                            spass.set_bind_group(
                                1,
                                &scene_gpu.tex_set_bind_groups[g.tex_set_idx],
                                &[],
                            );
                            stats.bind_group_switches += 1;
                            stats.shadow_bind_group_switches += 1;
                            cur_tex_set = Some(g.tex_set_idx);
                        }
                        if cur_uniform_offset != Some(g.uniform_offset) {
                            spass.set_bind_group(
                                2,
                                &scene_gpu.draw_uniform_bind_group,
                                &[g.uniform_offset],
                            );
                            stats.bind_group_switches += 1;
                            stats.shadow_bind_group_switches += 1;
                            cur_uniform_offset = Some(g.uniform_offset);
                        }
                        spass.draw_indexed(
                            g.first_index..g.first_index + g.index_count,
                            g.vertex_offset,
                            range,
                        );
                        stats.shadow_cascade_draws[c] += 1;
                        stats.shadow_instanced_draws[c] += 1;
                    }
                }
            }
        }

        // 0b. Offscreen Rearview Mirror RTT pass (`384 × 112`) feeding both 3D interior mirror
        // glass (`i_mirror_intglass`) and the top-center virtual interior mirror overlay.
        if let Some((mirror_eye, mirror_frustum)) = mirror_cam_info {
            let (m_sky_pipe, m_sb_solid_pipe, m_sb_cutout_pipe, m_opaque_pipe, m_ds_opaque_pipe, m_cutout_pipe) =
                match self.mirror_pipelines_1x.as_ref() {
                    Some((sky, _cloud, sb_s, sb_c, opq, ds_opq)) => {
                        (sky, sb_s, sb_c, opq, ds_opq, &self.mirror_cutout_pipeline_1x)
                    }
                    None => (
                        &self.sky_pipeline,
                        &self.superbowl_solid_pipeline,
                        &self.superbowl_cutout_pipeline,
                        &self.opaque_pipeline,
                        &self.double_sided_opaque_pipeline,
                        &self.mirror_cutout_pipeline_1x,
                    ),
                };
            let mut mpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("rbr_rearview_mirror_rtt_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.mirror_renderer.color_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.mirror_renderer.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(DEPTH_CLEAR),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            mpass.set_pipeline(m_sky_pipe);
            stats.pipeline_switches += 1;
            mpass.set_bind_group(0, &self.mirror_renderer.frame_bind_group, &[]);
            stats.bind_group_switches += 1;
            mpass.draw(0..3, 0..1);

            mpass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
            mpass.set_vertex_buffer(1, self.instance_gpu_buffer.slice(..));
            mpass.set_index_buffer(scene_gpu.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
            let mut m_tex: Option<usize> = None;
            let mut m_uniform: Option<u32> = None;

            let (m_depth_none_pipe, m_depth_ccw_pipe) = match &self.depth_only_pipelines_1x {
                Some((n, c)) => (n, c),
                None => (&self.depth_only_none_pipeline, &self.depth_only_ccw_pipeline),
            };
            let mirror_buckets: [(&wgpu::RenderPipeline, Range<usize>, Range<usize>); 7] = [
                (m_sb_solid_pipe, scene_gpu.sky_solid_range.clone(), 0..0),
                (m_sb_cutout_pipe, scene_gpu.sky_cutout_range.clone(), 0..0),
                (m_depth_none_pipe, scene_gpu.clip_planes_none_range.clone(), 0..0),
                (m_depth_ccw_pipe, scene_gpu.clip_planes_ccw_range.clone(), 0..0),
                (
                    m_opaque_pipe,
                    scene_gpu.opaque_range.clone(),
                    scene_gpu.inst_opaque_range.clone(),
                ),
                (
                    m_ds_opaque_pipe,
                    scene_gpu.cutout_solid_range.clone(),
                    scene_gpu.inst_cutout_solid_range.clone(),
                ),
                (
                    m_cutout_pipe,
                    scene_gpu.cutout_alpha_range.clone(),
                    scene_gpu.inst_cutout_alpha_range.clone(),
                ),
            ];
            for (pipe, draw_range, inst_range) in mirror_buckets {
                let mut pipe_bound = false;
                for d in &scene_gpu.draws[draw_range] {
                    if d.hidden
                        || d.lod == LodClass::Far
                        || d.crew_role.is_some()
                        || d.is_rearview_mirror
                        || d.is_player_car
                        || d.car_view_scope == CarViewScope::InteriorOnly
                        || (1..=5).contains(&d.transform_slot)
                        || d.transform_slot >= STEERING_WHEEL_SLOT
                    {
                        continue;
                    }
                    if let Some(want_green) = d.start_clock_lamp
                        && (!self.start_clock_state.active
                            || self.start_clock_state.green_light != want_green)
                    {
                        continue;
                    }
                    if has_knocked
                        && let Some(pid) = d.source_prop_id
                        && self.knocked_props.contains(&pid)
                    {
                        continue;
                    }
                    if d.transform_slot == 0 && d.layer != RenderLayer::Sky {
                        if frustum_culling_enabled
                            && !mirror_frustum
                                .intersects_aabb_center_extents(d.bounds_center, d.bounds_half)
                        {
                            continue;
                        }
                        let dist_sq = aabb_distance_sq(mirror_eye, d.bounds_min, d.bounds_max);
                        if dist_sq > 420.0 * 420.0 {
                            continue;
                        }
                        if lod_culling_enabled
                            && d.min_draw_dist_sq > 0.0
                            && dist_sq < d.min_draw_dist_sq
                        {
                            continue;
                        }
                        if lod_culling_enabled
                            && d.max_draw_dist_sq > 0.0
                            && dist_sq > d.max_draw_dist_sq
                        {
                            continue;
                        }
                    }
                    if !pipe_bound {
                        mpass.set_pipeline(pipe);
                        stats.pipeline_switches += 1;
                        pipe_bound = true;
                    }
                    if m_tex != Some(d.tex_set_idx) {
                        mpass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        m_tex = Some(d.tex_set_idx);
                    }
                    if m_uniform != Some(d.uniform_offset) {
                        mpass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[d.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        m_uniform = Some(d.uniform_offset);
                    }
                    mpass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.mirror_draws_submitted += 1;
                }
                for gi in inst_range {
                    let range = self.instance_pass_slices[gi].mirror.clone();
                    if range.is_empty() {
                        continue;
                    }
                    let g = &scene_gpu.instanced_groups[gi];
                    if !pipe_bound {
                        mpass.set_pipeline(pipe);
                        stats.pipeline_switches += 1;
                        pipe_bound = true;
                    }
                    if m_tex != Some(g.tex_set_idx) {
                        mpass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[g.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        m_tex = Some(g.tex_set_idx);
                    }
                    if m_uniform != Some(g.uniform_offset) {
                        mpass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[g.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        m_uniform = Some(g.uniform_offset);
                    }
                    mpass.draw_indexed(
                        g.first_index..g.first_index + g.index_count,
                        g.vertex_offset,
                        range,
                    );
                    stats.mirror_draws_submitted += 1;
                }
            }
        }

        // 0c. Dynamic time-sliced `128 × 128` LDR car environment cubemap RTT passes
        // (`HedgeHog3D.dll!0x10047c70..0x1006a2a0`) + 5-level 4-tap bilinear mip chain generation.
        if use_env_cube {
            let (e_sky_pipe, e_cloud_pipe, e_sb_solid_pipe, e_sb_cutout_pipe, e_opaque_pipe, e_ds_opaque_pipe, e_cutout_pipe) =
                match self.mirror_pipelines_1x.as_ref() {
                    Some((sky, cloud, sb_s, sb_c, opq, ds_opq)) => (
                        sky,
                        cloud,
                        sb_s,
                        sb_c,
                        opq,
                        ds_opq,
                        &self.mirror_cutout_pipeline_1x,
                    ),
                    None => (
                        &self.sky_pipeline,
                        &self.cloud_pipeline,
                        &self.superbowl_solid_pipeline,
                        &self.superbowl_cutout_pipeline,
                        &self.opaque_pipeline,
                        &self.double_sided_opaque_pipeline,
                        &self.mirror_cutout_pipeline_1x,
                    ),
                };
            for &(face, face_frustum) in env_cube_plan.iter().flatten() {
                {
                    let mut epass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("rbr_car_env_cubemap_face_pass"),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: &self.env_cubemap.face_mip_views[face][0],
                            depth_slice: None,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                store: wgpu::StoreOp::Store,
                            },
                        })],
                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                            view: &self.env_cubemap.depth_view,
                            depth_ops: Some(wgpu::Operations {
                                load: wgpu::LoadOp::Clear(DEPTH_CLEAR),
                                store: wgpu::StoreOp::Discard,
                            }),
                            stencil_ops: None,
                        }),
                        timestamp_writes: None,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                    epass.set_pipeline(e_sky_pipe);
                    epass.set_bind_group(0, &self.env_cubemap.face_frame_bind_groups[face], &[]);
                    epass.draw(0..3, 0..1);

                    epass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                    epass.set_vertex_buffer(1, self.instance_gpu_buffer.slice(..));
                    epass.set_index_buffer(
                        scene_gpu.index_buffer.slice(..),
                        wgpu::IndexFormat::Uint32,
                    );
                    let mut e_tex: Option<usize> = None;
                    let mut e_uniform: Option<u32> = None;

                    // Retail EnvCubemap (`0x10069cf0`/`0x1006a2b0`): `SkyBox -> Active Cloud -> SuperBowl -> Terrain`.
                    if let Some(cd) = active_cloud_draw {
                        epass.set_pipeline(e_cloud_pipe);
                        epass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[cd.tex_set_idx],
                            &[],
                        );
                        epass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[cd.uniform_offset],
                        );
                        epass.draw_indexed(
                            cd.first_index..cd.first_index + cd.index_count,
                            cd.vertex_offset,
                            0..1,
                        );
                        e_tex = Some(cd.tex_set_idx);
                        e_uniform = Some(cd.uniform_offset);
                        stats.env_cube_draws_submitted += 1;
                    }

                    let (e_depth_none_pipe, e_depth_ccw_pipe) = match &self.depth_only_pipelines_1x {
                        Some((n, c)) => (n, c),
                        None => (&self.depth_only_none_pipeline, &self.depth_only_ccw_pipeline),
                    };
                    let env_buckets: [(&wgpu::RenderPipeline, Range<usize>, Range<usize>, f32); 7] =
                        [
                            (
                                e_sb_solid_pipe,
                                scene_gpu.sky_solid_range.clone(),
                                0..0,
                                f32::INFINITY,
                            ),
                            (
                                e_sb_cutout_pipe,
                                scene_gpu.sky_cutout_range.clone(),
                                0..0,
                                f32::INFINITY,
                            ),
                            (
                                e_depth_none_pipe,
                                scene_gpu.clip_planes_none_range.clone(),
                                0..0,
                                f32::INFINITY,
                            ),
                            (
                                e_depth_ccw_pipe,
                                scene_gpu.clip_planes_ccw_range.clone(),
                                0..0,
                                f32::INFINITY,
                            ),
                            (
                                e_opaque_pipe,
                                scene_gpu.opaque_range.clone(),
                                scene_gpu.inst_opaque_range.clone(),
                                220.0 * 220.0,
                            ),
                            (
                                e_ds_opaque_pipe,
                                scene_gpu.cutout_solid_range.clone(),
                                scene_gpu.inst_cutout_solid_range.clone(),
                                220.0 * 220.0,
                            ),
                            (
                                e_cutout_pipe,
                                scene_gpu.cutout_alpha_range.clone(),
                                scene_gpu.inst_cutout_alpha_range.clone(),
                                90.0 * 90.0,
                            ),
                        ];
                    for (bucket_idx, (pipe, draw_range, inst_range, dist_sq_cap)) in
                        env_buckets.into_iter().enumerate()
                    {
                        // Vanilla `HedgeHog3D!0x10069f1b` (`highQualityCubicEnvironmentMaps=0`)
                        // skips the secondary detail/cutout object pass in env cubemaps.
                        if !self.high_quality_env_cubemap && bucket_idx == 6 {
                            continue;
                        }
                        let mut pipe_bound = false;
                        for d in &scene_gpu.draws[draw_range] {
                            let lod_skip = if self.high_quality_env_cubemap {
                                d.lod == LodClass::Far
                            } else {
                                d.lod == LodClass::Near
                            };
                            if d.hidden
                                || lod_skip
                                || d.crew_role.is_some()
                                || d.is_rearview_mirror
                                || d.is_player_car
                                || d.car_view_scope == CarViewScope::InteriorOnly
                                || (1..=10).contains(&d.transform_slot)
                                || d.transform_slot >= STEERING_WHEEL_SLOT
                            {
                                continue;
                            }
                            if let Some(want_green) = d.start_clock_lamp
                                && (!self.start_clock_state.active
                                    || self.start_clock_state.green_light != want_green)
                            {
                                continue;
                            }
                            if has_knocked
                                && let Some(pid) = d.source_prop_id
                                && self.knocked_props.contains(&pid)
                            {
                                continue;
                            }
                            if d.transform_slot == 0 && d.layer != RenderLayer::Sky {
                                if frustum_culling_enabled
                                    && !face_frustum.intersects_aabb_center_extents(
                                        d.bounds_center,
                                        d.bounds_half,
                                    )
                                {
                                    continue;
                                }
                                let dist_sq = aabb_distance_sq(
                                    env_cube_probe_pos,
                                    d.bounds_min,
                                    d.bounds_max,
                                );
                                if dist_sq > dist_sq_cap {
                                    continue;
                                }
                                if lod_culling_enabled
                                    && d.min_draw_dist_sq > 0.0
                                    && dist_sq < d.min_draw_dist_sq
                                {
                                    continue;
                                }
                                if lod_culling_enabled
                                    && d.max_draw_dist_sq > 0.0
                                    && dist_sq > d.max_draw_dist_sq
                                {
                                    continue;
                                }
                            }
                            if !pipe_bound {
                                epass.set_pipeline(pipe);
                                pipe_bound = true;
                            }
                            if e_tex != Some(d.tex_set_idx) {
                                epass.set_bind_group(
                                    1,
                                    &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                                    &[],
                                );
                                e_tex = Some(d.tex_set_idx);
                            }
                            if e_uniform != Some(d.uniform_offset) {
                                epass.set_bind_group(
                                    2,
                                    &scene_gpu.draw_uniform_bind_group,
                                    &[d.uniform_offset],
                                );
                                e_uniform = Some(d.uniform_offset);
                            }
                            epass.draw_indexed(
                                d.first_index..d.first_index + d.index_count,
                                d.vertex_offset,
                                0..1,
                            );
                            stats.env_cube_draws_submitted += 1;
                        }
                        for gi in inst_range {
                            let range = self.instance_pass_slices[gi].env_cube[face].clone();
                            if range.is_empty() {
                                continue;
                            }
                            let g = &scene_gpu.instanced_groups[gi];
                            if !pipe_bound {
                                epass.set_pipeline(pipe);
                                pipe_bound = true;
                            }
                            if e_tex != Some(g.tex_set_idx) {
                                epass.set_bind_group(
                                    1,
                                    &scene_gpu.tex_set_bind_groups[g.tex_set_idx],
                                    &[],
                                );
                                e_tex = Some(g.tex_set_idx);
                            }
                            if e_uniform != Some(g.uniform_offset) {
                                epass.set_bind_group(
                                    2,
                                    &scene_gpu.draw_uniform_bind_group,
                                    &[g.uniform_offset],
                                );
                                e_uniform = Some(g.uniform_offset);
                            }
                            epass.draw_indexed(
                                g.first_index..g.first_index + g.index_count,
                                g.vertex_offset,
                                range,
                            );
                            stats.env_cube_draws_submitted += 1;
                        }
                    }
                }
                self.env_cubemap.generate_mips(&mut encoder, face);
                stats.env_cube_faces_updated += 1;
            }
        }

        let pp_dt_s = if self.rbrhud_dt_s > 0.0 {
            self.rbrhud_dt_s
        } else {
            self.frame_dt_s
        };
        if !overlay_active {
            self.post_process_renderer.step(pp_dt_s);
        } else {
            self.post_process_renderer.invalidate_trail_history();
        }
        let pp_scene_active = !overlay_active && self.post_process_renderer.is_active();
        {
            let post_triples_dst = if pp_scene_active {
                self.post_process_renderer
                    .prepare_scene_target(&self.device, width, height)
                    .unwrap_or(target_view)
            } else {
                target_view
            };
            {
                let scene_target_view = if triples_half_hz_active {
                    self.triples_half_hz_cache
                        .prepare(&self.device, width, height)
                        .0
                } else {
                    post_triples_dst
                };
                {
                    let ft = self
                        .frame_targets
                        .as_ref()
                        .expect("frame targets ensured");
                    let (color_view, resolve_target, color_store) =
                        if let Some(ref msaa) = ft.msaa_view {
                            (msaa, Some(scene_target_view), wgpu::StoreOp::Discard)
                        } else {
                            (scene_target_view, None, wgpu::StoreOp::Store)
                        };
                    let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("rbr_main_pass"),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: color_view,
                            depth_slice: None,
                            resolve_target,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                store: color_store,
                            },
                        })],
                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                            view: &ft.depth_view,
                            depth_ops: Some(wgpu::Operations {
                                load: wgpu::LoadOp::Clear(DEPTH_CLEAR),
                                store: wgpu::StoreOp::Store,
                            }),
                            stencil_ops: None,
                        }),
                        timestamp_writes: None,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });

                    let multi_view = active_views.len() > 1;
                    for cur_view in &active_views {
                        let [vx, vy, vw, vh] = cur_view.viewport;
                        if cur_view.skip_scene_render || vw == 0 || vh == 0 {
                            continue;
                        }
                if multi_view || cur_view.viewport != [0, 0, width, height] {
                    pass.set_viewport(vx as f32, vy as f32, vw as f32, vh as f32, 0.0, 1.0);
                    pass.set_scissor_rect(vx, vy, vw, vh);
                }
                let camera = &cur_view.camera;
                let main_frustum = cur_view.frustum;
                let cur_frame_bg = if cur_view.uniform_slot == 0 {
                    &self.frame_bind_group
                } else {
                    &self.extra_frame_bind_groups[cur_view.uniform_slot - 1]
                };
                let cur_shadow_frame_bg = if cur_view.uniform_slot == 0 {
                    &self.shadow_frame_bind_group
                } else {
                    &self.extra_shadow_frame_bind_groups[cur_view.uniform_slot - 1]
                };

            // 1. Procedural sky gradient background (`sky_layout` group 0 == `geom_layout` group 0).
            pass.set_pipeline(&self.sky_pipeline);
            stats.pipeline_switches += 1;
            pass.set_bind_group(0, cur_frame_bg, &[]);
            stats.bind_group_switches += 1;
            stats.main_bind_group_switches += 1;
            pass.draw(0..3, 0..1);

            // 2. Scene geometry passes in strict HSR-optimal order:
            //    `opaque_pipeline` (`sky_solid..opaque` + `inst_opaque` + `dynamic_props`)
            // -> `double_sided_opaque_pipeline` (`cutout_solid` + `inst_cutout_solid` + `start_clock`)
            // -> `cutout_pipeline` (`sky_cutout..cutout_alpha` + `inst_cutout_alpha`)
            // -> `skidmarks` -> `transparent_pipeline` (sorted back-to-front) -> particles/flares.
            pass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
            pass.set_vertex_buffer(1, self.instance_gpu_buffer.slice(..));
            pass.set_index_buffer(scene_gpu.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
            let mut scene_vb_bound = true;
            let mut cur_tex_set: Option<usize> = None;
            let mut cur_uniform_offset: Option<u32> = None;
            let cockpit_interior =
                eff_cockpit_interior_mode && scene_gpu.has_interior_cockpit_draws;
            self.transparent_scratch.clear();

            // Helper closure for static main-pass visibility & frustum/LOD culling.
            let submit_static_main = |pass: &mut wgpu::RenderPass<'_>,
                                      stats: &mut FrameRenderStats,
                                      pipe: &wgpu::RenderPipeline,
                                      pipe_bound: &mut bool,
                                      scene_vb_bound: &mut bool,
                                      cur_tex_set: &mut Option<usize>,
                                      cur_uniform_offset: &mut Option<u32>,
                                      draw_range: Range<usize>| {
                for d in &scene_gpu.draws[draw_range] {
                    if let Some(want_green) = d.start_clock_lamp
                        && (!self.start_clock_state.active
                            || self.start_clock_state.green_light != want_green)
                    {
                        continue;
                    }
                    if has_knocked
                        && let Some(pid) = d.source_prop_id
                        && self.knocked_props.contains(&pid)
                    {
                        continue;
                    }
                    if eff_hide_driver_in_cockpit && d.crew_role == Some(CrewRole::Driver) {
                        continue;
                    }
                    if (cockpit_interior && d.car_view_scope == CarViewScope::ExteriorOnly)
                        || (!cockpit_interior && d.car_view_scope == CarViewScope::InteriorOnly)
                    {
                        continue;
                    }
                    if d.default_hidden_in_cockpit {
                        if !(eff_cockpit_interior_mode
                            && self.cockpit_visibility.shows_in_cockpit(d.cockpit_part))
                        {
                            continue;
                        }
                    } else if eff_cockpit_interior_mode
                        && self.cockpit_visibility.hides_in_cockpit(d.cockpit_part)
                    {
                        continue;
                    }
                    if !is_draw_light_switch_visible(
                        car_lights,
                        car_light_damage,
                        headlight_damage,
                        night_dusk,
                        self.brake_disc_temps_k,
                        d,
                    ) {
                        continue;
                    }
                    if d.transform_slot != 0
                        && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                    {
                        continue;
                    }
                    if d.transform_slot == 0 && d.layer != RenderLayer::Sky {
                        if frustum_culling_enabled
                            && !main_frustum
                                .intersects_aabb_center_extents(d.bounds_center, d.bounds_half)
                        {
                            stats.main_draws_culled_frustum += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && skip_detail_objblocks
                            && d.lod == LodClass::ObjBlockDetail
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        let need_aabb_d2 = (lod_culling_enabled
                            && (d.max_draw_dist_sq > 0.0
                                || d.min_draw_dist_sq > 0.0
                                || matches!(
                                    d.lod,
                                    LodClass::InteractiveObject
                                        | LodClass::ObjBlockPrimary
                                        | LodClass::ObjBlockDetail
                                )))
                            || d.lod == LodClass::Near;
                        if need_aabb_d2 {
                            let dist_sq = aabb_distance_sq(camera.eye, d.bounds_min, d.bounds_max);
                            if lod_culling_enabled
                                && d.min_draw_dist_sq > 0.0
                                && dist_sq < d.min_draw_dist_sq
                            {
                                stats.main_draws_culled_lod += 1;
                                continue;
                            }
                            if lod_culling_enabled
                                && d.max_draw_dist_sq > 0.0
                                && dist_sq > d.max_draw_dist_sq
                            {
                                stats.main_draws_culled_lod += 1;
                                continue;
                            }
                            if d.lod == LodClass::Near && dist_sq >= geom_near_sq {
                                stats.main_draws_culled_lod += 1;
                                continue;
                            }
                            if lod_culling_enabled
                                && d.lod == LodClass::InteractiveObject
                                && dist_sq >= interactive_obj_sq
                            {
                                stats.main_draws_culled_lod += 1;
                                continue;
                            }
                            if lod_culling_enabled
                                && d.lod == LodClass::ObjBlockPrimary
                                && objblock_primary_sq > 0.0
                                && dist_sq >= objblock_primary_sq
                            {
                                stats.main_draws_culled_lod += 1;
                                continue;
                            }
                            if lod_culling_enabled
                                && d.lod == LodClass::ObjBlockDetail
                                && dist_sq >= objblock_detail_sq
                            {
                                stats.main_draws_culled_lod += 1;
                                continue;
                            }
                        } else if d.lod == LodClass::Far
                            && (d.bounds_center - camera.eye).length_squared() <= geom_far_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                    }
                    if !*scene_vb_bound {
                        pass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                        pass.set_index_buffer(
                            scene_gpu.index_buffer.slice(..),
                            wgpu::IndexFormat::Uint32,
                        );
                        *scene_vb_bound = true;
                    }
                    if !*pipe_bound {
                        pass.set_pipeline(pipe);
                        stats.pipeline_switches += 1;
                        *pipe_bound = true;
                    }
                    if d.is_rearview_mirror && render_mirror_rtt {
                        pass.set_bind_group(1, &self.mirror_renderer.tex_set_bg, &[]);
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        *cur_tex_set = None;
                    } else if *cur_tex_set != Some(d.tex_set_idx) {
                        pass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        *cur_tex_set = Some(d.tex_set_idx);
                    }
                    if *cur_uniform_offset != Some(d.uniform_offset) {
                        pass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[d.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        *cur_uniform_offset = Some(d.uniform_offset);
                    }
                    pass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.main_draws_submitted += 1;
                    stats.main_tris_submitted += u64::from(d.index_count / 3);
                }
            };

            // 1a. Active retail camera-following cloud dome (`Maps/Clouds.lbs`, `CHH_KClouds`,
            //     `HedgeHog3D.dll!0x10029bf0`): drawn strictly between `SkyDome` and `SuperBowl`.
            if let Some(cd) = active_cloud_draw {
                pass.set_pipeline(&self.cloud_pipeline);
                stats.pipeline_switches += 1;
                pass.set_bind_group(1, &scene_gpu.tex_set_bind_groups[cd.tex_set_idx], &[]);
                pass.set_bind_group(
                    2,
                    &scene_gpu.draw_uniform_bind_group,
                    &[cd.uniform_offset],
                );
                stats.bind_group_switches += 2;
                stats.main_bind_group_switches += 2;
                cur_tex_set = Some(cd.tex_set_idx);
                cur_uniform_offset = Some(cd.uniform_offset);
                pass.draw_indexed(
                    cd.first_index..cd.first_index + cd.index_count,
                    cd.vertex_offset,
                    0..1,
                );
                stats.main_draws_submitted += 1;
                stats.main_tris_submitted += u64::from(cd.index_count / 3);
            }

            // 1b. Pre-terrain Superbowl sky dome (`HedgeHog3D.dll!0x1002f0c0`, `RR-6`):
            //     `depth_write = false`, `depth_compare = Always`, `cull_mode = None` so far-horizon
            //     superbowl backdrops always paint behind terrain and never occlude stage geometry.
            let mut sb_solid_bound = false;
            submit_static_main(
                &mut pass,
                &mut stats,
                &self.superbowl_solid_pipeline,
                &mut sb_solid_bound,
                &mut scene_vb_bound,
                &mut cur_tex_set,
                &mut cur_uniform_offset,
                scene_gpu.sky_solid_range.clone(),
            );
            let mut sb_cutout_bound = false;
            submit_static_main(
                &mut pass,
                &mut stats,
                &self.superbowl_cutout_pipeline,
                &mut sb_cutout_bound,
                &mut scene_vb_bound,
                &mut cur_tex_set,
                &mut cur_uniform_offset,
                scene_gpu.sky_cutout_range.clone(),
            );

            // 1b-ii. Classic `.lbs` `(1, 4)` `CHH_ClipPlanes` Z-only prepass
            //        (`HedgeHog3D.dll!0x10028ed0`): strictly after `SuperBowl` and before
            //        `Reflection`/`Terrain` (Pass 1 List B `D3DCULL_NONE`, Pass 2 List A `D3DCULL_CCW`).
            if !scene_gpu.clip_planes_none_range.is_empty() {
                let mut cp_none_bound = false;
                submit_static_main(
                    &mut pass,
                    &mut stats,
                    &self.depth_only_none_pipeline,
                    &mut cp_none_bound,
                    &mut scene_vb_bound,
                    &mut cur_tex_set,
                    &mut cur_uniform_offset,
                    scene_gpu.clip_planes_none_range.clone(),
                );
            }
            if !scene_gpu.clip_planes_ccw_range.is_empty() {
                let mut cp_ccw_bound = false;
                submit_static_main(
                    &mut pass,
                    &mut stats,
                    &self.depth_only_ccw_pipeline,
                    &mut cp_ccw_bound,
                    &mut scene_vb_bound,
                    &mut cur_tex_set,
                    &mut cur_uniform_offset,
                    scene_gpu.clip_planes_ccw_range.clone(),
                );
            }

            // 1c. Pre-terrain `.lbs` `(1, 7)` `CHH_KReflectionObject` lake/sky reflections
            //     (`HedgeHog3D.dll!0x1007566b -> 0x10030da0`, `0x10057bb5`, `Audit C R2`):
            //     drawn in exact `.lbs` authoring order (`WATERBOWL`/`REFLEXSKY` before
            //     `WATER_REFLECTION`/`REFLECTION`) with `ZWrite = false` and `SRCALPHA/INVSRCALPHA`
            //     so opaque terrain clips reflections to the lake cutout and `(1, 8)` `LbsWater`
            //     always blends cleanly on top in `2e`.
            if !scene_gpu.reflection_range.is_empty() {
                let mut refl_pipe_bound = false;
                submit_static_main(
                    &mut pass,
                    &mut stats,
                    &self.transparent_pipeline,
                    &mut refl_pipe_bound,
                    &mut scene_vb_bound,
                    &mut cur_tex_set,
                    &mut cur_uniform_offset,
                    scene_gpu.reflection_range.clone(),
                );
            }

            // 2a. `opaque_pipeline` (`opaque` + `inst_opaque` + `dynamic_props`)
            let mut opq_pipe_bound = false;
            submit_static_main(
                &mut pass,
                &mut stats,
                &self.opaque_pipeline,
                &mut opq_pipe_bound,
                &mut scene_vb_bound,
                &mut cur_tex_set,
                &mut cur_uniform_offset,
                scene_gpu.opaque_range.clone(),
            );
            for gi in scene_gpu.inst_opaque_range.clone() {
                let range = self.instance_pass_slices[gi].main.clone();
                if range.is_empty() {
                    continue;
                }
                let count = range.len();
                let g = &scene_gpu.instanced_groups[gi];
                if !opq_pipe_bound {
                    pass.set_pipeline(&self.opaque_pipeline);
                    stats.pipeline_switches += 1;
                    opq_pipe_bound = true;
                }
                if cur_tex_set != Some(g.tex_set_idx) {
                    pass.set_bind_group(1, &scene_gpu.tex_set_bind_groups[g.tex_set_idx], &[]);
                    stats.bind_group_switches += 1;
                    stats.main_bind_group_switches += 1;
                    cur_tex_set = Some(g.tex_set_idx);
                }
                if cur_uniform_offset != Some(g.uniform_offset) {
                    pass.set_bind_group(2, &scene_gpu.draw_uniform_bind_group, &[g.uniform_offset]);
                    stats.bind_group_switches += 1;
                    stats.main_bind_group_switches += 1;
                    cur_uniform_offset = Some(g.uniform_offset);
                }
                pass.draw_indexed(
                    g.first_index..g.first_index + g.index_count,
                    g.vertex_offset,
                    range,
                );
                stats.main_draws_submitted += 1;
                stats.instanced_draws_submitted += 1;
                stats.instances_submitted += count;
                stats.main_tris_submitted += u64::from(g.index_count / 3) * count as u64;
            }
            if self.live_world_renderer.draw_dynamic_props(
                &mut pass,
                &self.opaque_pipeline,
                !opq_pipe_bound,
                &scene_gpu.tex_set_bind_groups[scene_gpu.white_tex_set_idx],
            ) {
                if !opq_pipe_bound {
                    stats.pipeline_switches += 1;
                }
                stats.bind_group_switches += 2;
                stats.main_bind_group_switches += 2;
                scene_vb_bound = false;
                cur_tex_set = None;
                cur_uniform_offset = None;
            }

            // 2b. `double_sided_opaque_pipeline` (`cutout_solid` + `inst_cutout_solid` + `start_clock`)
            let mut ds_pipe_bound = false;
            submit_static_main(
                &mut pass,
                &mut stats,
                &self.double_sided_opaque_pipeline,
                &mut ds_pipe_bound,
                &mut scene_vb_bound,
                &mut cur_tex_set,
                &mut cur_uniform_offset,
                scene_gpu.cutout_solid_range.clone(),
            );
            for gi in scene_gpu.inst_cutout_solid_range.clone() {
                let range = self.instance_pass_slices[gi].main.clone();
                if range.is_empty() {
                    continue;
                }
                let count = range.len();
                let g = &scene_gpu.instanced_groups[gi];
                if !scene_vb_bound {
                    pass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                    pass.set_index_buffer(
                        scene_gpu.index_buffer.slice(..),
                        wgpu::IndexFormat::Uint32,
                    );
                    scene_vb_bound = true;
                }
                if !ds_pipe_bound {
                    pass.set_pipeline(&self.double_sided_opaque_pipeline);
                    stats.pipeline_switches += 1;
                    ds_pipe_bound = true;
                }
                if cur_tex_set != Some(g.tex_set_idx) {
                    pass.set_bind_group(1, &scene_gpu.tex_set_bind_groups[g.tex_set_idx], &[]);
                    stats.bind_group_switches += 1;
                    stats.main_bind_group_switches += 1;
                    cur_tex_set = Some(g.tex_set_idx);
                }
                if cur_uniform_offset != Some(g.uniform_offset) {
                    pass.set_bind_group(2, &scene_gpu.draw_uniform_bind_group, &[g.uniform_offset]);
                    stats.bind_group_switches += 1;
                    stats.main_bind_group_switches += 1;
                    cur_uniform_offset = Some(g.uniform_offset);
                }
                pass.draw_indexed(
                    g.first_index..g.first_index + g.index_count,
                    g.vertex_offset,
                    range,
                );
                stats.main_draws_submitted += 1;
                stats.instanced_draws_submitted += 1;
                stats.instances_submitted += count;
                stats.main_tris_submitted += u64::from(g.index_count / 3) * count as u64;
            }
            if self.live_world_renderer.draw_start_clock(
                &mut pass,
                &self.double_sided_opaque_pipeline,
                !ds_pipe_bound,
            ) {
                if !ds_pipe_bound {
                    stats.pipeline_switches += 1;
                }
                stats.bind_group_switches += 2;
                stats.main_bind_group_switches += 2;
                scene_vb_bound = false;
                cur_tex_set = None;
                cur_uniform_offset = None;
            }

            // 2c. Alpha-cutout depth prepass (`cutout_depth_pipeline`, `ColorWrites::empty()`,
            //     `Greater` + depth-write) followed by exact-depth color shading (`cutout_pipeline`,
            //     `Equal`, `depth_write = false`) so dense overlapping forest/bush cards only run
            //     full lighting & 3-cascade shadow PCF ONCE per visible frontmost pixel!
            self.cutout_vis_scratch.clear();
            for draw_idx in scene_gpu.cutout_alpha_range.clone() {
                let d = &scene_gpu.draws[draw_idx];
                if let Some(want_green) = d.start_clock_lamp
                    && (!self.start_clock_state.active
                        || self.start_clock_state.green_light != want_green)
                {
                    continue;
                }
                if has_knocked
                    && let Some(pid) = d.source_prop_id
                    && self.knocked_props.contains(&pid)
                {
                    continue;
                }
                if eff_hide_driver_in_cockpit && d.crew_role == Some(CrewRole::Driver) {
                    continue;
                }
                if (cockpit_interior && d.car_view_scope == CarViewScope::ExteriorOnly)
                    || (!cockpit_interior && d.car_view_scope == CarViewScope::InteriorOnly)
                {
                    continue;
                }
                if d.default_hidden_in_cockpit {
                    if !(eff_cockpit_interior_mode
                        && self.cockpit_visibility.shows_in_cockpit(d.cockpit_part))
                    {
                        continue;
                    }
                } else if eff_cockpit_interior_mode
                    && self.cockpit_visibility.hides_in_cockpit(d.cockpit_part)
                {
                    continue;
                }
                if !is_draw_light_switch_visible(
                    car_lights,
                    car_light_damage,
                    headlight_damage,
                    night_dusk,
                    self.brake_disc_temps_k,
                    d,
                ) {
                    continue;
                }
                if d.transform_slot != 0
                    && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                {
                    continue;
                }
                if d.transform_slot == 0 && d.layer != RenderLayer::Sky {
                    if frustum_culling_enabled
                        && !main_frustum
                            .intersects_aabb_center_extents(d.bounds_center, d.bounds_half)
                    {
                        stats.main_draws_culled_frustum += 1;
                        continue;
                    }
                    if lod_culling_enabled
                        && skip_detail_objblocks
                        && d.lod == LodClass::ObjBlockDetail
                    {
                        stats.main_draws_culled_lod += 1;
                        continue;
                    }
                    let need_aabb_d2 = (lod_culling_enabled
                        && (d.max_draw_dist_sq > 0.0
                            || d.min_draw_dist_sq > 0.0
                            || matches!(
                                d.lod,
                                LodClass::InteractiveObject
                                    | LodClass::ObjBlockPrimary
                                    | LodClass::ObjBlockDetail
                            )))
                        || d.lod == LodClass::Near;
                    if need_aabb_d2 {
                        let dist_sq = aabb_distance_sq(camera.eye, d.bounds_min, d.bounds_max);
                        if lod_culling_enabled
                            && d.min_draw_dist_sq > 0.0
                            && dist_sq < d.min_draw_dist_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.max_draw_dist_sq > 0.0
                            && dist_sq > d.max_draw_dist_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if d.lod == LodClass::Near && dist_sq >= geom_near_sq {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.lod == LodClass::InteractiveObject
                            && dist_sq >= interactive_obj_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.lod == LodClass::ObjBlockPrimary
                            && objblock_primary_sq > 0.0
                            && dist_sq >= objblock_primary_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.lod == LodClass::ObjBlockDetail
                            && dist_sq >= objblock_detail_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                    } else if d.lod == LodClass::Far
                        && (d.bounds_center - camera.eye).length_squared() <= geom_far_sq
                    {
                        stats.main_draws_culled_lod += 1;
                        continue;
                    }
                }
                self.cutout_vis_scratch.push(draw_idx);
            }

            let has_inst_cutout = scene_gpu
                .inst_cutout_alpha_range
                .clone()
                .any(|gi| !self.instance_pass_slices[gi].main.is_empty());
            if !self.cutout_vis_scratch.is_empty() || has_inst_cutout {
                if !scene_vb_bound {
                    pass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                    pass.set_index_buffer(
                        scene_gpu.index_buffer.slice(..),
                        wgpu::IndexFormat::Uint32,
                    );
                    scene_vb_bound = true;
                }
                // 2c-i. Depth-only alpha-cutout prepass (`tex0` + `discard`, zero color writes).
                pass.set_pipeline(&self.cutout_depth_pipeline);
                stats.pipeline_switches += 1;
                for &draw_idx in &self.cutout_vis_scratch {
                    let d = &scene_gpu.draws[draw_idx];
                    if cur_tex_set != Some(d.tex_set_idx) {
                        pass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_tex_set = Some(d.tex_set_idx);
                    }
                    if cur_uniform_offset != Some(d.uniform_offset) {
                        pass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[d.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_uniform_offset = Some(d.uniform_offset);
                    }
                    pass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                }
                for gi in scene_gpu.inst_cutout_alpha_range.clone() {
                    let range = self.instance_pass_slices[gi].main.clone();
                    if range.is_empty() {
                        continue;
                    }
                    let g = &scene_gpu.instanced_groups[gi];
                    if cur_tex_set != Some(g.tex_set_idx) {
                        pass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[g.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_tex_set = Some(g.tex_set_idx);
                    }
                    if cur_uniform_offset != Some(g.uniform_offset) {
                        pass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[g.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_uniform_offset = Some(g.uniform_offset);
                    }
                    pass.draw_indexed(
                        g.first_index..g.first_index + g.index_count,
                        g.vertex_offset,
                        range,
                    );
                }

                // 2c-ii. Exact-depth (`Equal`, `depth_write = false`) color shading pass.
                pass.set_pipeline(&self.cutout_pipeline);
                stats.pipeline_switches += 1;
                for &draw_idx in &self.cutout_vis_scratch {
                    let d = &scene_gpu.draws[draw_idx];
                    if d.is_rearview_mirror && render_mirror_rtt {
                        pass.set_bind_group(1, &self.mirror_renderer.tex_set_bg, &[]);
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_tex_set = None;
                    } else if cur_tex_set != Some(d.tex_set_idx) {
                        pass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_tex_set = Some(d.tex_set_idx);
                    }
                    if cur_uniform_offset != Some(d.uniform_offset) {
                        pass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[d.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_uniform_offset = Some(d.uniform_offset);
                    }
                    pass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.main_draws_submitted += 1;
                    stats.main_tris_submitted += u64::from(d.index_count / 3);
                }
                for gi in scene_gpu.inst_cutout_alpha_range.clone() {
                    let slice_info = &self.instance_pass_slices[gi];
                    let range = slice_info.main.clone();
                    if range.is_empty() {
                        continue;
                    }
                    let count = range.len();
                    let g = &scene_gpu.instanced_groups[gi];
                    if cur_tex_set != Some(g.tex_set_idx) {
                        pass.set_bind_group(
                            1,
                            &scene_gpu.tex_set_bind_groups[g.tex_set_idx],
                            &[],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_tex_set = Some(g.tex_set_idx);
                    }
                    if cur_uniform_offset != Some(g.uniform_offset) {
                        pass.set_bind_group(
                            2,
                            &scene_gpu.draw_uniform_bind_group,
                            &[g.uniform_offset],
                        );
                        stats.bind_group_switches += 1;
                        stats.main_bind_group_switches += 1;
                        cur_uniform_offset = Some(g.uniform_offset);
                    }
                    pass.draw_indexed(
                        g.first_index..g.first_index + g.index_count,
                        g.vertex_offset,
                        range.clone(),
                    );
                    stats.main_draws_submitted += 1;
                    stats.instanced_draws_submitted += 1;
                    stats.instances_submitted += count;
                    stats.main_tris_submitted += u64::from(g.index_count / 3) * count as u64;

                    if g.has_transparent_pass && g.transparent_uniform_offset.is_some() {
                        let vis_center = (slice_info.main_vis_min + slice_info.main_vis_max) * 0.5;
                        let d2 = (vis_center - camera.eye).length_squared();
                        self.transparent_scratch.push((
                            TransparentItem::Instanced {
                                group_idx: gi,
                                range,
                            },
                            if d2.is_finite() { d2 } else { 0.0 },
                        ));
                    }
                }
            }

            // 2d. Road skidmarks & retail under-car drop shadow (`Textures/car_dpshad2.tga`,
            //     `RBR!0x00601a60`, `0x00603fe0`, `0x00605670`), rendered before `Transparent` so glass blends over them.
            let mut need_geom_frame_bg = false;
            if self
                .effects_renderer
                .draw_skidmarks(&mut pass, cur_shadow_frame_bg)
            {
                scene_vb_bound = false;
                cur_tex_set = None;
                cur_uniform_offset = None;
                need_geom_frame_bg = true;
            }
            if self
                .live_world_renderer
                .draw_car_drop_shadow(&mut pass, cur_shadow_frame_bg)
            {
                stats.pipeline_switches += 1;
                stats.bind_group_switches += 2;
                stats.main_bind_group_switches += 2;
                scene_vb_bound = false;
                cur_tex_set = None;
                cur_uniform_offset = None;
                need_geom_frame_bg = true;
            }

            // 2d-ii. Opacity-mapped `CarPlastic` (`ZWrite=TRUE, AlphaBlend, Cull=NONE`; `RR-12`).
            if !scene_gpu.car_plastic_range.is_empty() {
                if need_geom_frame_bg {
                    pass.set_bind_group(0, cur_frame_bg, &[]);
                    stats.bind_group_switches += 1;
                    stats.main_bind_group_switches += 1;
                    need_geom_frame_bg = false;
                }
                let mut cp_pipe_bound = false;
                submit_static_main(
                    &mut pass,
                    &mut stats,
                    &self.car_plastic_blend_pipeline,
                    &mut cp_pipe_bound,
                    &mut scene_vb_bound,
                    &mut cur_tex_set,
                    &mut cur_uniform_offset,
                    scene_gpu.car_plastic_range.clone(),
                );
            }

            // 2e. Back-to-front sorted `RenderLayer::Transparent` draws (car windows, ghost, decals,
            //     and BTB instanced Pass-2 soft-alpha foliage fringes).
            for draw_idx in scene_gpu.transparent_range.clone() {
                let d = &scene_gpu.draws[draw_idx];
                if let Some(want_green) = d.start_clock_lamp
                    && (!self.start_clock_state.active
                        || self.start_clock_state.green_light != want_green)
                {
                    continue;
                }
                if has_knocked
                    && let Some(pid) = d.source_prop_id
                    && self.knocked_props.contains(&pid)
                {
                    continue;
                }
                if eff_hide_driver_in_cockpit && d.crew_role == Some(CrewRole::Driver) {
                    continue;
                }
                if (cockpit_interior && d.car_view_scope == CarViewScope::ExteriorOnly)
                    || (!cockpit_interior && d.car_view_scope == CarViewScope::InteriorOnly)
                {
                    continue;
                }
                if d.default_hidden_in_cockpit {
                    if !(eff_cockpit_interior_mode
                        && self.cockpit_visibility.shows_in_cockpit(d.cockpit_part))
                    {
                        continue;
                    }
                } else if eff_cockpit_interior_mode
                    && self.cockpit_visibility.hides_in_cockpit(d.cockpit_part)
                {
                    continue;
                }
                if !is_draw_light_switch_visible(
                    car_lights,
                    car_light_damage,
                    headlight_damage,
                    night_dusk,
                    self.brake_disc_temps_k,
                    d,
                ) {
                    continue;
                }
                if d.transform_slot != 0
                    && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                {
                    continue;
                }
                if d.transform_slot == 0 {
                    if frustum_culling_enabled
                        && !main_frustum
                            .intersects_aabb_center_extents(d.bounds_center, d.bounds_half)
                    {
                        stats.main_draws_culled_frustum += 1;
                        continue;
                    }
                    if lod_culling_enabled
                        && skip_detail_objblocks
                        && d.lod == LodClass::ObjBlockDetail
                    {
                        stats.main_draws_culled_lod += 1;
                        continue;
                    }
                    let need_aabb_d2 = (lod_culling_enabled
                        && (d.max_draw_dist_sq > 0.0
                            || d.min_draw_dist_sq > 0.0
                            || matches!(
                                d.lod,
                                LodClass::InteractiveObject
                                    | LodClass::ObjBlockPrimary
                                    | LodClass::ObjBlockDetail
                            )))
                        || d.lod == LodClass::Near;
                    if need_aabb_d2 {
                        let dist_sq = aabb_distance_sq(camera.eye, d.bounds_min, d.bounds_max);
                        if lod_culling_enabled
                            && d.min_draw_dist_sq > 0.0
                            && dist_sq < d.min_draw_dist_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.max_draw_dist_sq > 0.0
                            && dist_sq > d.max_draw_dist_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if d.lod == LodClass::Near && dist_sq >= geom_near_sq {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.lod == LodClass::InteractiveObject
                            && dist_sq >= interactive_obj_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.lod == LodClass::ObjBlockPrimary
                            && objblock_primary_sq > 0.0
                            && dist_sq >= objblock_primary_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                        if lod_culling_enabled
                            && d.lod == LodClass::ObjBlockDetail
                            && dist_sq >= objblock_detail_sq
                        {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                    } else if d.lod == LodClass::Far
                        && (d.bounds_center - camera.eye).length_squared() <= geom_far_sq
                    {
                        stats.main_draws_culled_lod += 1;
                        continue;
                    }
                }
                let world_c = if d.transform_slot == 0 {
                    d.bounds_center
                } else {
                    self.models[d.transform_slot as usize].transform_point3(d.bounds_center)
                };
                let d2 = (world_c - camera.eye).length_squared();
                self.transparent_scratch.push((
                    TransparentItem::Surface(draw_idx),
                    if d2.is_finite() { d2 } else { 0.0 },
                ));
            }
            if !self.transparent_scratch.is_empty() {
                let item_cull = |it: &TransparentItem| match it {
                    TransparentItem::Surface(idx) => scene_gpu.draws[*idx].cull_backface,
                    TransparentItem::Instanced { .. } => false,
                };
                self.transparent_scratch.sort_by(|a, b| {
                    b.1.total_cmp(&a.1)
                        .then_with(|| item_cull(&a.0).cmp(&item_cull(&b.0)))
                });
                let mut cur_cull_backface: Option<bool> = None;
                let mut bound_frame_bg = !need_geom_frame_bg;
                for (item, _) in &self.transparent_scratch {
                    match item {
                        TransparentItem::Surface(draw_idx) => {
                            let d = &scene_gpu.draws[*draw_idx];
                            if cur_cull_backface != Some(d.cull_backface) {
                                pass.set_pipeline(if d.cull_backface {
                                    &self.car_transparent_pipeline
                                } else {
                                    &self.transparent_pipeline
                                });
                                stats.pipeline_switches += 1;
                                cur_cull_backface = Some(d.cull_backface);
                                if !bound_frame_bg {
                                    pass.set_bind_group(0, cur_frame_bg, &[]);
                                    stats.bind_group_switches += 1;
                                    stats.main_bind_group_switches += 1;
                                    bound_frame_bg = true;
                                }
                                if !scene_vb_bound {
                                    pass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                                    pass.set_index_buffer(
                                        scene_gpu.index_buffer.slice(..),
                                        wgpu::IndexFormat::Uint32,
                                    );
                                    scene_vb_bound = true;
                                }
                            }
                            if d.is_rearview_mirror && render_mirror_rtt {
                                pass.set_bind_group(1, &self.mirror_renderer.tex_set_bg, &[]);
                                stats.bind_group_switches += 1;
                                stats.main_bind_group_switches += 1;
                                cur_tex_set = None;
                            } else if cur_tex_set != Some(d.tex_set_idx) {
                                pass.set_bind_group(
                                    1,
                                    &scene_gpu.tex_set_bind_groups[d.tex_set_idx],
                                    &[],
                                );
                                stats.bind_group_switches += 1;
                                stats.main_bind_group_switches += 1;
                                cur_tex_set = Some(d.tex_set_idx);
                            }
                            if cur_uniform_offset != Some(d.uniform_offset) {
                                pass.set_bind_group(
                                    2,
                                    &scene_gpu.draw_uniform_bind_group,
                                    &[d.uniform_offset],
                                );
                                stats.bind_group_switches += 1;
                                stats.main_bind_group_switches += 1;
                                cur_uniform_offset = Some(d.uniform_offset);
                            }
                            pass.draw_indexed(
                                d.first_index..d.first_index + d.index_count,
                                d.vertex_offset,
                                0..1,
                            );
                            stats.main_draws_submitted += 1;
                            stats.main_tris_submitted += u64::from(d.index_count / 3);
                        }
                        TransparentItem::Instanced { group_idx, range } => {
                            let g = &scene_gpu.instanced_groups[*group_idx];
                            let Some(u_off) = g.transparent_uniform_offset else {
                                continue;
                            };
                            if cur_cull_backface != Some(false) {
                                pass.set_pipeline(&self.transparent_pipeline);
                                stats.pipeline_switches += 1;
                                cur_cull_backface = Some(false);
                                if !bound_frame_bg {
                                    pass.set_bind_group(0, cur_frame_bg, &[]);
                                    stats.bind_group_switches += 1;
                                    stats.main_bind_group_switches += 1;
                                    bound_frame_bg = true;
                                }
                                if !scene_vb_bound {
                                    pass.set_vertex_buffer(0, scene_gpu.vertex_buffer.slice(..));
                                    pass.set_index_buffer(
                                        scene_gpu.index_buffer.slice(..),
                                        wgpu::IndexFormat::Uint32,
                                    );
                                    scene_vb_bound = true;
                                }
                            }
                            if cur_tex_set != Some(g.tex_set_idx) {
                                pass.set_bind_group(
                                    1,
                                    &scene_gpu.tex_set_bind_groups[g.tex_set_idx],
                                    &[],
                                );
                                stats.bind_group_switches += 1;
                                stats.main_bind_group_switches += 1;
                                cur_tex_set = Some(g.tex_set_idx);
                            }
                            if cur_uniform_offset != Some(u_off) {
                                pass.set_bind_group(
                                    2,
                                    &scene_gpu.draw_uniform_bind_group,
                                    &[u_off],
                                );
                                stats.bind_group_switches += 1;
                                stats.main_bind_group_switches += 1;
                                cur_uniform_offset = Some(u_off);
                            }
                            let count = range.len();
                            pass.draw_indexed(
                                g.first_index..g.first_index + g.index_count,
                                g.vertex_offset,
                                range.clone(),
                            );
                            stats.main_draws_submitted += 1;
                            stats.instanced_draws_submitted += 1;
                            stats.instances_submitted += count;
                            stats.main_tris_submitted +=
                                u64::from(g.index_count / 3) * count as u64;
                        }
                    }
                }
                if bound_frame_bg {
                    need_geom_frame_bg = false;
                }
            }

            // 2e-bis. 3D in-world floating pacenote billboards (`RBR!0x00576680`, `0x00574440`):
            // reuses `&self.transparent_pipeline` (0 new GPU pipelines, reverse-Z depth-tested).
            if !overlay_active
                && (self.pacenote_3d_plate_indices > 0 || self.pacenote_3d_icon_indices > 0)
            {
                pass.set_pipeline(&self.transparent_pipeline);
                stats.pipeline_switches += 1;
                pass.set_bind_group(0, cur_frame_bg, &[]);
                pass.set_bind_group(2, &self.pacenote_3d_draw_bg, &[0]);
                pass.set_vertex_buffer(0, self.pacenote_3d_vb.slice(..));
                pass.set_index_buffer(self.pacenote_3d_ib.slice(..), wgpu::IndexFormat::Uint32);
                if self.pacenote_3d_plate_indices > 0 {
                    pass.set_bind_group(1, &self.pacenote_3d_plate_tex_bg, &[]);
                    pass.draw_indexed(0..self.pacenote_3d_plate_indices, 0, 0..1);
                    stats.main_draws_submitted += 1;
                }
                if self.pacenote_3d_icon_indices > 0 {
                    let icon_v_off = (PacenoteBillboardManager::MAX_BILLBOARDS * 4) as i32;
                    pass.set_bind_group(1, &self.pacenote_3d_icon_tex_bg, &[]);
                    pass.draw_indexed(0..self.pacenote_3d_icon_indices, icon_v_off, 0..1);
                    stats.main_draws_submitted += 1;
                }
                scene_vb_bound = false;
                need_geom_frame_bg = false;
            }

            // 2f. `.sgc` `pc_e_premove` (`NHedgehog::COcclusionGeometry`, `HedgeHog3D.dll!0x10074ad0`)
            //     Z-only cabin shell drawn right after transparent car glass and before 3D world
            //     particles, strictly gated to exterior car-visible cameras (`!cockpit && !bumper`).
            if !scene_gpu.particle_occlusion_range.is_empty()
                && !eff_cockpit_interior_mode
                && !self.bumper_camera_mode
                && (!self.car_is_dynamic || self.models[1] != glam::Mat4::ZERO)
            {
                if need_geom_frame_bg {
                    pass.set_bind_group(0, cur_frame_bg, &[]);
                    stats.bind_group_switches += 1;
                    stats.main_bind_group_switches += 1;
                }
                let mut po_pipe_bound = false;
                submit_static_main(
                    &mut pass,
                    &mut stats,
                    &self.depth_only_none_pipeline,
                    &mut po_pipe_bound,
                    &mut scene_vb_bound,
                    &mut cur_tex_set,
                    &mut cur_uniform_offset,
                    scene_gpu.particle_occlusion_range.clone(),
                );
            }

            // 3. Translucent wheel-spray particles, 3D precipitation (shared pipeline/BGs), and flares.
            if self.render_quality_config.particle_quality.particles_enabled()
                && self.vr_state.allows_world_particles()
            {
                self.effects_renderer
                    .draw_particles_and_precipitation(&mut pass, cur_shadow_frame_bg);
            }
            self.live_world_renderer
                .draw_light_flares(&mut pass, cur_shadow_frame_bg);
            }
        }

        // 3b. Retail screen-space sun lens-flare chain (`Misc/PCFlares.ini` + `Textures/flare/*.dds`)
        // with same-frame `20×20` depth-buffer occlusion compute pass & additive dazzle veil
        // (`HedgeHog3D.dll!0x100729c0..0x100744d5`); suppressed during menus/loading overlays.
        if self.sun_flares_enabled && !overlay_active {
            // Classic `.lbs` (`scatter_mode == 1`) uses Hoffman-Preetham `sun_dir_c41`; BTB &
            // legacy use `sun_dir` (`Audit C M5`).
            let flare_sun_dir = if atmo.scatter_mode == 1 {
                glam::Vec3::from(atmo.scattering.sun_dir_c41)
            } else {
                sun_dir
            };
            // Always supply real frame dt for `Fade Speed = 2.0/s` occlusion slewing even when
            // paused in Replay Director, FreeFly, or non-RBRHUD callers via `set_frame_dt` (`Audit C L1`).
            let sun_dt_s = if self.rbrhud_dt_s > 0.0 {
                self.rbrhud_dt_s
            } else {
                self.frame_dt_s
            };
                for cur_view in &active_views {
                    if cur_view.skip_scene_render
                        || cur_view.viewport[2] == 0
                        || cur_view.viewport[3] == 0
                    {
                        continue;
                    }
                    self.sun_flare_renderer.render(
                        &self.queue,
                        &mut encoder,
                        scene_target_view,
                        cur_view.uniform_slot,
                        cur_view.viewport,
                        cur_view.camera.eye,
                        cur_view.camera.forward(),
                        cur_view.view_proj,
                        flare_sun_dir,
                        atmo.car_shadow_alpha,
                        atmo.night_dusk_factor,
                        sun_dt_s,
                    );
                }
            }

            // 4. 2D interior windscreen raindrop accumulation, wiper trails, and cracked glass
            // (`WS_Broken.dds`); suppressed while the full-screen launcher menu or loading screen is active.
            // Note: `openRBRVR` `renderParticles = false` only suppresses 3D dust/gravel, NEVER windscreen.
            if !overlay_active {
                if let Some(ref vr_plan) = vr_plan_opt {
                    let mut ws_vps = [None; 3];
                    let ws_n = vr_plan.views.len().min(3);
                    for (i, v) in vr_plan.views.iter().take(ws_n).enumerate() {
                        ws_vps[i] = Some(v.viewport);
                    }
                    self.windscreen_renderer.render_multi(
                        &self.queue,
                        &mut encoder,
                        scene_target_view,
                        width,
                        height,
                        &ws_vps[..ws_n],
                    );
                } else {
                    self.windscreen_renderer.render(
                        &self.queue,
                        &mut encoder,
                        scene_target_view,
                        width,
                        height,
                        ui_viewport_rect,
                    );
                }
            }
            }
            if triples_half_hz_active {
                let mut hz_views = [([0u32; 4], TriplesScreenSlot::Center, false); 3];
                let mut hz_n = 0usize;
                for v in &active_views {
                    if let Some(slot) = v.triples_slot
                        && hz_n < 3
                    {
                        hz_views[hz_n] = (v.viewport, slot, v.skip_scene_render);
                        hz_n += 1;
                    }
                }
                self.triples_half_hz_cache.composite_and_retain(
                    &mut encoder,
                    post_triples_dst,
                    &hz_views[..hz_n],
                );
            }
        }

        // 4a. Retail `filter.rbz` post-processing (`CPC_ImageFilter`, `RBR!0x00621af0`):
        //     ZERO offscreen RTs and ZERO passes when `RetailImageFilter::Off`.
        if pp_scene_active {
            let mut pp_vps = [[0u32; 4]; 3];
            let pp_n = active_views.len().min(3);
            for (i, v) in active_views.iter().take(pp_n).enumerate() {
                pp_vps[i] = v.viewport;
            }
            self.post_process_renderer.render(
                &self.device,
                &self.queue,
                &mut encoder,
                target_view,
                &pp_vps[..pp_n],
            );
        }

        // 4b. Top-center virtual interior rearview mirror bezel when active in interior cameras.
        let vr_floating_quad = vr_plan_opt
            .as_ref()
            .is_some_and(|p| p.use_floating_quad);
        let hud_scale = self
            .hud_state
            .as_ref()
            .map_or(1.0, |h| h.hud_config.sanitized_scale());
        let vr_mirror_overlay = vr_floating_quad && render_mirror_rtt && virtual_mirror_drawn;
        if render_mirror_rtt && virtual_mirror_drawn && !vr_floating_quad {
            self.mirror_renderer.render_overlay(
                &self.queue,
                &mut encoder,
                target_view,
                width,
                height,
                ui_viewport_rect,
                hud_scale,
            );
        }

        let vr_ov_w = (width / 2).clamp(320, 1280);
        let vr_ov_h = height.clamp(240, 1080);
        let turntable_overlay = if self.loading_state.is_none()
            && self.turntable_renderer.has_car()
            && let Some(menu) = self.menu_state.as_ref()
            && let Some(cp) = menu.car_preview.as_ref()
            && cp.has_model
            && let Some(rects) = car_turntable_rects(
                if vr_floating_quad {
                    (vr_ov_w, vr_ov_h)
                } else {
                    ui_viewport_rect.map_or((width, height), |r| (r[2], r[3]))
                },
                menu,
            )
        {
            let shifted_vp = if vr_floating_quad {
                rects.viewport
            } else if let Some([vx, vy, _, _]) = ui_viewport_rect {
                [
                    rects.viewport[0] + vx as f32,
                    rects.viewport[1] + vy as f32,
                    rects.viewport[2],
                    rects.viewport[3],
                ]
            } else {
                rects.viewport
            };
            if self.turntable_renderer.render_offscreen(
                &self.device,
                &self.queue,
                &mut encoder,
                shifted_vp,
            ) {
                Some((shifted_vp, cp.hovered))
            } else {
                None
            }
        } else {
            None
        };

        let rbrhud_overlay_visible = self.rbrhud_overlay_pack != RbrHudOverlayPack::Off
            && self.menu_state.is_none()
            && self.loading_state.is_none()
            && self.setup_state.is_none()
            && self.hud_state.as_ref().is_none_or(|h| {
                h.dash_mode != HudDashMode::Off
                    && h.pause_menu.is_none()
                    && h.stage_results.is_none()
                    && h.pacenote_editor.is_none()
            });
        let gauger_visible = self.gauger_state.is_visible(&self.gauger_telemetry);
        let triples_tuning_open = self.triples_state.tuning_overlay.open;
        let vr_debug_arg = if self.vr_state.output_mode.is_active() && self.vr_state.config.debug {
            Some((self.vr_state.debug_frame_ms, self.vr_state.config.debug_mode))
        } else {
            None
        };
        let has_hud_draw = self.hud_state.is_some()
            || self.camera_editor_state.is_some()
            || self.menu_state.is_some()
            || self.loading_state.is_some()
            || self.setup_state.is_some()
            || self.screen_fade_alpha > 0.001
            || self.impact_fade_alpha > 0.001
            || self.hud_renderer.has_persistent_overlays()
            || gauger_visible
            || triples_tuning_open
            || vr_debug_arg.is_some();

        if let Some(ref vr_plan) = vr_plan_opt
            && vr_plan.use_floating_quad
        {
            if rbrhud_overlay_visible
                || has_hud_draw
                || vr_mirror_overlay
                || turntable_overlay.is_some()
            {
                let ov_w = vr_ov_w;
                let ov_h = vr_ov_h;
                let ov_view = self
                    .vr_quad_renderer
                    .ensure_overlay_target(&self.device, ov_w, ov_h);
                {
                    let _clear = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("rbr_vr_overlay_clear"),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: ov_view,
                            depth_slice: None,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                                store: wgpu::StoreOp::Store,
                            },
                        })],
                        depth_stencil_attachment: None,
                        timestamp_writes: None,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                }
                if vr_mirror_overlay {
                    self.mirror_renderer.render_overlay(
                        &self.queue,
                        &mut encoder,
                        ov_view,
                        ov_w,
                        ov_h,
                        None,
                        hud_scale,
                    );
                }
                self.rbrhud_overlay_renderer.render(
                    &self.device,
                    &self.queue,
                    &mut encoder,
                    ov_view,
                    (ov_w, ov_h),
                    None,
                    self.rbrhud_overlay_pack,
                    self.rbrhud_phase,
                    &self.rbrhud_telemetry,
                    self.rbrhud_dt_s,
                    rbrhud_overlay_visible,
                );
                let rbrhud_cov = if rbrhud_overlay_visible
                    && self.rbrhud_overlay_pack != RbrHudOverlayPack::Off
                {
                    self.rbrhud_overlay_renderer.active_coverage()
                } else {
                    crate::rbrhud::RbrHudOverlayCoverage::default()
                };
                self.hud_renderer.set_rbrhud_coverage(rbrhud_cov);
                if has_hud_draw {
                    self.hud_renderer.render(
                        &self.device,
                        &self.queue,
                        &mut encoder,
                        ov_view,
                        (ov_w, ov_h),
                        None,
                        self.hud_state.as_ref(),
                        self.menu_state.as_ref(),
                        self.loading_state.as_ref(),
                        self.setup_state.as_ref(),
                        self.camera_editor_state.as_ref(),
                        self.screen_fade_alpha,
                        self.impact_fade_alpha,
                        self.fps_readout,
                        self.replay_music_banner.as_ref(),
                        if gauger_visible {
                            Some((&self.gauger_state, &self.gauger_telemetry))
                        } else {
                            None
                        },
                        if triples_tuning_open {
                            Some(&self.triples_state)
                        } else {
                            None
                        },
                        vr_debug_arg,
                    );
                } else {
                    self.hud_renderer.clear_last_quad_count();
                }
                if let Some((viewport_rect, hovered)) = turntable_overlay {
                    self.turntable_renderer.render_overlay(
                        &self.queue,
                        &mut encoder,
                        ov_view,
                        (ov_w, ov_h),
                        viewport_rect,
                        hovered,
                    );
                }
                let ov_aspect = ov_w as f32 / ov_h.max(1) as f32;
                let is_menu_quad = self.menu_state.is_some()
                    || self.loading_state.is_some()
                    || self.setup_state.is_some()
                    || self.hud_state.as_ref().is_some_and(|h| h.pause_menu.is_some());
                let geom = if is_menu_quad {
                    VrQuadGeometry::menu_quad(ov_aspect, self.vr_state.config.menu_size)
                } else {
                    VrQuadGeometry::overlay_quad(
                        ov_aspect,
                        self.vr_state.config.overlay_size,
                        [
                            self.vr_state.config.overlay_translate_x,
                            self.vr_state.config.overlay_translate_y,
                            self.vr_state.config.overlay_translate_z,
                        ],
                        self.vr_state.horizon_lock.last_residual(),
                    )
                };
                self.vr_quad_renderer.composite_into_eyes(
                    &self.queue,
                    &mut encoder,
                    target_view,
                    &vr_plan.views,
                    geom,
                );
            } else {
                self.hud_renderer.clear_last_quad_count();
            }
            self.rbrhud_dt_s = 0.0;
            self.frame_dt_s = 0.0;
        } else {
            self.rbrhud_overlay_renderer.render(
                &self.device,
                &self.queue,
                &mut encoder,
                target_view,
                (width, height),
                ui_viewport_rect,
                self.rbrhud_overlay_pack,
                self.rbrhud_phase,
                &self.rbrhud_telemetry,
                self.rbrhud_dt_s,
                rbrhud_overlay_visible,
            );
            let rbrhud_cov = if rbrhud_overlay_visible
                && self.rbrhud_overlay_pack != RbrHudOverlayPack::Off
            {
                self.rbrhud_overlay_renderer.active_coverage()
            } else {
                crate::rbrhud::RbrHudOverlayCoverage::default()
            };
            self.hud_renderer.set_rbrhud_coverage(rbrhud_cov);
            self.rbrhud_dt_s = 0.0;
            self.frame_dt_s = 0.0;

            if has_hud_draw {
                self.hud_renderer.render(
                    &self.device,
                    &self.queue,
                    &mut encoder,
                    target_view,
                    (width, height),
                    ui_viewport_rect,
                    self.hud_state.as_ref(),
                    self.menu_state.as_ref(),
                    self.loading_state.as_ref(),
                    self.setup_state.as_ref(),
                    self.camera_editor_state.as_ref(),
                    self.screen_fade_alpha,
                    self.impact_fade_alpha,
                    self.fps_readout,
                    self.replay_music_banner.as_ref(),
                    if gauger_visible {
                        Some((&self.gauger_state, &self.gauger_telemetry))
                    } else {
                        None
                    },
                    if triples_tuning_open {
                        Some(&self.triples_state)
                    } else {
                        None
                    },
                    vr_debug_arg,
                );
            } else {
                self.hud_renderer.clear_last_quad_count();
            }
        }

        if !vr_floating_quad
            && let Some((viewport_rect, hovered)) = turntable_overlay
        {
            self.turntable_renderer.render_overlay(
                &self.queue,
                &mut encoder,
                target_view,
                (width, height),
                viewport_rect,
                hovered,
            );
        }

        self.last_frame_stats = stats;
        self.queue.submit(std::iter::once(encoder.finish()));
    }

    /// Renders a frame headlessly into an offscreen texture and returns tightly-packed `RGBA8` bytes.
    pub fn render_to_rgba8(&mut self, width: u32, height: u32, camera: &Camera) -> Result<Vec<u8>> {
        let max_dim = self.device.limits().max_texture_dimension_2d.max(1);
        if width == 0 || height == 0 || width > max_dim || height > max_dim {
            return Err(RenderError::Gpu(format!(
                "invalid offscreen render dimensions {width}x{height} (must be in 1..={max_dim})"
            )));
        }
        let unpadded_bpr = width
            .checked_mul(4)
            .ok_or_else(|| RenderError::Gpu(format!("render width overflow: {width}")))?;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let padded_bpr = unpadded_bpr
            .checked_add(align - 1)
            .map(|v| (v / align) * align)
            .ok_or_else(|| RenderError::Gpu(format!("padded row stride overflow: {width}")))?;
        let readback_size = u64::from(padded_bpr)
            .checked_mul(u64::from(height))
            .ok_or_else(|| RenderError::Gpu(format!("readback buffer size overflow: {width}x{height}")))?;

        let color_tex = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("offscreen_color"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.color_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let color_view = color_tex.create_view(&wgpu::TextureViewDescriptor::default());
        self.render_to_view(&color_view, width, height, camera);

        let readback_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("offscreen_readback"),
            size: readback_size,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("readback_encoder"),
            });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &color_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback_buf,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_bpr),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(std::iter::once(encoder.finish()));

        let slice = readback_buf.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
        rx.recv()
            .map_err(|e| RenderError::Gpu(format!("readback channel error: {e}")))?
            .map_err(|e| RenderError::Gpu(format!("buffer map failed: {e}")))?;

        let mapped = slice
            .get_mapped_range()
            .map_err(|e| RenderError::Gpu(format!("buffer map range failed: {e}")))?;
        let mut rgba = Vec::with_capacity((width * height * 4) as usize);
        let is_bgra = matches!(
            self.color_format,
            wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
        );
        for row in 0..height as usize {
            let start = row * padded_bpr as usize;
            let row_bytes = &mapped[start..start + unpadded_bpr as usize];
            // Force opaque framebuffer alpha (`255`) for offscreen/screenshot RGBA8 readback:
            // opaque pipelines write `s0.a * base_color.a` into color alpha, which would otherwise
            // leave transparent checkerboard holes in saved `[F11]` PNG screenshots (`D1-7`).
            if is_bgra {
                for px in row_bytes.as_chunks::<4>().0 {
                    rgba.extend_from_slice(&[px[2], px[1], px[0], 255]);
                }
            } else {
                for px in row_bytes.as_chunks::<4>().0 {
                    rgba.extend_from_slice(&[px[0], px[1], px[2], 255]);
                }
            }
        }
        drop(mapped);
        readback_buf.unmap();
        Ok(rgba)
    }
}

fn is_draw_light_switch_visible(
    car_lights: VehicleLightState,
    car_light_damage: CarLightDamageState,
    headlight_damage: [f32; 2],
    night_dusk: f32,
    brake_disc_temps_k: [f32; 4],
    d: &GpuDraw,
) -> bool {
    if d.hidden {
        return false;
    }
    if let Some(role) = d.lamp_role {
        match role {
            CarLampRole::LightGlassFrontLeft => {
                if !car_light_damage.headlight_glass_intact[0] {
                    return false;
                }
            }
            CarLampRole::LightGlassFrontRight => {
                if !car_light_damage.headlight_glass_intact[1] {
                    return false;
                }
            }
            CarLampRole::LightGlassRearLeft => {
                if !car_light_damage.taillight_glass_intact[0] {
                    return false;
                }
            }
            CarLampRole::LightGlassRearRight => {
                if !car_light_damage.taillight_glass_intact[1] {
                    return false;
                }
            }
            CarLampRole::ExtraLightPod => {
                return car_lights.headlights
                    && night_dusk >= 0.35
                    && car_light_damage.extralight_intact;
            }
            CarLampRole::BrakeDiscLit(corner) => {
                let t = brake_disc_temps_k.get(corner as usize).copied().unwrap_or(293.15);
                return t >= 573.15;
            }
            CarLampRole::BrakeDiscCold(corner) => {
                let t = brake_disc_temps_k.get(corner as usize).copied().unwrap_or(293.15);
                return t < 573.15;
            }
        }
    }
    let Some((kind, pred_on)) = d.light_switch else {
        return true;
    };
    let is_left = d.transform_slot != 0 && d.bounds_center.x > 0.08;
    let is_right = d.transform_slot != 0 && d.bounds_center.x < -0.08;
    let active = match kind {
        CarLightKind::Headlight => {
            let left_ok = car_light_damage.headlight_works[0] && headlight_damage[0] < 0.99;
            let right_ok = car_light_damage.headlight_works[1] && headlight_damage[1] < 0.99;
            let works = if is_left {
                left_ok
            } else if is_right {
                right_ok
            } else {
                left_ok || right_ok
            };
            car_lights.headlights && works
        }
        CarLightKind::Brake | CarLightKind::Taillight => {
            let works = if is_left {
                car_light_damage.taillight_works[0]
            } else if is_right {
                car_light_damage.taillight_works[1]
            } else {
                car_light_damage.taillight_works[0] || car_light_damage.taillight_works[1]
            };
            car_lights.is_kind_on(kind) && works
        }
        CarLightKind::Reverse => {
            let works = if is_left {
                car_light_damage.reverse_works[0]
            } else if is_right {
                car_light_damage.reverse_works[1]
            } else {
                car_light_damage.reverse_works[0] || car_light_damage.reverse_works[1]
            };
            car_lights.reverse && works
        }
        CarLightKind::LightGlass => true,
    };
    active == pred_on
}

#[inline]
const fn sampler_mode_idx(mode: LbsUvAddressMode) -> usize {
    match mode {
        LbsUvAddressMode::Repeat => 0,
        LbsUvAddressMode::Mirror => 1,
        LbsUvAddressMode::Clamp => 2,
    }
}

#[inline]
const fn sampler_wgpu_mode(idx: usize) -> wgpu::AddressMode {
    match idx {
        1 => wgpu::AddressMode::MirrorRepeat,
        2 => wgpu::AddressMode::ClampToEdge,
        _ => wgpu::AddressMode::Repeat,
    }
}

#[inline]
const fn draw_bucket_index(
    layer: RenderLayer,
    alpha_cutout: bool,
    car_plastic_opacity: bool,
    cull_backface: bool,
) -> u8 {
    if car_plastic_opacity {
        return 6; // car_plastic_blend -> car_plastic_blend_pipeline (ZWrite=true, AlphaBlend, Cull=None)
    }
    match (layer, alpha_cutout) {
        (RenderLayer::Sky, false) => 0,     // sky_solid -> superbowl_solid_pipeline
        (RenderLayer::Opaque, false) => 1,  // opaque -> opaque_pipeline
        (RenderLayer::Cutout, false) => 2,  // cutout_solid -> double_sided_opaque_pipeline
        (RenderLayer::Sky, true) => 3,      // sky_cutout -> superbowl_cutout_pipeline
        (RenderLayer::Cutout | RenderLayer::Opaque, true) => 4, // cutout_alpha -> cutout_pipeline
        (RenderLayer::Transparent, _) => 5, // transparent -> transparent_pipeline
        (RenderLayer::Reflection, _) => 7, // pre-terrain ordered reflection -> transparent_pipeline
        (RenderLayer::ClipPlanes, _) => if cull_backface { 9 } else { 8 }, // List B NONE (8) / List A CCW (9)
        (RenderLayer::ParticleOcclusion, _) => 10, // pc_e_premove Z-only cabin shell
    }
}

#[inline]
const fn instanced_bucket_index(layer: RenderLayer, alpha_cutout: bool) -> u8 {
    match (layer, alpha_cutout) {
        (RenderLayer::Opaque | RenderLayer::Sky, false) => 0,
        (RenderLayer::Cutout, false) => 1,
        _ => 2,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_scene_gpu_resources(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    supports_bc: bool,
    tex_bgl: &wgpu::BindGroupLayout,
    draw_bgl: &wgpu::BindGroupLayout,
    samplers: &[wgpu::Sampler; 9],
    default_white_view: &wgpu::TextureView,
    default_normal_view: &wgpu::TextureView,
    default_black_view: &wgpu::TextureView,
    scene: &SceneData,
    view_overrides: &mut BTreeMap<usize, wgpu::TextureView>,
) -> SceneGpuResources {
    // Upload all scene textures respecting per-texture linear vs sRGB color space (`RR-5`, `RR-8`);
    // reserve virtual indices for persistent default views so zero extra 1×1 fallback textures
    // are created per scene load. Live RSF 3D gauge RTs swap directly into their `tex_idx` slots.
    let mut tex_views: Vec<wgpu::TextureView> = Vec::with_capacity(scene.textures.len());
    for (idx, asset) in scene.textures.iter().enumerate() {
        if let Some(override_view) = view_overrides.remove(&idx) {
            tex_views.push(override_view);
        } else {
            tex_views.push(upload_texture_with_space(
                device,
                queue,
                asset,
                supports_bc,
                scene.is_texture_linear(idx),
            ));
        }
    }
    let scene_tex_len = tex_views.len();
    let default_white_slot = scene_tex_len;
    let default_normal_slot = scene_tex_len + 1;
    let default_black_slot = scene_tex_len + 2;
    let resolve_view = |slot: usize| -> &wgpu::TextureView {
        if slot < scene_tex_len {
            &tex_views[slot]
        } else if slot == default_normal_slot {
            default_normal_view
        } else if slot == default_black_slot {
            default_black_view
        } else {
            default_white_view
        }
    };
    let clamp_scene_tex = |idx: usize| -> usize {
        if scene_tex_len == 0 {
            default_white_slot
        } else {
            idx.min(scene_tex_len - 1)
        }
    };

    // Upload scene vertex & index buffers (provide non-empty 1-element dummy if scene is empty).
    let dummy_v = [GpuVertex {
        position: [0.0; 3],
        normal: [0.0, 1.0, 0.0],
        color: [1.0; 4],
        uv0: [0.0; 2],
        uv1: [0.0; 2],
        uv2: [0.0; 2],
        uv3: [0.0; 2],
        weights: [0.0; 2],
    }];
    let vbytes: &[u8] = if scene.vertices.is_empty() {
        bytemuck::cast_slice(&dummy_v)
    } else {
        bytemuck::cast_slice(&scene.vertices)
    };
    let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("scene_vb"),
        contents: vbytes,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
    });

    let dummy_i = [0u32; 3];
    let ibytes: &[u8] = if scene.indices.is_empty() {
        bytemuck::cast_slice(&dummy_i)
    } else {
        bytemuck::cast_slice(&scene.indices)
    };
    let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("scene_ib"),
        contents: ibytes,
        usage: wgpu::BufferUsages::INDEX,
    });

    let align = device.limits().min_uniform_buffer_offset_alignment.max(256) as usize;
    let draw_stride = align.max(DRAW_UNIFORM_SIZE.next_multiple_of(align));
    let mut uniform_blob: Vec<u8> = Vec::with_capacity(draw_stride * 64);
    let mut uniform_dedup: HashMap<[u8; DRAW_UNIFORM_SIZE], u32> = HashMap::new();
    let mut intern_uniform = |u: &DrawUniform| -> u32 {
        let mut key = [0u8; DRAW_UNIFORM_SIZE];
        key.copy_from_slice(bytemuck::bytes_of(u));
        *uniform_dedup.entry(key).or_insert_with(|| {
            let off = uniform_blob.len();
            uniform_blob.resize(off + draw_stride, 0u8);
            uniform_blob[off..off + DRAW_UNIFORM_SIZE].copy_from_slice(&key);
            off as u32
        })
    };

    // Reserve shared opaque shadow-pass uniforms (slot 0 static, slot 0 swaying foliage, & instanced).
    let static_shadow_uniform_offset = intern_uniform(&DrawUniform {
        base_color: [1.0; 4],
        flags: [0.0; 4],
        extra: [0.0; 4],
        spec_color: [0.0; 4],
        inst_flags: [0.0; 4],
        uv_scroll_01: [0.0; 4],
        uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
        car_shader_params: [0.0, 1.0, 3.0, 0.55],
    });
    let static_sway_shadow_uniform_offset = intern_uniform(&DrawUniform {
        base_color: [1.0; 4],
        flags: [0.0; 4],
        extra: [0.0, 0.0, 0.0, BtbShaderMode::LbsFoliageSway as u32 as f32],
        spec_color: [0.0; 4],
        inst_flags: [0.0; 4],
        uv_scroll_01: [0.0; 4],
        uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
        car_shader_params: [0.0, 1.0, 3.0, 0.55],
    });
    let instanced_shadow_uniform_offset = intern_uniform(&DrawUniform {
        base_color: [1.0; 4],
        flags: [0.0; 4],
        extra: [0.0; 4],
        spec_color: [0.0; 4],
        inst_flags: [1.0, 0.0, 0.0, 0.0],
        uv_scroll_01: [0.0; 4],
        uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
        car_shader_params: [0.0, 1.0, 3.0, 0.55],
    });

    let mut tex_set_cache: BTreeMap<(usize, usize, usize, usize, usize), usize> = BTreeMap::new();
    let mut tex_set_bind_groups: Vec<wgpu::BindGroup> = Vec::new();
    let mut intern_tex_set =
        |t0: usize, t1: usize, t2: usize, t3: usize, samp_idx: usize| -> usize {
            *tex_set_cache
                .entry((t0, t1, t2, t3, samp_idx))
                .or_insert_with(|| {
                    let idx = tex_set_bind_groups.len();
                    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("tex_set_bg"),
                        layout: tex_bgl,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: wgpu::BindingResource::TextureView(resolve_view(t0)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: wgpu::BindingResource::TextureView(resolve_view(t1)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 2,
                                resource: wgpu::BindingResource::TextureView(resolve_view(t2)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 3,
                                resource: wgpu::BindingResource::TextureView(resolve_view(t3)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 4,
                                resource: wgpu::BindingResource::Sampler(&samplers[samp_idx]),
                            },
                        ],
                    });
                    tex_set_bind_groups.push(bg);
                    idx
                })
        };

    // Build non-empty static/dynamic draws with resolved `tex_set_idx` & deduplicated `DrawUniform`,
    // then sort ONCE into 7 contiguous slices minimizing pipeline + bind-group switches!
    struct PendingDraw {
        bucket: u8,
        orig_draw_idx: usize,
        anim_char_idx: Option<usize>,
        gpu: GpuDraw,
    }
    let mut pending_draws: Vec<PendingDraw> = Vec::with_capacity(scene.draws.len());
    let mut cloud_draws: Vec<(String, GpuDraw)> = Vec::new();
    for (orig_draw_idx, d) in scene.draws.iter().enumerate() {
        if d.index_count == 0 {
            continue;
        }
        let t0 = clamp_scene_tex(d.tex0);
        let t1 = clamp_scene_tex(d.tex1.unwrap_or(0));
        let t2 = match d.tex2 {
            Some(idx) => clamp_scene_tex(idx),
            None if d.btb_shader_mode == BtbShaderMode::MultiplyAdd => clamp_scene_tex(0),
            None if d.btb_shader_mode == BtbShaderMode::LbsShadowSpec => default_white_slot,
            None => default_normal_slot,
        };
        let t3 = match d.tex3 {
            Some(idx) => clamp_scene_tex(idx),
            None if matches!(
                d.btb_shader_mode,
                BtbShaderMode::MultiplyAdd | BtbShaderMode::LbsShadowSpec
            ) =>
            {
                default_black_slot
            }
            None => clamp_scene_tex(0),
        };
        let samp_idx = sampler_mode_idx(d.uv_address_u) * 3 + sampler_mode_idx(d.uv_address_v);
        let set_idx = intern_tex_set(t0, t1, t2, t3, samp_idx);

        let second_tex_flag = if !d.has_second_tex {
            0.0
        } else if d.vert_lerp_blend {
            2.0
        } else {
            1.0
        };
        let u = DrawUniform {
            base_color: d.base_color,
            flags: [
                second_tex_flag,
                if d.alpha_cutout { 1.0 } else { 0.0 },
                d.alpha_ref,
                if d.lit { 1.0 } else { 0.0 },
            ],
            extra: [
                if d.cloud_name.is_some() {
                    3.0
                } else if d.is_rearview_mirror {
                    2.0
                } else if d.is_sky {
                    1.0
                } else {
                    0.0
                },
                d.shininess,
                d.transform_slot as f32,
                d.btb_shader_mode as u32 as f32,
            ],
            spec_color: [
                d.specular_color[0],
                d.specular_color[1],
                d.specular_color[2],
                d.emissive_boost,
            ],
            inst_flags: [0.0, 0.0, 0.0, d.car_wear_flags as f32],
            uv_scroll_01: d.uv_scroll_01,
            uv_scroll_spec: [
                d.uv_scroll_spec[0],
                d.uv_scroll_spec[1],
                d.car_cook_torrance_bm[0],
                d.car_cook_torrance_bm[1],
            ],
            car_shader_params: d.car_shader_params,
        };
        let uniform_offset = intern_uniform(&u);

        let (bounds_min, bounds_max) = scene.resolve_draw_bounds(d);
        let (bounds_center, bounds_half) = if bounds_min.is_finite() && bounds_max.is_finite() {
            let lo = bounds_min.min(bounds_max);
            let hi = bounds_min.max(bounds_max);
            ((lo + hi) * 0.5, (hi - lo) * 0.5)
        } else {
            (d.bounds_center, glam::Vec3::ONE)
        };
        let min_draw_dist_sq = if d.min_draw_dist.is_finite() && d.min_draw_dist > 0.0 {
            d.min_draw_dist * d.min_draw_dist
        } else {
            0.0
        };
        let max_draw_dist_sq = if d.max_draw_dist.is_finite() && d.max_draw_dist > 0.0 {
            d.max_draw_dist * d.max_draw_dist
        } else {
            0.0
        };
        let bucket = draw_bucket_index(
            d.layer,
            d.alpha_cutout,
            d.car_plastic_opacity,
            d.cull_backface,
        );
        let hidden = d
            .animated_char_idx
            .and_then(|ci| scene.animated_characters.get(ci))
            .is_some_and(|ch| ch.hidden);
        let gpu_draw = GpuDraw {
            layer: d.layer,
            lod: d.lod,
            bounds_center,
            bounds_half,
            bounds_min,
            bounds_max,
            min_draw_dist_sq,
            max_draw_dist_sq,
            vertex_offset: d.vertex_offset as i32,
            first_index: d.first_index,
            index_count: d.index_count,
            tex_set_idx: set_idx,
            uniform_offset,
            transform_slot: d.transform_slot,
            light_switch: d.light_switch,
            lamp_role: d.lamp_role,
            crew_role: d.crew_role,
            is_rearview_mirror: d.is_rearview_mirror,
            is_player_car: d.is_player_car,
            car_view_scope: d.car_view_scope,
            cockpit_part: d.cockpit_part,
            default_hidden_in_cockpit: d.default_hidden_in_cockpit,
            start_clock_lamp: d.start_clock_lamp,
            source_prop_id: d.source_prop_id,
            hidden,
            is_foliage_sway: d.btb_shader_mode == BtbShaderMode::LbsFoliageSway,
            cull_backface: d.cull_backface,
        };
        if let Some(ref cloud_stem) = d.cloud_name {
            cloud_draws.push((cloud_stem.to_ascii_lowercase(), gpu_draw));
            continue;
        }
        pending_draws.push(PendingDraw {
            bucket,
            orig_draw_idx,
            anim_char_idx: d.animated_char_idx,
            gpu: gpu_draw,
        });
    }
    pending_draws.sort_by_key(|p| {
        if p.bucket == 7 {
            // Preserve exact `.lbs` authoring order (`WATERBOWL`/`REFLEXSKY` first, then
            // `WATER_REFLECTION`/`REFLECTION`) matching `HedgeHog3D.dll!0x10030eb0..0x10030ed3`.
            (p.bucket, p.orig_draw_idx, 0u32, 0i32, 0u32)
        } else {
            (
                p.bucket,
                p.gpu.tex_set_idx,
                p.gpu.uniform_offset,
                p.gpu.vertex_offset,
                p.gpu.first_index,
            )
        }
    });

    let mut bucket_counts = [0usize; 11];
    for p in &pending_draws {
        bucket_counts[p.bucket as usize] += 1;
    }
    let b0 = 0..bucket_counts[0];
    let b1 = b0.end..b0.end + bucket_counts[1];
    let b2 = b1.end..b1.end + bucket_counts[2];
    let b3 = b2.end..b2.end + bucket_counts[3];
    let b4 = b3.end..b3.end + bucket_counts[4];
    let b5 = b4.end..b4.end + bucket_counts[5];
    let b6 = b5.end..b5.end + bucket_counts[6];
    let b7 = b6.end..b6.end + bucket_counts[7];
    let b8 = b7.end..b7.end + bucket_counts[8];
    let b9 = b8.end..b8.end + bucket_counts[9];
    let b10 = b9.end..b9.end + bucket_counts[10];

    let mut char_draw_indices: Vec<Vec<usize>> = vec![Vec::new(); scene.animated_characters.len()];
    let mut orig_draw_to_sorted: Vec<Option<usize>> = vec![None; scene.draws.len()];
    let mut gpu_draws: Vec<GpuDraw> = Vec::with_capacity(pending_draws.len());
    let mut has_3d_mirror_mesh = false;
    let mut has_interior_cockpit_draws = false;
    let mut has_player_car = false;
    for (draw_idx, p) in pending_draws.into_iter().enumerate() {
        if p.orig_draw_idx < orig_draw_to_sorted.len() {
            orig_draw_to_sorted[p.orig_draw_idx] = Some(draw_idx);
        }
        if let Some(ci) = p.anim_char_idx
            && ci < char_draw_indices.len()
        {
            char_draw_indices[ci].push(draw_idx);
        }
        has_3d_mirror_mesh |= p.gpu.is_rearview_mirror;
        has_interior_cockpit_draws |= p.gpu.car_view_scope == CarViewScope::InteriorOnly;
        has_player_car |= p.gpu.is_player_car;
        gpu_draws.push(p.gpu);
    }

    // Build & spatially chunk instanced static groups, sorted into `(opaque, cutout_solid, cutout_alpha)`.
    struct PendingInstGroup {
        bucket: u8,
        gpu: GpuInstancedGroup,
    }
    let mut pending_inst: Vec<PendingInstGroup> = Vec::with_capacity(scene.instanced_groups.len());
    let mut authored_prop_ids: HashSet<u32> = HashSet::new();
    let mut inst_logical_draws = 0usize;
    for g in &scene.instanced_groups {
        if g.index_count == 0 || g.instances.is_empty() {
            continue;
        }
        let t0 = clamp_scene_tex(g.tex0);
        let t1 = clamp_scene_tex(g.tex1.unwrap_or(0));
        let t2 = match g.tex2 {
            Some(idx) => clamp_scene_tex(idx),
            None if g.btb_shader_mode == BtbShaderMode::MultiplyAdd => clamp_scene_tex(0),
            None if g.btb_shader_mode == BtbShaderMode::LbsShadowSpec => default_white_slot,
            None => default_normal_slot,
        };
        let t3 = match g.tex3 {
            Some(idx) => clamp_scene_tex(idx),
            None if matches!(
                g.btb_shader_mode,
                BtbShaderMode::MultiplyAdd | BtbShaderMode::LbsShadowSpec
            ) =>
            {
                default_black_slot
            }
            None => clamp_scene_tex(0),
        };
        let samp_idx = sampler_mode_idx(g.uv_address_u) * 3 + sampler_mode_idx(g.uv_address_v);
        let set_idx = intern_tex_set(t0, t1, t2, t3, samp_idx);

        let second_tex_flag = if !g.has_second_tex {
            0.0
        } else if g.vert_lerp_blend {
            2.0
        } else {
            1.0
        };
        let inst_flags = [
            1.0,
            if g.btb_up_normal { 1.0 } else { 0.0 },
            if g.btb_vertex_shade { 1.0 } else { 0.0 },
            0.0,
        ];
        let u = DrawUniform {
            base_color: g.base_color,
            flags: [
                second_tex_flag,
                if g.alpha_cutout { 1.0 } else { 0.0 },
                g.alpha_ref,
                if g.lit { 1.0 } else { 0.0 },
            ],
            extra: [0.0, g.shininess, 0.0, g.btb_shader_mode as u32 as f32],
            spec_color: [
                g.specular_color[0],
                g.specular_color[1],
                g.specular_color[2],
                0.0,
            ],
            inst_flags,
            uv_scroll_01: [0.0; 4],
            uv_scroll_spec: [0.0, 0.0, -1.0, -1.0],
            car_shader_params: [0.0, 1.0, 3.0, 0.55],
        };
        let uniform_offset = intern_uniform(&u);
        let transparent_uniform_offset = if g.has_transparent_pass {
            let tu = DrawUniform {
                flags: [second_tex_flag, 0.0, 0.0, if g.lit { 1.0 } else { 0.0 }],
                ..u
            };
            Some(intern_uniform(&tu))
        } else {
            None
        };

        let mut instances: Vec<GpuCulledInstance> = g
            .instances
            .iter()
            .map(|inst| {
                if let Some(pid) = inst.source_prop_id {
                    authored_prop_ids.insert(pid);
                }
                let lo = inst.bounds_min.min(inst.bounds_max);
                let hi = inst.bounds_min.max(inst.bounds_max);
                let min_draw_dist_sq =
                    if inst.min_draw_dist.is_finite() && inst.min_draw_dist > 0.0 {
                        inst.min_draw_dist * inst.min_draw_dist
                    } else {
                        0.0
                    };
                let max_draw_dist_sq =
                    if inst.max_draw_dist.is_finite() && inst.max_draw_dist > 0.0 {
                        inst.max_draw_dist * inst.max_draw_dist
                    } else {
                        0.0
                    };
                GpuCulledInstance {
                    gpu: inst.gpu,
                    bounds_center: (lo + hi) * 0.5,
                    bounds_half: (hi - lo) * 0.5,
                    bounds_min: lo,
                    bounds_max: hi,
                    min_draw_dist_sq,
                    max_draw_dist_sq,
                    lod: inst.lod,
                    source_prop_id: inst.source_prop_id,
                }
            })
            .collect();
        // Sort instances into 160m spatial cells so 64-instance chunks stay tightly bounded.
        instances.sort_by_key(|i| {
            let cx = (i.bounds_center.x / 160.0).floor() as i32;
            let cz = (i.bounds_center.z / 160.0).floor() as i32;
            (cx, cz)
        });

        let mut chunks: Vec<GpuInstanceChunk> =
            Vec::with_capacity(instances.len().div_ceil(INSTANCE_CHUNK_SIZE));
        for first_inst in (0..instances.len()).step_by(INSTANCE_CHUNK_SIZE) {
            let end_inst = (first_inst + INSTANCE_CHUNK_SIZE).min(instances.len());
            let mut cmin = glam::Vec3::splat(f32::INFINITY);
            let mut cmax = glam::Vec3::splat(f32::NEG_INFINITY);
            let mut max_d2 = 0.0f32;
            let mut has_unlimited = false;
            let mut has_non_far = false;
            let mut has_non_near = false;
            let mut has_always_lod = false;
            let mut has_breakable_prop = false;
            for inst in &instances[first_inst..end_inst] {
                cmin = cmin.min(inst.bounds_min);
                cmax = cmax.max(inst.bounds_max);
                if inst.max_draw_dist_sq == 0.0 {
                    has_unlimited = true;
                } else {
                    max_d2 = max_d2.max(inst.max_draw_dist_sq);
                }
                if inst.lod != LodClass::Far {
                    has_non_far = true;
                }
                if inst.lod != LodClass::Near {
                    has_non_near = true;
                }
                if inst.lod == LodClass::Always {
                    has_always_lod = true;
                }
                if inst.source_prop_id.is_some() {
                    has_breakable_prop = true;
                }
            }
            chunks.push(GpuInstanceChunk {
                bounds_center: (cmin + cmax) * 0.5,
                bounds_half: (cmax - cmin) * 0.5,
                bounds_min: cmin,
                bounds_max: cmax,
                max_draw_dist_sq: if has_unlimited { 0.0 } else { max_d2 },
                has_non_far,
                has_non_near,
                has_always_lod,
                has_breakable_prop,
                first_inst,
                inst_count: end_inst - first_inst,
            });
        }

        inst_logical_draws += 1 + usize::from(g.has_transparent_pass);
        let bucket = instanced_bucket_index(g.layer, g.alpha_cutout);
        pending_inst.push(PendingInstGroup {
            bucket,
            gpu: GpuInstancedGroup {
                vertex_offset: g.vertex_offset as i32,
                first_index: g.first_index,
                index_count: g.index_count,
                tex_set_idx: set_idx,
                uniform_offset,
                transparent_uniform_offset,
                alpha_cutout: g.alpha_cutout,
                has_transparent_pass: g.has_transparent_pass,
                instances,
                chunks,
            },
        });
    }
    pending_inst.sort_by_key(|p| {
        (
            p.bucket,
            p.gpu.tex_set_idx,
            p.gpu.uniform_offset,
            p.gpu.vertex_offset,
            p.gpu.first_index,
        )
    });
    let mut ibucket_counts = [0usize; 3];
    for p in &pending_inst {
        ibucket_counts[p.bucket as usize] += 1;
    }
    let ib0 = 0..ibucket_counts[0];
    let ib1 = ib0.end..ib0.end + ibucket_counts[1];
    let ib2 = ib1.end..ib1.end + ibucket_counts[2];
    let instanced_groups: Vec<GpuInstancedGroup> = pending_inst.into_iter().map(|p| p.gpu).collect();

    // Ensure a pure white `(white, white, default_normal, white)` texture set exists for dynamic
    // prop boxes and `shadow_opaque_pipeline`.
    let white_slot = clamp_scene_tex(0);
    let white_tex_set_idx =
        intern_tex_set(white_slot, white_slot, default_normal_slot, white_slot, 0);
    let unique_tex_sets = tex_set_bind_groups.len();
    let unique_draw_uniforms = uniform_dedup.len();

    let draw_uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("draw_uniform_buf"),
        contents: &uniform_blob,
        usage: wgpu::BufferUsages::UNIFORM,
    });
    let draw_uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("draw_uniform_bg"),
        layout: draw_bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: &draw_uniform_buffer,
                offset: 0,
                size: wgpu::BufferSize::new(DRAW_UNIFORM_SIZE as u64),
            }),
        }],
    });

    let total_logical_draws =
        gpu_draws.len() + inst_logical_draws + usize::from(!cloud_draws.is_empty());
    let headlight_anchors = HeadlightAnchors::from_flares(&scene.car_light_flares);

    SceneGpuResources {
        vertex_buffer,
        index_buffer,
        draw_uniform_bind_group,
        static_shadow_uniform_offset,
        static_sway_shadow_uniform_offset,
        instanced_shadow_uniform_offset,
        tex_set_bind_groups,
        white_tex_set_idx,
        unique_tex_sets,
        unique_draw_uniforms,
        total_logical_draws,
        cloud_draws,
        draws: gpu_draws,
        sky_solid_range: b0,
        opaque_range: b1,
        cutout_solid_range: b2,
        sky_cutout_range: b3,
        cutout_alpha_range: b4,
        transparent_range: b5,
        car_plastic_range: b6,
        reflection_range: b7,
        clip_planes_none_range: b8,
        clip_planes_ccw_range: b9,
        particle_occlusion_range: b10,
        instanced_groups,
        inst_opaque_range: ib0,
        inst_cutout_solid_range: ib1,
        inst_cutout_alpha_range: ib2,
        authored_prop_ids,
        char_draw_indices,
        orig_draw_to_sorted,
        headlight_anchors,
        has_3d_mirror_mesh,
        has_interior_cockpit_draws,
        has_player_car,
    }
}

fn build_remapped_fence_sim(
    chains: &[FenceClothChainDef],
    orig_draw_to_sorted: &[Option<usize>],
) -> FenceClothSim {
    let remapped = chains
        .iter()
        .map(|ch| {
            let mut c = ch.clone();
            c.span_draw_idx = c
                .span_draw_idx
                .and_then(|orig| orig_draw_to_sorted.get(orig).copied().flatten());
            c.post_draw_idx = c
                .post_draw_idx
                .and_then(|orig| orig_draw_to_sorted.get(orig).copied().flatten());
            c
        })
        .collect();
    FenceClothSim::new(remapped)
}

/// Builds a world-anchored, texel-snapped directional sunlight orthographic view-projection matrix
/// in LH Y-up space centered near `focus` with half-extent `half_ext` (meters).
///
/// Using a fixed world-origin light view matrix ensures snapping `focus` in light space locks
/// shadow texels to a world-space grid, eliminating shadow-edge shimmering while driving.
fn compute_shadow_view_proj(
    focus: glam::Vec3,
    sun_to_dir: glam::Vec3,
    half_ext: f32,
    depth_back: f32,
    depth_front: f32,
) -> glam::Mat4 {
    let sun_dir = sun_to_dir.normalize_or(glam::Vec3::Y);
    let up = if sun_dir.y.abs() > 0.96 {
        glam::Vec3::Z
    } else {
        glam::Vec3::Y
    };
    let view = glam::Mat4::look_to_lh(glam::Vec3::ZERO, -sun_dir, up);
    let focus_ls = view.transform_point3(focus);
    let texel_world = (2.0 * half_ext) / SHADOW_MAP_SIZE as f32;
    let snapped_x = (focus_ls.x / texel_world).floor() * texel_world;
    let snapped_y = (focus_ls.y / texel_world).floor() * texel_world;
    let z_near = focus_ls.z - depth_back;
    let z_far = focus_ls.z + depth_front;
    let proj = glam::Mat4::orthographic_lh(
        snapped_x - half_ext,
        snapped_x + half_ext,
        snapped_y - half_ext,
        snapped_y + half_ext,
        z_near,
        z_far,
    );
    proj * view
}

/// Requests a `wgpu::Device` enabling `TEXTURE_COMPRESSION_BC` whenever the adapter supports it.
pub fn request_device(adapter: &wgpu::Adapter) -> Result<(wgpu::Device, wgpu::Queue, bool)> {
    let supports_bc = adapter
        .features()
        .contains(wgpu::Features::TEXTURE_COMPRESSION_BC);
    let required_features = if supports_bc {
        wgpu::Features::TEXTURE_COMPRESSION_BC
    } else {
        wgpu::Features::empty()
    };

    let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
        label: Some("rbr_device"),
        required_features,
        required_limits: wgpu::Limits::default().using_resolution(adapter.limits()),
        default_queue: wgpu::QueueDescriptor::default(),
        experimental_features: wgpu::ExperimentalFeatures::disabled(),
        memory_hints: wgpu::MemoryHints::Performance,
        trace: wgpu::Trace::Off,
    }))
    .map_err(|e| RenderError::Gpu(format!("request_device failed: {e}")))?;
    Ok((device, queue, supports_bc))
}

fn initial_models_for_scene(scene: &SceneData) -> [glam::Mat4; MAX_MODEL_SLOTS] {
    let initial_body = scene.car_initial_body_matrix;
    let mut models = [glam::Mat4::IDENTITY; MAX_MODEL_SLOTS];
    models[0] = glam::Mat4::IDENTITY;
    models[1] = initial_body;
    for i in 0..4 {
        models[2 + i] = if scene.car_wheels_centered {
            initial_body * glam::Mat4::from_translation(scene.car_wheel_pivots[i])
        } else {
            initial_body
        };
        models[BRAKEDISC_SLOT_BASE as usize + i] = initial_body;
        models[GRUNK_SLOT_BASE as usize + i] = initial_body;
        for part in 0..4usize {
            models[SUSP_LINK_SLOT_BASE as usize + i * 4 + part] = initial_body;
        }
    }
    for m in &mut models[6..=10] {
        *m = glam::Mat4::ZERO;
    }
    models[STEERING_WHEEL_SLOT as usize] = scene
        .car_steering_node_matrix
        .map_or(initial_body, |n| initial_body * n);
    for pi in 0..7 {
        models[DETACHABLE_PANEL_SLOT_BASE as usize + pi] = initial_body;
    }
    models[WIPER_LEFT_SLOT as usize] = scene
        .car_wiper_left_node
        .map_or(initial_body, |(n, _)| initial_body * n);
    models[WIPER_RIGHT_SLOT as usize] = scene
        .car_wiper_right_node
        .map_or(initial_body, |(n, _)| initial_body * n);
    models[INTERIOR_STEERING_WHEEL_SLOT as usize] = scene
        .car_interior_steering_node_matrix
        .or(scene.car_steering_node_matrix)
        .map_or(initial_body, |n| initial_body * n);
    models[INTERIOR_WIPER_LEFT_SLOT as usize] = scene
        .car_interior_wiper_left_node
        .or(scene.car_wiper_left_node)
        .map_or(initial_body, |(n, _)| initial_body * n);
    models[INTERIOR_WIPER_RIGHT_SLOT as usize] = scene
        .car_interior_wiper_right_node
        .or(scene.car_wiper_right_node)
        .map_or(initial_body, |(n, _)| initial_body * n);
    models
}

pub(crate) fn upload_texture(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    asset: &TextureAsset,
    supports_bc: bool,
) -> wgpu::TextureView {
    upload_texture_with_space(device, queue, asset, supports_bc, false)
}

fn upload_texture_with_space(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    asset: &TextureAsset,
    supports_bc: bool,
    is_linear: bool,
) -> wgpu::TextureView {
    match asset {
        TextureAsset::Rgba8 {
            name,
            width,
            height,
            data,
        } => upload_rgba8_with_space(device, queue, name, *width, *height, data, is_linear),
        TextureAsset::Dds { name, image } => {
            upload_dds_with_space(device, queue, name, image, supports_bc, is_linear)
        }
        TextureAsset::SharedDds { name, image } => {
            upload_dds_with_space(device, queue, name, image, supports_bc, is_linear)
        }
        TextureAsset::SharedRgba8Mips { name, mips } => {
            upload_rgba8_mips_with_space(device, queue, name, mips, is_linear)
        }
    }
}

fn upload_rgba8_mips_with_space(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    name: &str,
    mips: &[Rgba8MipLevel],
    is_linear: bool,
) -> wgpu::TextureView {
    let max_dim = device.limits().max_texture_dimension_2d.max(1);
    let base_idx = mips
        .iter()
        .position(|m| m.width > 0 && m.height > 0 && m.width <= max_dim && m.height <= max_dim)
        .unwrap_or(0);
    let Some(base) = mips
        .get(base_idx)
        .filter(|m| m.width > 0 && m.height > 0)
    else {
        return upload_rgba8_with_space(device, queue, name, 1, 1, &[255, 0, 255, 255], is_linear);
    };
    if base.width > max_dim || base.height > max_dim {
        return upload_rgba8_with_space(
            device,
            queue,
            name,
            base.width,
            base.height,
            &base.data,
            is_linear,
        );
    }

    let mut valid_mips: Vec<&Rgba8MipLevel> = Vec::with_capacity(mips.len() - base_idx);
    let mut ew = base.width;
    let mut eh = base.height;
    for m in &mips[base_idx..] {
        let expected = (m.width as usize)
            .checked_mul(m.height as usize)
            .and_then(|px| px.checked_mul(4));
        if m.width != ew || m.height != eh || expected != Some(m.data.len()) {
            break;
        }
        valid_mips.push(m);
        if ew == 1 && eh == 1 {
            break;
        }
        ew = (ew / 2).max(1);
        eh = (eh / 2).max(1);
    }
    if valid_mips.is_empty() {
        return upload_rgba8_with_space(device, queue, name, 1, 1, &[255, 0, 255, 255], is_linear);
    }
    let mip_level_count = valid_mips.len() as u32;
    let format = if is_linear {
        wgpu::TextureFormat::Rgba8Unorm
    } else {
        wgpu::TextureFormat::Rgba8UnormSrgb
    };
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(name),
        size: wgpu::Extent3d {
            width: base.width,
            height: base.height,
            depth_or_array_layers: 1,
        },
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });
    for (level, mip) in valid_mips.iter().enumerate() {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: level as u32,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &mip.data,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(mip.width * 4),
                rows_per_image: Some(mip.height),
            },
            wgpu::Extent3d {
                width: mip.width,
                height: mip.height,
                depth_or_array_layers: 1,
            },
        );
    }
    tex.create_view(&wgpu::TextureViewDescriptor::default())
}

fn upload_dds_with_space(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    name: &str,
    image: &DdsImage,
    supports_bc: bool,
    is_linear: bool,
) -> wgpu::TextureView {
    let max_dim = device.limits().max_texture_dimension_2d.max(1);
    let base_mip_idx = image
        .mips
        .iter()
        .position(|m| m.width > 0 && m.height > 0 && m.width <= max_dim && m.height <= max_dim)
        .unwrap_or(0);
    let Some(base_mip) = image
        .mips
        .get(base_mip_idx)
        .filter(|m| m.width > 0 && m.height > 0)
    else {
        return upload_rgba8_with_space(device, queue, name, 1, 1, &[255, 0, 255, 255], is_linear);
    };

    let can_hw_bc = supports_bc
        && image.format.is_block_compressed()
        && base_mip.width > 0
        && base_mip.height > 0
        && base_mip.width <= max_dim
        && base_mip.height <= max_dim
        && base_mip.width.is_multiple_of(4)
        && base_mip.height.is_multiple_of(4);

    if can_hw_bc {
        let wgpu_fmt = match (image.format, is_linear) {
            (DdsFormat::Bc1, true) => wgpu::TextureFormat::Bc1RgbaUnorm,
            (DdsFormat::Bc1, false) => wgpu::TextureFormat::Bc1RgbaUnormSrgb,
            (DdsFormat::Bc2, true) => wgpu::TextureFormat::Bc2RgbaUnorm,
            (DdsFormat::Bc2, false) => wgpu::TextureFormat::Bc2RgbaUnormSrgb,
            (DdsFormat::Bc3, true) => wgpu::TextureFormat::Bc3RgbaUnorm,
            (DdsFormat::Bc3, false) => wgpu::TextureFormat::Bc3RgbaUnormSrgb,
            _ => unreachable!(),
        };
        // Only upload mip levels whose physical size matches standard halving from `base_mip`.
        let mut valid_mips = Vec::new();
        let mut ew = base_mip.width;
        let mut eh = base_mip.height;
        for m in &image.mips[base_mip_idx..] {
            if m.width != ew || m.height != eh {
                break;
            }
            valid_mips.push(m);
            if ew == 1 && eh == 1 {
                break;
            }
            ew = (ew / 2).max(1);
            eh = (eh / 2).max(1);
        }
        let mip_count = valid_mips.len().max(1) as u32;
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(name),
            size: wgpu::Extent3d {
                width: base_mip.width,
                height: base_mip.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: mip_count,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu_fmt,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });

        for (level, mip) in valid_mips.iter().enumerate() {
            // wgpu requires block-aligned physical copy extents for BC textures (multiples of 4).
            let copy_w = mip.width.div_ceil(4) * 4;
            let copy_h = mip.height.div_ceil(4) * 4;
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &tex,
                    mip_level: level as u32,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &mip.data,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(image.format.bytes_per_row(mip.width)),
                    rows_per_image: Some(mip.height.div_ceil(4)),
                },
                wgpu::Extent3d {
                    width: copy_w,
                    height: copy_h,
                    depth_or_array_layers: 1,
                },
            );
        }
        return tex.create_view(&wgpu::TextureViewDescriptor::default());
    }

    // Fallback: CPU-decode the largest fitting mip level to RGBA8 (downscaling in
    // `upload_rgba8_with_space` if even mip 0 exceeds `max_texture_dimension_2d`).
    if let Ok(rgba) = image.decode_rgba8(base_mip_idx) {
        return upload_rgba8_with_space(
            device,
            queue,
            name,
            base_mip.width,
            base_mip.height,
            &rgba,
            is_linear,
        );
    }
    upload_rgba8_with_space(device, queue, name, 1, 1, &[255, 0, 255, 255], is_linear)
}

fn upload_rgba8(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    name: &str,
    width: u32,
    height: u32,
    rgba: &[u8],
) -> wgpu::TextureView {
    upload_rgba8_with_space(device, queue, name, width, height, rgba, false)
}

fn upload_rgba8_with_space(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    name: &str,
    width: u32,
    height: u32,
    rgba: &[u8],
    is_linear: bool,
) -> wgpu::TextureView {
    let max_dim = device.limits().max_texture_dimension_2d.max(1);
    let mut w = width.max(1);
    let mut h = height.max(1);
    let expected = (w as usize)
        .checked_mul(h as usize)
        .and_then(|px| px.checked_mul(4));
    if expected != Some(rgba.len()) {
        return upload_rgba8_with_space(device, queue, name, 1, 1, &[255, 0, 255, 255], is_linear);
    }
    let mut owned: Option<Vec<u8>> = None;
    while w > max_dim || h > max_dim {
        let src: &[u8] = owned.as_deref().unwrap_or(rgba);
        let (nw, nh, dst) = downsample_rgba8_box(src, w, h);
        w = nw;
        h = nh;
        owned = Some(dst);
    }
    let mip_level_count = w.max(h).ilog2() + 1;
    let format = if is_linear {
        wgpu::TextureFormat::Rgba8Unorm
    } else {
        wgpu::TextureFormat::Rgba8UnormSrgb
    };
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(name),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });

    let mut cur_w = w;
    let mut cur_h = h;
    let mut mip_owned: Option<Vec<u8>> = owned;
    for level in 0..mip_level_count {
        let bytes: &[u8] = mip_owned.as_deref().unwrap_or(rgba);
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: level,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cur_w * 4),
                rows_per_image: Some(cur_h),
            },
            wgpu::Extent3d {
                width: cur_w,
                height: cur_h,
                depth_or_array_layers: 1,
            },
        );
        if level + 1 < mip_level_count {
            let (nw, nh, next_bytes) = downsample_rgba8_box(bytes, cur_w, cur_h);
            cur_w = nw;
            cur_h = nh;
            mip_owned = Some(next_bytes);
        }
    }
    tex.create_view(&wgpu::TextureViewDescriptor::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csm_texel_snapping_eliminates_subtexel_shadow_swim() {
        let sun_dir = glam::Vec3::new(0.42, 0.78, -0.46).normalize();
        let world_pt = glam::Vec3::new(12.3, 1.5, -7.8);
        let half_ext = SHADOW_CASCADE_HALF_EXTENTS[0];
        let vp_a = compute_shadow_view_proj(glam::Vec3::new(10.0, 0.0, -5.0), sun_dir, half_ext, 180.0, 110.0);
        let vp_b = compute_shadow_view_proj(glam::Vec3::new(11.37, 0.25, -4.19), sun_dir, half_ext, 180.0, 110.0);

        let ndc_a = vp_a.project_point3(world_pt);
        let ndc_b = vp_b.project_point3(world_pt);
        assert!(ndc_a.z > 0.1 && ndc_a.z < 0.9, "depth in range: {}", ndc_a.z);
        assert!(ndc_b.z > 0.1 && ndc_b.z < 0.9, "depth in range: {}", ndc_b.z);

        // Convert NDC [-1..1] to shadow-map texel coordinates [0..2048]; the shift between frames
        // must be an EXACT integer number of texels (fractional part difference < 1e-3).
        let tex_a_x = (ndc_a.x * 0.5 + 0.5) * SHADOW_MAP_SIZE as f32;
        let tex_b_x = (ndc_b.x * 0.5 + 0.5) * SHADOW_MAP_SIZE as f32;
        let tex_a_y = (0.5 - ndc_a.y * 0.5) * SHADOW_MAP_SIZE as f32;
        let tex_b_y = (0.5 - ndc_b.y * 0.5) * SHADOW_MAP_SIZE as f32;
        let dx = (tex_b_x - tex_a_x) - (tex_b_x - tex_a_x).round();
        let dy = (tex_b_y - tex_a_y) - (tex_b_y - tex_a_y).round();
        assert!(dx.abs() < 1e-3, "non-integer texel drift dx={dx}");
        assert!(dy.abs() < 1e-3, "non-integer texel drift dy={dy}");
    }

    #[test]
    fn s5b_l13_downsample_rgba8_box_averages_2x2_and_handles_odd_dimensions() {
        // 4x4 checkerboard of white (255) and black (0) -> 2x2 uniform mid-gray (128).
        let mut src = vec![0u8; 4 * 4 * 4];
        for y in 0..4 {
            for x in 0..4 {
                let c = if (x + y) % 2 == 0 { 255u8 } else { 0u8 };
                let idx = (y * 4 + x) * 4;
                src[idx..idx + 4].copy_from_slice(&[c, c, c, 255]);
            }
        }
        let (w1, h1, m1) = downsample_rgba8_box(&src, 4, 4);
        assert_eq!((w1, h1), (2, 2));
        for px in m1.as_chunks::<4>().0 {
            assert!((127..=128).contains(&px[0]) && px[3] == 255);
        }
        let (w2, h2, m2) = downsample_rgba8_box(&m1, w1, h1);
        assert_eq!((w2, h2), (1, 1));
        assert!((127..=128).contains(&m2[0]));

        // Non-power-of-two 3x1 -> 1x1 without panic.
        let odd = vec![200u8, 100, 50, 255, 100, 200, 150, 255, 0, 0, 0, 255];
        let (wo, ho, mo) = downsample_rgba8_box(&odd, 3, 1);
        assert_eq!((wo, ho), (1, 1));
        assert_eq!(mo.len(), 4);
    }

    #[test]
    fn residual_car_shadow_ring_buffer_and_exact_cook_torrance_0x10001510_0x1007b930() {
        // 1. 5-sample ring buffer (`HedgeHog3D.dll!0x10001510`).
        let mut ring = CarShadowRingBuffer::new();
        ring.prime(1.0);
        assert!((ring.shadow_factor() - 1.0).abs() < 1e-6);
        for _ in 0..3 {
            ring.push(0.5);
        }
        // avg = (1+1+0.5+0.5+0.5)/5 = 0.7 -> (0.7 - 0.5) * 2 = 0.4.
        assert!((ring.shadow_factor() - 0.4).abs() < 1e-5, "got {}", ring.shadow_factor());
        for _ in 0..5 {
            ring.push(0.4);
        }
        assert_eq!(ring.shadow_factor(), 0.0);

        // 2. `0x1007b930` exact `0.95` threshold shadow-attenuation rule.
        assert!((condition_car_shadow_factor(0.8, 1.5) - (0.8 / 1.5)).abs() < 1e-6);
        assert!((condition_car_shadow_factor(0.96, 1.5) - 0.96).abs() < 1e-6);
        assert!((condition_car_shadow_factor(0.8, 0.9) - 0.8).abs() < 1e-6);
        assert_eq!(condition_car_shadow_factor(f32::NAN, 1.5), 1.0);

        // 3. Exact `CarPaint1.vso` vs `CarGlass.vso`/`CarPlastic.vso`/`CarRim.vso` Cook-Torrance parity
        //    at BOTH grazing AND near-normal incidence (Phase 2 M1: glass/plastic/rim cap G at 0.5, not 1.0).
        let paint = eval_retail_cook_torrance_specular(0.95, 0.30, 0.25, 0.90, 1.3, 0.35, 0.8, 0.75, false);
        let glass = eval_retail_cook_torrance_specular(0.95, 0.30, 0.25, 0.90, 1.3, 0.35, 0.8, 0.75, true);
        assert!(paint > 0.0 && paint.is_finite());
        assert!(
            (glass - paint * 0.5).abs() < 1e-5,
            "grazing CarGlass.vso must be exact 0.5x CarPaint1.vso: paint={paint} glass={glass}"
        );
        let paint_normal =
            eval_retail_cook_torrance_specular(0.98, 0.90, 0.88, 0.95, 1.3, 0.35, 0.8, 0.75, false);
        let glass_normal =
            eval_retail_cook_torrance_specular(0.98, 0.90, 0.88, 0.95, 1.3, 0.35, 0.8, 0.75, true);
        assert!(
            (glass_normal - paint_normal * 0.5).abs() < 1e-5,
            "near-normal CarGlass/Plastic/Rim must cap G at 0.5 (0.5x CarPaint): paint={paint_normal} glass={glass_normal}"
        );
    }

    fn make_display_plugin_test_scene() -> SceneData {
        use crate::scene::{DrawSurface, GpuVertex, TextureAsset};
        let mut scene = SceneData::default();
        scene.textures.push(TextureAsset::Rgba8 {
            name: "white".to_string(),
            width: 1,
            height: 1,
            data: vec![255, 255, 255, 255],
        });
        let mut push_box = |cx: f32, cy: f32, cz: f32, half: f32, color: [f32; 4]| {
            let base = scene.vertices.len() as u32;
            let first_index = scene.indices.len() as u32;
            // Front-facing quad facing toward origin (camera at origin looking +Z / ±X)
            let corners = [
                [cx - half, cy - half, cz - half],
                [cx + half, cy - half, cz - half],
                [cx + half, cy + half, cz - half],
                [cx - half, cy + half, cz - half],
                [cx - half, cy - half, cz + half],
                [cx + half, cy - half, cz + half],
                [cx + half, cy + half, cz + half],
                [cx - half, cy + half, cz + half],
            ];
            for pos in corners {
                scene.vertices.push(GpuVertex {
                    position: pos,
                    normal: [0.0, 1.0, 0.0],
                    uv0: [0.5, 0.5],
                    uv1: [0.5, 0.5],
                    uv2: [0.5, 0.5],
                    uv3: [0.5, 0.5],
                    color: [1.0, 1.0, 1.0, 1.0],
                    weights: [1.0, 0.0],
                });
            }
            let tris: [u32; 36] = [
                0, 1, 2, 0, 2, 3, // -Z
                5, 4, 7, 5, 7, 6, // +Z
                4, 0, 3, 4, 3, 7, // -X
                1, 5, 6, 1, 6, 2, // +X
                3, 2, 6, 3, 6, 7, // +Y
                4, 5, 1, 4, 1, 0, // -Y
            ];
            for idx in tris {
                scene.indices.push(base + idx);
            }
            scene.draws.push(DrawSurface {
                first_index,
                index_count: 36,
                vertex_offset: 0,
                tex0: 0,
                base_color: color,
                lit: false,
                layer: RenderLayer::Opaque,
                bounds_center: glam::Vec3::new(cx, cy, cz),
                bounds_min: glam::Vec3::new(cx - half, cy - half, cz - half),
                bounds_max: glam::Vec3::new(cx + half, cy + half, cz + half),
                ..DrawSurface::default()
            });
        };
        // Red cube strictly on Left (-X), Green cube strictly ahead (+Z), Blue cube strictly on Right (+X).
        push_box(-6.0, 0.0, 2.0, 1.6, [1.0, 0.05, 0.05, 1.0]);
        push_box(0.0, 0.0, 5.0, 1.2, [0.05, 1.0, 0.05, 1.0]);
        push_box(6.0, 0.0, 2.0, 1.6, [0.05, 0.15, 1.0, 1.0]);
        scene
    }

    fn count_region_diff(a: &[u8], b: &[u8], w: u32, x0: u32, x1: u32, h: u32) -> usize {
        let mut diffs = 0usize;
        for y in 0..h {
            for x in x0..x1 {
                let i = ((y * w + x) * 4) as usize;
                let dr = (i32::from(a[i]) - i32::from(b[i])).abs();
                let dg = (i32::from(a[i + 1]) - i32::from(b[i + 1])).abs();
                let db = (i32::from(a[i + 2]) - i32::from(b[i + 2])).abs();
                if dr + dg + db > 6 {
                    diffs += 1;
                }
            }
        }
        diffs
    }

    #[test]
    fn display_plugins_triples_3x1_msaa_center_clamp_and_gauger_overlay() {
        let scene = make_display_plugin_test_scene();
        let cam = Camera::look_at(glam::Vec3::ZERO, glam::Vec3::Z, 60.0);

        for msaa in [1u32, 4u32] {
            let mut renderer = Renderer::new_headless_with_config(
                &scene,
                RendererConfig {
                    msaa_samples: msaa,
                    ..RendererConfig::default()
                },
            )
            .expect("headless renderer");

            let (w, h) = (960u32, 240u32);
            let mut t_state = TriplesRenderState {
                enabled: true,
                config: rbr_formats::triples::TriplesConfig::default_triple(320, 240),
                ..Default::default()
            };
            t_state.config.set_half_hz_mode(rbr_formats::triples::TriplesHalfHzMode::Off);
            renderer.set_triples_state(t_state);

            let img_no_gauger = renderer.render_to_rgba8(w, h, &cam).expect("render triples");

            // Verify 3 distinct frustums: Left sees Red cube, Center sees Green cube, Right sees Blue cube.
            let sample_rgb = |img: &[u8], x: u32, y: u32| -> [u8; 3] {
                let i = ((y * w + x) * 4) as usize;
                [img[i], img[i + 1], img[i + 2]]
            };
            let mut left_red = 0usize;
            let mut center_green = 0usize;
            let mut right_blue = 0usize;
            for y in 0..h {
                for x in 0..320 {
                    let [r, g, b] = sample_rgb(&img_no_gauger, x, y);
                    if r > 180 && g < 80 && b < 80 {
                        left_red += 1;
                    }
                }
                for x in 320..640 {
                    let [r, g, b] = sample_rgb(&img_no_gauger, x, y);
                    if g > 180 && r < 80 && b < 80 {
                        center_green += 1;
                    }
                }
                for x in 640..960 {
                    let [r, g, b] = sample_rgb(&img_no_gauger, x, y);
                    if b > 180 && r < 80 && g < 110 {
                        right_blue += 1;
                    }
                }
            }
            assert!(left_red > 100, "msaa={msaa} left viewport must render red cube, got {left_red}");
            assert!(center_green > 100, "msaa={msaa} center viewport must render green cube, got {center_green}");
            assert!(right_blue > 100, "msaa={msaa} right viewport must render blue cube, got {right_blue}");

            // Enable GaugerPlugin overlay: must produce visible pixels strictly inside center [320..640]
            // and ZERO changed pixels in left [0..320] or right [640..960] viewports.
            let mut g_cfg = rbr_formats::gauger::GaugerConfig::default_for_yres(240);
            g_cfg.gauger_scale = 0.65;
            g_cfg.gauger_layout_x = 12.0;
            g_cfg.gauger_layout_y = 12.0;
            g_cfg.background_color = 0xDD10_2030;
            renderer.set_gauger_state(GaugerOverlayState {
                enabled: true,
                test_mode: true,
                preset_name: "Test".to_string(),
                config: g_cfg,
            });
            renderer.set_gauger_telemetry(GaugerTelemetryInput {
                speed_kmh: 132.0,
                rpm: 5800.0,
                gear: 4,
                throttle: 0.9,
                steering: -0.35,
                in_race: true,
                ..Default::default()
            });
            let img_with_gauger = renderer.render_to_rgba8(w, h, &cam).expect("render triples+gauger");
            let diff_left = count_region_diff(&img_no_gauger, &img_with_gauger, w, 0, 320, h);
            let diff_center = count_region_diff(&img_no_gauger, &img_with_gauger, w, 320, 640, h);
            let diff_right = count_region_diff(&img_no_gauger, &img_with_gauger, w, 640, 960, h);
            assert_eq!(diff_left, 0, "msaa={msaa} Gauger must not bleed into left monitor");
            assert!(diff_center > 500, "msaa={msaa} Gauger must render visibly on center monitor, diff={diff_center}");
            assert_eq!(diff_right, 0, "msaa={msaa} Gauger must not bleed into right monitor");

            // `reload_scene` must preserve zero-rebuild stability in Triples mode.
            renderer.reload_scene(&scene);
            let img_after_reload = renderer.render_to_rgba8(w, h, &cam).expect("render post-reload");
            assert_eq!(
                count_region_diff(&img_with_gauger, &img_after_reload, w, 0, w, h),
                0,
                "msaa={msaa} reload_scene must produce identical triple-screen frame"
            );
        }
    }

    #[test]
    fn display_plugins_vr_sbs_parallax_floating_quad_mirror_crop_and_zero_delta_off() {
        let scene = make_display_plugin_test_scene();
        let cam = Camera::look_at(glam::Vec3::ZERO, glam::Vec3::Z, 60.0);
        let mut renderer = Renderer::new_headless(&scene).expect("headless renderer");
        let (w, h) = (640u32, 240u32);

        // 1. VR Off baseline: lazy VR overlay target must NOT be allocated (`0 B` VRAM).
        assert!(!renderer.has_vr_overlay_target_allocated());
        let baseline_off = renderer.render_to_rgba8(w, h, &cam).expect("baseline off");
        assert!(!renderer.has_vr_overlay_target_allocated());

        // 2. SideBySide with IPD = 0 -> left half and right half must be identical.
        renderer.set_vr_state(VrRenderState {
            output_mode: crate::vr::VrOutputMode::SideBySide,
            ipd_m: 0.0,
            fov_x_deg: 80.0,
            ..Default::default()
        });
        let sbs_zero_ipd = renderer.render_to_rgba8(w, h, &cam).expect("sbs ipd=0");
        let mut eye_diff_zero = 0usize;
        for y in 0..h {
            for x in 0..(w / 2) {
                let il = ((y * w + x) * 4) as usize;
                let ir = ((y * w + x + w / 2) * 4) as usize;
                let d = (i32::from(sbs_zero_ipd[il]) - i32::from(sbs_zero_ipd[ir])).abs()
                    + (i32::from(sbs_zero_ipd[il + 1]) - i32::from(sbs_zero_ipd[ir + 1])).abs()
                    + (i32::from(sbs_zero_ipd[il + 2]) - i32::from(sbs_zero_ipd[ir + 2])).abs();
                if d > 4 {
                    eye_diff_zero += 1;
                }
            }
        }
        assert_eq!(eye_diff_zero, 0, "IPD=0 symmetric SBS halves must match identically");

        // 3. SideBySide with non-zero IPD (0.12 m) -> horizontal parallax diverges left vs right halves.
        renderer.vr_state_mut().ipd_m = 0.12;
        let sbs_stereo = renderer.render_to_rgba8(w, h, &cam).expect("sbs stereo");
        let mut eye_diff_stereo = 0usize;
        for y in 0..h {
            for x in 0..(w / 2) {
                let il = ((y * w + x) * 4) as usize;
                let ir = ((y * w + x + w / 2) * 4) as usize;
                let d = (i32::from(sbs_stereo[il]) - i32::from(sbs_stereo[ir])).abs()
                    + (i32::from(sbs_stereo[il + 1]) - i32::from(sbs_stereo[ir + 1])).abs()
                    + (i32::from(sbs_stereo[il + 2]) - i32::from(sbs_stereo[ir + 2])).abs();
                if d > 8 {
                    eye_diff_stereo += 1;
                }
            }
        }
        assert!(
            eye_diff_stereo > 80,
            "non-zero IPD must produce stereo parallax between left & right eyes, diff={eye_diff_stereo}"
        );

        // 4. Floating 3D overlayQuad: enabling Gauger in SBS allocates lazy overlay target and
        //    draws HUD pixels inside BOTH left and right eye halves.
        let mut g_cfg = rbr_formats::gauger::GaugerConfig::default_for_yres(240);
        g_cfg.gauger_scale = 0.8;
        g_cfg.gauger_layout_x = 10.0;
        g_cfg.gauger_layout_y = 10.0;
        g_cfg.background_color = 0xEE18_1828;
        renderer.set_gauger_state(GaugerOverlayState {
            enabled: true,
            test_mode: true,
            preset_name: "VrQuadTest".to_string(),
            config: g_cfg,
        });
        let sbs_with_quad = renderer.render_to_rgba8(w, h, &cam).expect("sbs+quad");
        assert!(renderer.has_vr_overlay_target_allocated());
        let q_diff_l = count_region_diff(&sbs_stereo, &sbs_with_quad, w, 0, w / 2, h);
        let q_diff_r = count_region_diff(&sbs_stereo, &sbs_with_quad, w, w / 2, w, h);
        assert!(q_diff_l > 200, "floating 3D quad must appear in left eye, diff={q_diff_l}");
        assert!(q_diff_r > 200, "floating 3D quad must appear in right eye, diff={q_diff_r}");

        // 5. DesktopMirrorCrop: 50% center crop zooms in vs 100% full eye.
        renderer.set_gauger_state(GaugerOverlayState::default());
        let mut vr_mirror = VrRenderState {
            output_mode: crate::vr::VrOutputMode::LeftEyeMirror,
            ..Default::default()
        };
        vr_mirror.config.desktop_window_size = 100;
        vr_mirror.config.desktop_window_offset_x = 0;
        vr_mirror.config.desktop_window_offset_y = 0;
        renderer.set_vr_state(vr_mirror.clone());
        let mirror_full = renderer.render_to_rgba8(w, h, &cam).expect("mirror 100%");
        vr_mirror.config.desktop_window_size = 50;
        vr_mirror.config.desktop_window_offset_x = 25;
        vr_mirror.config.desktop_window_offset_y = 25;
        renderer.set_vr_state(vr_mirror);
        let mirror_crop = renderer.render_to_rgba8(w, h, &cam).expect("mirror 50%");
        assert!(
            count_region_diff(&mirror_full, &mirror_crop, w, 0, w, h) > 500,
            "DesktopMirrorCrop 50% must zoom into center sub-rect"
        );

        // 6. Turning VR Off releases lazy texture and matches Stage A baseline with 0-pixel delta.
        renderer.set_vr_state(VrRenderState::default());
        assert!(!renderer.has_vr_overlay_target_allocated());
        let back_to_off = renderer.render_to_rgba8(w, h, &cam).expect("back to off");
        assert_eq!(
            count_region_diff(&baseline_off, &back_to_off, w, 0, w, h),
            0,
            "VR Off must restore byte-identical Stage A baseline"
        );

        // 7. `renderParticles = false` suppresses world particles in race while honoring
        //    `alwaysRenderParticlesInReplay` in replay (never suppressing WindscreenRenderer).
        let mut p_vr = VrRenderState {
            output_mode: crate::vr::VrOutputMode::SideBySide,
            is_replay: false,
            ..Default::default()
        };
        p_vr.config.render_particles = false;
        p_vr.config.always_render_particles_in_replay = true;
        assert!(!p_vr.allows_world_particles());
        p_vr.is_replay = true;
        assert!(p_vr.allows_world_particles());

        // 8. VR SBS loading screen must render onto the floating 3D `menu_quad` inside BOTH eye
        //    halves when `draw_loading_screen = true`, and stay blank when `false` (`VR-M5`).
        let mut vr_load = VrRenderState {
            output_mode: crate::vr::VrOutputMode::SideBySide,
            ..Default::default()
        };
        vr_load.config.draw_loading_screen = false;
        renderer.set_vr_state(vr_load.clone());
        renderer.set_loading(Some(crate::hud::LoadingOverlayState {
            mode_label: "SINGLE STAGE".to_string(),
            stage_name: "VR Loading Stage".to_string(),
            car_name: "Impreza".to_string(),
            condition_label: "CLEAR".to_string(),
            phase_label: "Loading geometry".to_string(),
            progress_01: 0.5,
            elapsed_s: 1.0,
            cancellable: false,
            tip_text: "VR loading hint".to_string(),
        }));
        let load_suppressed = renderer.render_to_rgba8(w, h, &cam).expect("vr load suppressed");
        vr_load.config.draw_loading_screen = true;
        renderer.set_vr_state(vr_load);
        let load_shown = renderer.render_to_rgba8(w, h, &cam).expect("vr load shown");
        let load_diff_l = count_region_diff(&load_suppressed, &load_shown, w, 0, w / 2, h);
        let load_diff_r = count_region_diff(&load_suppressed, &load_shown, w, w / 2, w, h);
        assert!(
            load_diff_l > 200 && load_diff_r > 200,
            "VR SBS loading screen must render in both left ({load_diff_l}) and right ({load_diff_r}) eyes"
        );
        renderer.set_loading(None);
        renderer.set_vr_state(VrRenderState::default());

        // 9. `VrOutputMode::BonnetMirror` forces exterior shell visibility even when
        //    `cockpit_interior_mode = true` (`VR-R2-M3`).
        let mut ext_scene = make_display_plugin_test_scene();
        ext_scene.draws[1].car_view_scope = CarViewScope::ExteriorOnly; // Green cube = exterior hood
        ext_scene.draws[0].car_view_scope = CarViewScope::InteriorOnly; // Marks scene as having interior draws
        let mut ext_renderer = Renderer::new_headless(&ext_scene).expect("ext headless renderer");
        ext_renderer.set_cockpit_interior_mode(true);
        ext_renderer.set_hide_driver_in_cockpit(true);
        let cockpit_img = ext_renderer
            .render_to_rgba8(w, h, &cam)
            .expect("cockpit culls ExteriorOnly");
        ext_renderer.set_vr_state(VrRenderState {
            output_mode: VrOutputMode::BonnetMirror,
            bonnet_camera: Some(cam),
            ..Default::default()
        });
        let bonnet_img = ext_renderer
            .render_to_rgba8(w, h, &cam)
            .expect("bonnet mirror shows ExteriorOnly");
        let count_green = |img: &[u8]| -> usize {
            (0..(w * h) as usize)
                .filter(|&i| img[i * 4 + 1] > 180 && img[i * 4] < 80 && img[i * 4 + 2] < 80)
                .count()
        };
        assert_eq!(
            count_green(&cockpit_img),
            0,
            "cockpit_interior_mode=true must cull ExteriorOnly hood"
        );
        assert!(
            count_green(&bonnet_img) > 100,
            "BonnetMirror must render ExteriorOnly hood even while cockpit_interior_mode=true"
        );
    }

    #[test]
    fn display_plugins_triples_half_hz_skips_draws_retains_side_and_multiview_post_sun() {
        let scene = make_display_plugin_test_scene();
        let cam = Camera::look_at(glam::Vec3::ZERO, glam::Vec3::Z, 60.0);
        let (w, h) = (960u32, 240u32);

        for msaa in [1u32, 4u32] {
            let mut renderer = Renderer::new_headless_with_config(
                &scene,
                RendererConfig {
                    msaa_samples: msaa,
                    ..RendererConfig::default()
                },
            )
            .expect("headless renderer");

            let mut t_state = TriplesRenderState {
                enabled: true,
                config: rbr_formats::triples::TriplesConfig::default_triple(320, 240),
                ..Default::default()
            };
            t_state
                .config
                .set_half_hz_mode(rbr_formats::triples::TriplesHalfHzMode::Off);
            renderer.set_triples_state(t_state.clone());
            let _ = renderer.render_to_rgba8(w, h, &cam).expect("full hz");
            assert!(
                !renderer.has_triples_half_hz_allocated(),
                "msaa={msaa} half_hz Off must allocate 0 B retention targets"
            );
            let full_draws = renderer.last_frame_stats().main_draws_submitted;

            // Turn half_hz On: frame 0 primes both sides (full draws), frames 1 & 2 skip
            // alternating side views (`main_draws_submitted < full_draws`) while retaining non-black
            // Red (left) and Blue (right) cube pixels on every frame!
            t_state
                .config
                .set_half_hz_mode(rbr_formats::triples::TriplesHalfHzMode::On);
            renderer.set_triples_state(t_state);

            let f0 = renderer.render_to_rgba8(w, h, &cam).expect("half_hz f0");
            assert!(renderer.has_triples_half_hz_allocated());
            let f0_draws = renderer.last_frame_stats().main_draws_submitted;
            assert_eq!(f0_draws, full_draws, "msaa={msaa} priming frame renders all 3 views");

            let f1 = renderer.render_to_rgba8(w, h, &cam).expect("half_hz f1");
            let f1_draws = renderer.last_frame_stats().main_draws_submitted;
            let f2 = renderer.render_to_rgba8(w, h, &cam).expect("half_hz f2");
            let f2_draws = renderer.last_frame_stats().main_draws_submitted;
            assert!(
                f1_draws < full_draws && f2_draws < full_draws,
                "msaa={msaa} half_hz must skip alternating side draws: full={full_draws}, f1={f1_draws}, f2={f2_draws}"
            );

            // Verify left Red and right Blue remain visible on both skipped frames (`f1` skips Left, `f2` skips Right).
            for (label, img) in [("f0", &f0), ("f1", &f1), ("f2", &f2)] {
                let mut left_red = 0usize;
                let mut right_blue = 0usize;
                for y in 0..h {
                    for x in 0..320 {
                        let i = ((y * w + x) * 4) as usize;
                        if img[i] > 180 && img[i + 1] < 80 && img[i + 2] < 80 {
                            left_red += 1;
                        }
                    }
                    for x in 640..960 {
                        let i = ((y * w + x) * 4) as usize;
                        if img[i + 2] > 180 && img[i] < 80 && img[i + 1] < 110 {
                            right_blue += 1;
                        }
                    }
                }
                assert!(
                    left_red > 100 && right_blue > 100,
                    "msaa={msaa} {label} half_hz must preserve retained side pixels (left_red={left_red}, right_blue={right_blue})"
                );
            }

            // Also smoke-test WarpSpeed post-processing + SunFlareRenderer in multi-view MSAA 4×.
            renderer.set_image_filter(crate::post_process::RetailImageFilter::WarpSpeed);
            renderer.set_image_filter_speed_mps(45.0);
            renderer.set_sun_flares_enabled(true);
            let pp_img = renderer.render_to_rgba8(w, h, &cam).expect("triples half_hz + warpspeed + sun");
            assert_eq!(pp_img.len(), (w * h * 4) as usize);

            // Disabling Triples releases the lazy half-Hz cache.
            renderer.set_triples_state(TriplesRenderState::default());
            assert!(!renderer.has_triples_half_hz_allocated());
        }
    }
}
