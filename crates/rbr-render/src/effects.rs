//! Real-time dynamic tyre skidmarks and surface-aware dust, gravel, snow, water, and smoke
//! particles rendered via preallocated `wgpu` dynamic vertex/index buffers.
//!
//! Provenance: rbr_sse_non4gb:0x0049bf90, rbr_sse_non4gb:0x0049c170, rbr_sse_non4gb:0x004a9e60, rbr_sse_non4gb:0x004ef680, rbr_sse_non4gb:0x00518610, rbr_sse_non4gb:0x00518cf0, rbr_sse_non4gb:0x005da450, rbr_sse_non4gb:0x005de140, rbr_sse_non4gb:0x005dea10, rbr_sse_non4gb:0x005df570, rbr_sse_non4gb:0x005df5f0, rbr_sse_non4gb:0x005e2850, rbr_sse_non4gb:0x005e3050, rbr_sse_non4gb:0x005e9010, rbr_sse_non4gb:0x005e9120, rbr_sse_non4gb:0x005ea3c0, rbr_sse_non4gb:0x005ea720, rbr_sse_non4gb:0x005ed100, rbr_sse_non4gb:0x005ee360, rbr_sse_non4gb:0x005f05e0, rbr_sse_non4gb:0x005f0de0, ngp_dll:0x1003a210, ngp_dll:0x1003b2b0, ngp_dll:0x1003b570, hedgehog3d_dll:0x100152d0, hedgehog3d_dll:0x10018b00, hedgehog3d_dll:0x10019000, hedgehog3d_dll:0x10019280, hedgehog3d_dll:0x10019560

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec2, Vec3};
use rbr_formats::ini::{
    ParticleSystemIni, PrecipEmitterConfig, PsDampingSignalHandler, PsEmitterClassDef,
    PsEmitterDef, PsParticleClassDef, PsSignalHandler, SkidmarkPreset, TrackWindConfig,
};

use crate::camera::Camera;
use crate::particle_atlas::{PARTICLE_LAYER_SIZE, ShippedSpriteAtlases};

const MAX_SKID_SEGMENTS: usize = 1600;
const MAX_PARTICLES: usize = 1024;
const MAX_PARTICLE_QUADS: usize = MAX_PARTICLES;
/// Dedicated quad capacity for car roof whip antennas (`HedgeHog3D.dll!0x10019000`: 3 quads/chain,
/// up to 21 chains = 63 quads), rendered independently of `ParticleQuality` and VR particle gates.
const MAX_ANTENNA_QUADS: usize = 64;
const MAX_PRECIP_PARTICLES: usize = 1200;
/// Retail 8 twin-curtain 3D water-crossing splash ribbons (`4 wheels × 2 sides`, `RBR!0x005efa34`).
const SPLASH_SHEET_COUNT: usize = 8;
const SPLASH_RING_SLICES: usize = 64;
const SPLASH_VERTS_PER_SLICE: usize = 6;
const MAX_SPLASH_VERTS: usize = SPLASH_SHEET_COUNT * SPLASH_RING_SLICES * SPLASH_VERTS_PER_SLICE;
const MAX_SPLASH_INDICES: usize =
    SPLASH_SHEET_COUNT * (SPLASH_RING_SLICES - 1) * (SPLASH_VERTS_PER_SLICE - 1) * 6;
const SPLASH_PUSH_CADENCE_S: f32 = 0.05;
const SPLASH_MAX_AGE_S: f32 = 0.60;
const SPLASH_CURTAIN_WIDTH_S: f32 = 0.30;
const SPLASH_GRAVITY: f32 = -20.81;

/// Physical surface classification driving skidmark appearance and wheel-spray particle visuals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EffectSurfaceKind {
    Tarmac,
    Gravel,
    Dirt,
    Snow,
    Grass,
    Water,
}

/// Retail + NGP 7.5 skidmark preset table (`CParticleSystem+0x410/+0x414/+0x518`,
/// `ngp_dll:0x10038ba0`, `rbr_sse_non4gb:0x005e30d0..0x005e3467`).
///
/// Guarantees every drivable NGP surface category (`0..=5`) maps to an authentic
/// [`SkidmarkPreset`] even when a stage `Maps/PS_*.ini` omits presets (such as
/// `Maps/PS_MontBlanc_LOW.ini`).
///
/// Provenance: ngp_dll:0x10038ba0, rbr_sse_non4gb:0x005e30d0
#[derive(Debug, Clone)]
pub struct SkidmarkTable {
    pub presets: Vec<SkidmarkPreset>,
    /// 256-entry material-ID -> skidmark preset material-ID alias table (`CParticleSystem+0x518`).
    pub alias_lut: [u8; 256],
    /// 256-entry material-ID -> signal-handler material-ID alias table (`; Material Aliases`,
    /// `rbr_sse_non4gb:0x005dffd0` `0x5e1984..0x5e1b84`, distinct from `alias_lut`).
    pub material_alias_lut: [u8; 256],
    /// Resolved material ID per `SurfaceType 0..=5` (`0=Rough, 1=Gravel, 2=Tarmac, 3=Snow, 4=Dirt, 5=Grass`).
    cat_mat_id: [Option<u8>; 6],
    /// Stage `Maps/PS_*.ini` `; Signal Handlers` (`RBR!0x005ddba0`, `0x005ddc60`).
    pub signal_handlers: Vec<PsSignalHandler>,
    /// Stage `Maps/PS_*.ini` `; Particle Classes` (`rbr_sse_non4gb:0x005dffd0`, `0x005dfb50`).
    pub particle_classes: Vec<PsParticleClassDef>,
    /// Stage `Maps/PS_*.ini` `; Emittor Classes` (`rbr_sse_non4gb:0x005dffd0`).
    pub emitter_classes: Vec<PsEmitterClassDef>,
    /// Stage `Maps/PS_*.ini` `; Emittors` (`rbr_sse_non4gb:0x005dffd0`).
    pub emitters: Vec<PsEmitterDef>,
    /// Stage `Maps/PS_*.ini` `; Damping Signal Handlers` (`rbr_sse_non4gb:0x005dffd0`).
    pub damping_signal_handlers: Vec<PsDampingSignalHandler>,
}

impl SkidmarkTable {
    /// Exact 6 fallback `CSkidmarkPreset` rows synthesized by `ngp_dll:0x10038ba0` for
    /// `SurfaceType` `0..=5` (`0=RoughOrUndefined`, `1=Gravel`, `2=Tarmac`, `3=Snow`, `4=Dirt`, `5=Grass`).
    ///
    /// Provenance: ngp_dll:0x10038ba0
    #[must_use]
    pub const fn ngp_fallback_presets() -> [SkidmarkPreset; 6] {
        [
            // 0 = RoughOrUndefined -> mat 0x81 (129)
            SkidmarkPreset {
                material_id: 0x81,
                texture_index: 5,
                rgb: [1.0, 1.0, 1.0],
                size_modifier: 2.0,
                flush_interval_s: 0.4,
                general_add: 0.100,
                rubber_reduction: 0.0,
                rubber_multiplier: 0.1,
                depth_reduction: 0.0,
                depth_multiplier: 0.0,
                dirt_reduction: 0.0,
                dirt_multiplier: 0.1,
            },
            // 1 = Gravel -> mat 0x11 (17)
            SkidmarkPreset {
                material_id: 0x11,
                texture_index: 7,
                rgb: [0.73, 0.58, 0.57],
                size_modifier: 2.0,
                flush_interval_s: 0.4,
                general_add: 0.040,
                rubber_reduction: 0.0,
                rubber_multiplier: 0.1,
                depth_reduction: 0.0,
                depth_multiplier: 0.0,
                dirt_reduction: 0.0,
                dirt_multiplier: 0.1,
            },
            // 2 = Tarmac -> mat 0x25 (37)
            SkidmarkPreset {
                material_id: 0x25,
                texture_index: 3,
                rgb: [0.31, 0.31, 0.31],
                size_modifier: 1.6,
                flush_interval_s: 0.3,
                general_add: 0.000,
                rubber_reduction: 0.0,
                rubber_multiplier: 0.2,
                depth_reduction: 0.0,
                depth_multiplier: 0.0,
                dirt_reduction: -0.5,
                dirt_multiplier: 0.2,
            },
            // 3 = Snow -> mat 0x67 (103)
            SkidmarkPreset {
                material_id: 0x67,
                texture_index: 7,
                rgb: [1.0, 1.0, 1.0],
                size_modifier: 1.8,
                flush_interval_s: 0.4,
                general_add: 0.075,
                rubber_reduction: 0.0,
                rubber_multiplier: 0.0,
                depth_reduction: 0.0,
                depth_multiplier: 0.0,
                dirt_reduction: 0.0,
                dirt_multiplier: 0.0,
            },
            // 4 = Dirt -> mat 0x85 (133)
            SkidmarkPreset {
                material_id: 0x85,
                texture_index: 7,
                rgb: [0.73, 0.58, 0.57],
                size_modifier: 2.0,
                flush_interval_s: 0.4,
                general_add: 0.040,
                rubber_reduction: 0.0,
                rubber_multiplier: 0.1,
                depth_reduction: 0.0,
                depth_multiplier: 0.0,
                dirt_reduction: 0.0,
                dirt_multiplier: 0.1,
            },
            // 5 = Grass -> mat 0x69 (105)
            SkidmarkPreset {
                material_id: 0x69,
                texture_index: 5,
                rgb: [1.0, 1.0, 1.0],
                size_modifier: 2.0,
                flush_interval_s: 0.4,
                general_add: 0.100,
                rubber_reduction: 0.0,
                rubber_multiplier: 0.1,
                depth_reduction: 0.0,
                depth_multiplier: 0.0,
                dirt_reduction: 0.0,
                dirt_multiplier: 0.1,
            },
        ]
    }

    /// Builds a [`SkidmarkTable`] from a stage `Maps/PS_*.ini` and applies NGP 7.5's exact
    /// 6-category fallback synthesis and 256-entry alias rewrite (`ngp_dll:0x10038ba0`,
    /// `0x100395b0..0x100396b9`).
    ///
    /// `material_meta` lists `(material_id, surface_type_0_to_5, is_drivable)` entries from
    /// `SurfaceDatabase` (where `is_drivable = (flags & 1) != 0` per `ngp_dll:0x10038d6e`).
    #[must_use]
    pub fn from_particle_system_ini(
        ini: &ParticleSystemIni,
        material_meta: &[(u8, u8, bool)],
    ) -> Self {
        let mut presets = ini.skidmarks.clone();
        let mut alias_lut = ini.skidmark_alias_lut;

        let mut meta_by_id: [(u8, bool); 256] = [(0, false); 256];
        for &(mat_id, stype, drivable) in material_meta {
            meta_by_id[mat_id as usize] = (stype.min(5), drivable);
        }

        // Record first existing preset per SurfaceType 0..=5.
        let mut cat_mat_id: [Option<u8>; 6] = [None; 6];
        for p in &presets {
            if let Ok(mid) = u8::try_from(p.material_id) {
                let stype = meta_by_id[mid as usize].0 as usize;
                if stype < 6 && cat_mat_id[stype].is_none() {
                    cat_mat_id[stype] = Some(mid);
                }
            }
        }

        // Synthesize missing category fallbacks (`ngp_dll:0x10038ba0`).
        let fallbacks = Self::ngp_fallback_presets();
        for (cat, fb) in fallbacks.iter().enumerate() {
            if cat_mat_id[cat].is_none() {
                if !presets.iter().any(|p| p.material_id == fb.material_id) {
                    presets.push(*fb);
                }
                cat_mat_id[cat] = Some(fb.material_id as u8);
            }
        }

        // Rewrite unmapped drivable materials (`flags & 1`) in `alias_lut[0..256]`,
        // querying material metadata for `target = alias_lut[i]` (`ngp_dll:0x100395b0..0x100396b9`).
        for slot in &mut alias_lut {
            let target = *slot;
            let mapped = presets.iter().any(|p| p.material_id == u32::from(target));
            if !mapped {
                let (stype, drivable) = meta_by_id[target as usize];
                if drivable
                    && let Some(fb_id) = cat_mat_id[stype as usize]
                {
                    *slot = fb_id;
                }
            }
        }

        Self {
            presets,
            alias_lut,
            material_alias_lut: ini.material_alias_lut,
            cat_mat_id,
            signal_handlers: ini.signal_handlers.clone(),
            particle_classes: ini.particle_classes.clone(),
            emitter_classes: ini.emitter_classes.clone(),
            emitters: ini.emitters.clone(),
            damping_signal_handlers: ini.damping_signal_handlers.clone(),
        }
    }

    #[must_use]
    pub fn lookup_material(&self, material_id: u8) -> Option<&SkidmarkPreset> {
        let resolved = u32::from(self.alias_lut[material_id as usize]);
        self.presets.iter().find(|p| p.material_id == resolved)
    }

    /// Resolves `; Signal Handlers` through `; Material Aliases` (`material_alias_lut`,
    /// `RBR!0x005e1984..0x005e1b84`), distinct from `; Skidmark Aliases`.
    #[must_use]
    pub fn lookup_signal_handler(&self, material_id: u8) -> Option<&PsSignalHandler> {
        let resolved = u32::from(self.material_alias_lut[material_id as usize]);
        self.signal_handlers
            .iter()
            .find(|h| h.material_id == u32::from(material_id) || h.material_id == resolved)
    }

    /// Resolves an emitter name (`PsSignalHandler::emitter_name`) to its authored
    /// `; Particle Classes` descriptor (`rbr_sse_non4gb:0x005dffd0`, `0x005dfb50`).
    #[must_use]
    pub fn lookup_particle_class_for_emitter(&self, emitter_name: &str) -> Option<&PsParticleClassDef> {
        let em = self
            .emitters
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(emitter_name))?;
        let ec = self
            .emitter_classes
            .iter()
            .find(|c| c.name.eq_ignore_ascii_case(&em.class_name))?;
        let pc_name = ec.particle_class_names.first()?;
        self.particle_classes
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(pc_name))
    }

    #[must_use]
    pub fn lookup_surface(&self, surface: EffectSurfaceKind) -> Option<&SkidmarkPreset> {
        let (cat, fb_id) = match surface {
            EffectSurfaceKind::Gravel => (1usize, 0x11u32),
            EffectSurfaceKind::Tarmac => (2, 0x25u32),
            EffectSurfaceKind::Snow => (3, 0x67u32),
            EffectSurfaceKind::Dirt => (4, 0x85u32),
            EffectSurfaceKind::Grass => (5, 0x69u32),
            EffectSurfaceKind::Water => (0, 0x81u32),
        };
        let target_id = self.cat_mat_id[cat].map_or(fb_id, u32::from);
        self.presets
            .iter()
            .find(|p| p.material_id == target_id)
            .or_else(|| self.presets.iter().find(|p| p.material_id == fb_id))
    }
}

/// Evaluates retail `Maps/PS_*.ini` `; Signal Handlers` raw signed equalized wheel spray state
/// (`RBR!0x005ddba0`, `0x005ddc60`, `0x005ddd32..0x005ddec6`):
/// clamps `raw` against `handler.limit` unconditionally, lerps `prev_rate` by `equalization`,
/// and preserves negative state across ticks (retail stores signed `next` into `[esi+0xcc]` and
/// skips emission when `next <= 0.0` without zeroing stored hysteresis).
///
/// Provenance: rbr_sse_non4gb:0x005ddba0, rbr_sse_non4gb:0x005ddc60
#[must_use]
pub fn eval_ps_signal_handler_state(
    handler: &PsSignalHandler,
    mass_flow: f32,
    smoke_flow: f32,
    wheel_speed: f32,
    prev_rate: f32,
) -> f32 {
    let raw = (mass_flow + handler.mass_flow_reduction) * handler.mass_flow_modifier
        + (smoke_flow + handler.smoke_flow_reduction) * handler.smoke_flow_modifier
        + (wheel_speed + handler.speed_reduction) * handler.speed_modifier;
    let upper_clamped = raw.min(handler.limit);
    let next = prev_rate + (upper_clamped - prev_rate) * handler.equalization.clamp(0.0, 1.0);
    if next.is_finite() { next } else { 0.0 }
}

/// Evaluates retail `Maps/PS_*.ini` `; Signal Handlers` emitted wheel spray rate (`>= 0.0`,
/// `RBR!0x005ddba0`, `0x005ddc60`).
///
/// Provenance: rbr_sse_non4gb:0x005ddba0, rbr_sse_non4gb:0x005ddc60
#[must_use]
pub fn eval_ps_signal_handler_rate(
    handler: &PsSignalHandler,
    mass_flow: f32,
    smoke_flow: f32,
    wheel_speed: f32,
    prev_rate: f32,
) -> f32 {
    eval_ps_signal_handler_state(handler, mass_flow, smoke_flow, wheel_speed, prev_rate).max(0.0)
}

/// Stage-authored DLS Section-4 particle emitter descriptor (`RBR!0x005e96f0`, `0x005e9490`).
///
/// Provenance: rbr_sse_non4gb:0x005e96f0, rbr_sse_non4gb:0x005e9490, rbr_sse_non4gb:0x005d9360
#[derive(Debug, Clone)]
pub struct DlsStageEmitterSpec {
    pub name: String,
    pub pos_render: Vec3,
    pub max_dist_sq: f32,
    pub rate_hz: f32,
    pub lifetime_s: f32,
    pub size_start: f32,
    pub size_end: f32,
    pub color: [f32; 3],
    pub base_alpha: f32,
    /// Wind affector strength from `Maps/PS_*.ini` (`RBR!0x005d8b00`, default `0.45`).
    pub wind_strength: f32,
    /// Per-class particle mass (`RBR!0x005d8b00`, default `1.0`).
    pub particle_mass: f32,
}

#[derive(Debug, Clone)]
struct DlsStageEmitterSlot {
    spec: DlsStageEmitterSpec,
    active: bool,
    gain: f32,
    emit_accum: f32,
}

const MAX_DLS_STAGE_EMITTERS: usize = 64;

/// Per-wheel live contact & slip telemetry submitted each frame to [`crate::Renderer::update_effects`].
#[derive(Debug, Clone, Copy)]
pub struct WheelEffectInput {
    pub grounded: bool,
    /// Contact patch world position in LH Y-up render space.
    pub contact_pos: Vec3,
    /// Contact surface normal in LH Y-up render space.
    pub contact_normal: Vec3,
    /// Particle emitter origin in LH Y-up render space (from `<car>.ini` `[Point_dirtspray_*]` or contact patch).
    pub spray_origin: Vec3,
    /// Wheel / vehicle horizontal velocity in LH Y-up render space (m/s).
    pub velocity: Vec3,
    /// Signed longitudinal slip ratio (`-1..1`).
    pub slip_ratio: f32,
    /// Signed slip angle (radians).
    pub slip_angle: f32,
    /// Vertical normal load on contact patch (N).
    pub normal_load: f32,
    /// Effective tyre tread width (m).
    pub tyre_width: f32,
    /// Surface category under this wheel.
    pub surface: EffectSurfaceKind,
    /// Optional contacted stage `.mat` material ID (`0..=255`) for `SkidmarkTable::lookup_material`
    /// (`ngp_dll:0x10038ba0` 256-entry alias LUT).
    pub material_id: Option<u8>,
    /// Water ford immersion depth (m; `> 0.03` forces water splash plumes).
    pub water_depth_m: f32,
    /// Retail `CSigTireParticles` skidmark alpha channels (`RBR!0x005e3143..0x005e3184`):
    /// rubber wear (`+0x80`), loose surface depth (`+0x90`), and loose dirt flow (`+0x94`).
    pub rubber_wear: f32,
    pub loose_depth: f32,
    pub dirt_flow: f32,
}

impl Default for WheelEffectInput {
    fn default() -> Self {
        Self {
            grounded: false,
            contact_pos: Vec3::ZERO,
            contact_normal: Vec3::Y,
            spray_origin: Vec3::ZERO,
            velocity: Vec3::ZERO,
            slip_ratio: 0.0,
            slip_angle: 0.0,
            normal_load: 0.0,
            tyre_width: 0.22,
            surface: EffectSurfaceKind::Tarmac,
            material_id: None,
            water_depth_m: 0.0,
            rubber_wear: 0.0,
            loose_depth: 0.0,
            dirt_flow: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct EffectVertex {
    position: [f32; 3],
    uv: [f32; 2],
    color: [f32; 4],
    params: [f32; 2],
}

impl EffectVertex {
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![
            0 => Float32x3,
            1 => Float32x2,
            2 => Float32x4,
            3 => Float32x2,
        ],
    };
}

#[derive(Debug, Clone, Copy)]
struct SkidAnchor {
    pos: Vec3,
    right: Vec3,
    color: [f32; 3],
    alpha: f32,
    v_acc: f32,
    /// Seconds accumulated since last skidmark quad flush (`RBR!0x005e2a30`, `0x005e333d`).
    elapsed_s: f32,
}

#[derive(Debug, Clone, Copy)]
struct SkidQuad {
    v: [EffectVertex; 4],
}

#[derive(Debug, Clone, Copy)]
struct Particle {
    pos: Vec3,
    vel: Vec3,
    age: f32,
    lifetime: f32,
    size_start: f32,
    size_end: f32,
    color: [f32; 3],
    base_alpha: f32,
    gravity: f32,
    drag: f32,
    mode: f32,
    seed: f32,
    /// Optional ground plane height (`RBR!0x005e2d60`): debris shards stop cleanly on ground hit.
    stop_y: Option<f32>,
    /// Particle mass for retail wind affector type 4 (`alpha = clamp(strength * dt / mass, 0, 1)`, `0x005d8b00`).
    mass: f32,
    /// Wind affector strength (`RBR!0x005d8b00`).
    wind_strength: f32,
}

/// Retail 4-node dynamic roof whip antenna spring-damper (`HedgeHog3D.dll!0x10018b00`/`0x10019280`).
#[derive(Debug, Clone)]
struct AntennaWhipState {
    rest: [Vec3; 4],
    pos: [Vec3; 4],
    vel: [Vec3; 4],
}

impl AntennaWhipState {
    fn new(rest: [Vec3; 4]) -> Self {
        Self {
            rest,
            pos: rest,
            vel: [Vec3::ZERO; 4],
        }
    }

    fn reset(&mut self) {
        self.pos = self.rest;
        self.vel = [Vec3::ZERO; 4];
    }

    /// Exact `HedgeHog3D.dll!0x10019280` 4-node XZ spring-damper step:
    /// node 0 pinned, impulse `accel_local.xz * 0.02` weighted `(1.0, 2.75, 4.25)`,
    /// `pos -= 0.1 * disp`, `vel -= 0.4 * disp`.
    fn step_local_accel(&mut self, accel_local: Vec3) {
        let imp_x = accel_local.x * 0.02;
        let imp_z = accel_local.z * 0.02;
        const WEIGHTS: [f32; 3] = [1.0, 2.75, 4.25];
        self.pos[0] = self.rest[0];
        self.vel[0] = Vec3::ZERO;
        for (k, &w) in WEIGHTS.iter().enumerate() {
            let j = k + 1;
            self.vel[j].x += imp_x * w;
            self.vel[j].z += imp_z * w;
            self.pos[j].x += self.vel[j].x;
            self.pos[j].z += self.vel[j].z;
            self.pos[j].y = self.rest[j].y;
            let dx = self.pos[j].x - self.rest[j].x;
            let dz = self.pos[j].z - self.rest[j].z;
            self.pos[j].x -= dx * 0.1;
            self.pos[j].z -= dz * 0.1;
            self.vel[j].x -= dx * 0.4;
            self.vel[j].z -= dz * 0.4;
            if !self.pos[j].is_finite() || !self.vel[j].is_finite() {
                self.pos[j] = self.rest[j];
                self.vel[j] = Vec3::ZERO;
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct SplashSlice {
    pos0: Vec3,
    vel: Vec3,
    age: f32,
    u_coord: f32,
    intensity: f32,
}

#[derive(Debug, Clone, Default)]
struct WaterSplashSheet {
    slices: Vec<SplashSlice>,
    u_accum: f32,
}

impl WaterSplashSheet {
    fn clear(&mut self) {
        self.slices.clear();
        self.u_accum = 0.0;
    }

    fn age_and_expire(&mut self, dt: f32) {
        for s in &mut self.slices {
            s.age += dt;
        }
        self.slices
            .retain(|s| s.age.is_finite() && s.age < SPLASH_MAX_AGE_S && s.pos0.is_finite());
    }

    fn push_slice(&mut self, pos0: Vec3, vel: Vec3, intensity: f32) {
        if !pos0.is_finite() || !vel.is_finite() {
            return;
        }
        if self.slices.len() >= SPLASH_RING_SLICES {
            self.slices.remove(0);
        }
        let u_coord = self.u_accum;
        self.u_accum = (self.u_accum + 0.24) % 64.0;
        self.slices.push(SplashSlice {
            pos0,
            vel,
            age: 0.0,
            u_coord,
            intensity: intensity.clamp(0.15, 1.0),
        });
    }
}

/// GPU pipelines + CPU simulation pools for tyre skidmarks and wheel-spray particles.
pub(crate) struct EffectsRenderer {
    skid_pipeline: wgpu::RenderPipeline,
    particle_pipeline: wgpu::RenderPipeline,
    particle_additive_pipeline: wgpu::RenderPipeline,
    atlas_bg: wgpu::BindGroup,
    atlas_tex: wgpu::Texture,
    skid_vb: wgpu::Buffer,
    particle_vb: wgpu::Buffer,
    antenna_vb: wgpu::Buffer,
    precip_vb: wgpu::Buffer,
    splash_vb: wgpu::Buffer,
    splash_ib: wgpu::Buffer,
    /// Shared static quad index buffer covering `MAX_SKID_SEGMENTS` (`1600 >= 1200 >= 1024`)
    /// quads, uploaded once at creation (0 per-frame IB rebuilds/uploads).
    quad_ib: wgpu::Buffer,

    skid_ring: Vec<SkidQuad>,
    skid_cursor: usize,
    skid_dirty: bool,
    active_skid_indices: u32,
    wheel_anchors: [Option<SkidAnchor>; 4],
    emit_accum: [f32; 4],
    particles: Vec<Particle>,
    active_particle_indices: u32,
    active_antenna_indices: u32,
    active_additive_particle_start: u32,
    active_additive_particle_count: u32,
    active_precip_indices: u32,
    splash_sheets: [WaterSplashSheet; SPLASH_SHEET_COUNT],
    splash_flow: [f32; 4],
    splash_push_accum: [f32; 4],
    splash_time_s: f32,
    active_splash_indices: u32,
    rng_state: u64,

    precip_is_snow: bool,
    precip_intensity: f32,
    precip_time: f32,
    /// Integrated horizontal wind displacement in XZ (`∫ wind_render.{x,z} dt`, wrapped mod `300.0`
    /// = common multiple of retail `15.0 m` rain and `10.0 m` snow spans, `A5-O2-4`).
    precip_wind_offset_xz: Vec2,
    precip_vehicle_vel: Vec3,
    /// Stage `Misc/track_w.ini` precipitation emitter configs (`RBR!0x004a0910`).
    precip_rain_cfg: PrecipEmitterConfig,
    precip_snow_cfg: PrecipEmitterConfig,
    /// Active stage wind vector in LH Y-up render space (`RBR!0x005d8b00` XZ horizontal drag only,
    /// `STAGE-B-S6-8`).
    wind_render: Vec3,
    /// Optional stage `Maps/PS_*.ini` + NGP fallback skidmark preset table (`ngp_dll:0x10038ba0`).
    skidmark_table: Option<SkidmarkTable>,
    /// Per-wheel smoothed `PS_*.ini` signal-handler emit rate (`RBR!0x005ddc60`).
    wheel_signal_rates: [f32; 4],
    /// Stage DLS Section-4 emitter slots (`max 64`, `RBR!0x005e96f0` / `0x005e9490`).
    dls_stage_emitters: Vec<DlsStageEmitterSlot>,
    /// Active vehicle headlight cones `(active[2], pos[2], dir[2])` for quartic rain/snow illumination (`0x005df0c0`).
    headlight_beams: Option<([bool; 2], [Vec3; 2], [Vec3; 2])>,

    /// Car-mounted emitter accumulators (`RBR!0x005dea10`, `0x005e2eef`, `0x004ef680`).
    exhaust_rate_smooth: f32,
    exhaust_accum: f32,
    exhaust_broken_accum: f32,
    engine_steam_level: f32,
    engine_steam_accum: f32,
    engine_fire_active: bool,
    engine_fire_rolled: bool,
    engine_fire_accum: f32,
    engine_firesmoke_accum: f32,

    /// Dynamic roof whip antennas (`HedgeHog3D.dll!0x10018b00`/`0x10019280`/`0x10019000`).
    antennas: Vec<AntennaWhipState>,
    antenna_prev_anchor_world: Option<Vec3>,
    antenna_prev_delta: Vec3,
    antenna_step_accum_s: f32,
    antenna_elapsed_s: f32,
    antenna_visible: bool,
    antenna_car_world: Mat4,

    skid_verts_scratch: Vec<EffectVertex>,
    particle_verts_scratch: Vec<EffectVertex>,
    antenna_verts_scratch: Vec<EffectVertex>,
    particle_order_scratch: Vec<(usize, f32)>,
    precip_verts_scratch: Vec<EffectVertex>,
    splash_verts_scratch: Vec<EffectVertex>,
    splash_inds_scratch: Vec<u32>,
}

impl EffectsRenderer {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        frame_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        depth_stencil_format: wgpu::TextureFormat,
        sample_count: u32,
        atlases: &ShippedSpriteAtlases,
    ) -> Self {
        let (atlas_tex, atlas_view) = ShippedSpriteAtlases::upload_rgba8_array(
            device,
            queue,
            "particles_dat_2d_array",
            PARTICLE_LAYER_SIZE,
            &atlases.particle_layers,
        );
        let atlas_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("particles_dat_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let atlas_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("particles_dat_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let atlas_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particles_dat_bg"),
            layout: &atlas_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&atlas_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&atlas_sampler),
                },
            ],
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_effects_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("effects.wgsl").into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("effects_layout"),
            bind_group_layouts: &[Some(frame_bgl), Some(&atlas_bgl)],
            immediate_size: 0,
        });

        let make_pipe = |label: &str, bias: wgpu::DepthBiasState, blend: wgpu::BlendState| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_effect"),
                    buffers: &[Some(EffectVertex::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_effect"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_format,
                        blend: Some(blend),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_stencil_format,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(wgpu::CompareFunction::GreaterEqual),
                    stencil: wgpu::StencilState::default(),
                    bias,
                }),
                multisample: wgpu::MultisampleState {
                    count: sample_count,
                    ..Default::default()
                },
                multiview_mask: None,
                cache: None,
            })
        };

        let skid_pipeline = make_pipe(
            "skidmark_pipeline",
            wgpu::DepthBiasState {
                constant: 2,
                slope_scale: 1.0,
                clamp: 0.0,
            },
            wgpu::BlendState::ALPHA_BLENDING,
        );
        let particle_pipeline = make_pipe(
            "particle_pipeline",
            wgpu::DepthBiasState::default(),
            wgpu::BlendState::ALPHA_BLENDING,
        );
        // Retail `PS_British.ini` `BLEND_ADD` for `g_pop.dds` & `g_fire_64.dds` flames.
        let particle_additive_pipeline = make_pipe(
            "particle_additive_pipeline",
            wgpu::DepthBiasState::default(),
            wgpu::BlendState {
                color: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::SrcAlpha,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::Add,
                },
                alpha: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::Zero,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::Add,
                },
            },
        );

        let v_size = std::mem::size_of::<EffectVertex>() as u64;
        let skid_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("skid_vb"),
            size: (MAX_SKID_SEGMENTS * 4) as u64 * v_size,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let particle_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particle_vb"),
            size: (MAX_PARTICLE_QUADS * 4) as u64 * v_size,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let antenna_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("car_antenna_vb"),
            size: (MAX_ANTENNA_QUADS * 4) as u64 * v_size,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let precip_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("precip_vb"),
            size: (MAX_PRECIP_PARTICLES * 4) as u64 * v_size,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let splash_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("water_splash_sheet_vb"),
            size: (MAX_SPLASH_VERTS as u64) * v_size,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let splash_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("water_splash_sheet_ib"),
            size: (MAX_SPLASH_INDICES * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let max_quads = MAX_SKID_SEGMENTS
            .max(MAX_PARTICLE_QUADS)
            .max(MAX_PRECIP_PARTICLES);
        let mut quad_indices = Vec::with_capacity(max_quads * 6);
        for q in 0..max_quads as u32 {
            let b = q * 4;
            quad_indices.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let quad_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("effects_shared_quad_ib"),
            size: (quad_indices.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX,
            mapped_at_creation: true,
        });
        quad_ib
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped effects quad IB")
            .copy_from_slice(bytemuck::cast_slice(&quad_indices));
        quad_ib.unmap();

        Self {
            skid_pipeline,
            particle_pipeline,
            particle_additive_pipeline,
            atlas_bg,
            atlas_tex,
            skid_vb,
            particle_vb,
            antenna_vb,
            precip_vb,
            splash_vb,
            splash_ib,
            quad_ib,
            skid_ring: Vec::with_capacity(MAX_SKID_SEGMENTS),
            skid_cursor: 0,
            skid_dirty: false,
            active_skid_indices: 0,
            wheel_anchors: [None; 4],
            emit_accum: [0.0; 4],
            particles: Vec::with_capacity(MAX_PARTICLES),
            active_particle_indices: 0,
            active_antenna_indices: 0,
            active_additive_particle_start: 0,
            active_additive_particle_count: 0,
            active_precip_indices: 0,
            splash_sheets: std::array::from_fn(|_| WaterSplashSheet::default()),
            splash_flow: [0.0; 4],
            splash_push_accum: [0.0; 4],
            splash_time_s: 0.0,
            active_splash_indices: 0,
            rng_state: 0x5EED_CAFE_1234_5678,
            precip_is_snow: false,
            precip_intensity: 0.0,
            precip_time: 0.0,
            precip_wind_offset_xz: Vec2::ZERO,
            precip_vehicle_vel: Vec3::ZERO,
            precip_rain_cfg: TrackWindConfig::default().rain_emitter,
            precip_snow_cfg: TrackWindConfig::default().snow_emitter,
            wind_render: Vec3::ZERO,
            skidmark_table: None,
            wheel_signal_rates: [0.0; 4],
            dls_stage_emitters: Vec::new(),
            headlight_beams: None,
            exhaust_rate_smooth: 0.0,
            exhaust_accum: 0.0,
            exhaust_broken_accum: 0.0,
            engine_steam_level: 0.0,
            engine_steam_accum: 0.0,
            engine_fire_active: false,
            engine_fire_rolled: false,
            engine_fire_accum: 0.0,
            engine_firesmoke_accum: 0.0,
            antennas: Vec::new(),
            antenna_prev_anchor_world: None,
            antenna_prev_delta: Vec3::ZERO,
            antenna_step_accum_s: 0.0,
            antenna_elapsed_s: 0.0,
            antenna_visible: false,
            antenna_car_world: Mat4::IDENTITY,
            skid_verts_scratch: Vec::with_capacity(MAX_SKID_SEGMENTS * 4),
            particle_verts_scratch: Vec::with_capacity(MAX_PARTICLE_QUADS * 4),
            antenna_verts_scratch: Vec::with_capacity(MAX_ANTENNA_QUADS * 4),
            particle_order_scratch: Vec::with_capacity(MAX_PARTICLES),
            precip_verts_scratch: Vec::with_capacity(MAX_PRECIP_PARTICLES * 4),
            splash_verts_scratch: Vec::with_capacity(MAX_SPLASH_VERTS / 4),
            splash_inds_scratch: Vec::with_capacity(MAX_SPLASH_INDICES / 4),
        }
    }

    pub(crate) fn set_precip_emitter_configs(
        &mut self,
        rain: PrecipEmitterConfig,
        snow: PrecipEmitterConfig,
    ) {
        self.precip_rain_cfg = rain;
        self.precip_snow_cfg = snow;
    }

    pub(crate) fn set_precipitation(&mut self, is_snow: bool, intensity: f32) {
        self.precip_is_snow = is_snow;
        self.precip_intensity = if intensity.is_finite() {
            intensity.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }

    pub(crate) fn step_precipitation(&mut self, dt: f32, vehicle_vel_render: Vec3) {
        if !self.precip_time.is_finite() {
            self.precip_time = 0.0;
        }
        if !self.precip_wind_offset_xz.is_finite() {
            self.precip_wind_offset_xz = Vec2::ZERO;
        }
        if dt.is_finite() && dt > 0.0 {
            let dt_c = dt.clamp(0.0, 0.1);
            self.precip_time = (self.precip_time + dt_c) % 10_000.0;
            // Integrate gusting wind per frame (`RBR!0x005e2850`) instead of `t * wind(t)` so
            // time-varying wind gusts never cause runaway horizontal precipitation strobing.
            self.precip_wind_offset_xz.x =
                (self.precip_wind_offset_xz.x + self.wind_render.x * dt_c).rem_euclid(300.0);
            self.precip_wind_offset_xz.y =
                (self.precip_wind_offset_xz.y + self.wind_render.z * dt_c).rem_euclid(300.0);
        }
        if vehicle_vel_render.is_finite() {
            self.precip_vehicle_vel = vehicle_vel_render;
        }
    }

    /// Sets live stage wind vector in LH Y-up render space (`RBR!0x004a8fb0` -> `0x005d8b00`).
    pub(crate) fn set_wind_render(&mut self, wind_render: Vec3) {
        self.wind_render = if wind_render.is_finite() {
            wind_render.clamp_length_max(40.0)
        } else {
            Vec3::ZERO
        };
    }

    /// Installs stage `Maps/PS_*.ini` + NGP 6-category fallback skidmark presets (`ngp_dll:0x10038ba0`).
    pub(crate) fn set_skidmark_table(&mut self, table: Option<SkidmarkTable>) {
        self.skidmark_table = table;
    }

    /// Installs up to `64` stage DLS Section-4 particle emitters (`RBR!0x005e96f0`).
    pub(crate) fn set_dls_stage_emitters(&mut self, specs: Vec<DlsStageEmitterSpec>) {
        self.dls_stage_emitters = specs
            .into_iter()
            .filter(|s| s.pos_render.is_finite() && s.max_dist_sq.is_finite() && s.max_dist_sq > 0.0)
            .take(MAX_DLS_STAGE_EMITTERS)
            .map(|spec| DlsStageEmitterSlot {
                spec,
                active: true,
                gain: 0.0,
                emit_accum: 0.0,
            })
            .collect();
    }

    /// Updates dynamic active flag & optional animated dummy position on a DLS stage emitter
    /// (`RBR!0x005e9550`: polls `(byte[node+0x40] & 2)`).
    #[allow(dead_code)]
    pub(crate) fn set_dls_emitter_state(
        &mut self,
        index: usize,
        active: bool,
        pos_render: Option<Vec3>,
    ) {
        if let Some(slot) = self.dls_stage_emitters.get_mut(index) {
            slot.active = active;
            if let Some(p) = pos_render
                && p.is_finite()
            {
                slot.spec.pos_render = p;
            }
        }
    }

    /// Configures dual headlight cones for quartic-radius illuminated rain/snow (`RBR!0x005df0c0`)
    /// with per-bulb intact flags (`headlight_works[0/1]`).
    pub(crate) fn set_headlight_beams(
        &mut self,
        active_l: bool,
        active_r: bool,
        pos_l: Vec3,
        dir_l: Vec3,
        pos_r: Vec3,
        dir_r: Vec3,
    ) {
        if (active_l || active_r)
            && pos_l.is_finite()
            && dir_l.is_finite()
            && pos_r.is_finite()
            && dir_r.is_finite()
        {
            self.headlight_beams = Some((
                [active_l, active_r],
                [pos_l, pos_r],
                [
                    dir_l.normalize_or(Vec3::NEG_Z),
                    dir_r.normalize_or(Vec3::NEG_Z),
                ],
            ));
        } else {
            self.headlight_beams = None;
        }
    }

    /// Advances stage DLS Section-4 emitters with retail instant `0.0 s` toggle on `max_dist_sq`
    /// (`RBR!0x005e9490` -> `0x005d9360(0.0)`/`0x005d93f0(0.0)`) and full 3D camera-behind cull
    /// `dot3(pos - cam, cam_fwd) < -2.0` (`RBR!0x005d9040`).
    pub(crate) fn step_dls_stage_emitters(&mut self, cam_pos: Vec3, cam_fwd: Vec3, dt: f32) {
        if self.dls_stage_emitters.is_empty() || !dt.is_finite() || dt <= 0.0 || !cam_pos.is_finite() {
            return;
        }
        let dt_c = dt.clamp(0.0, 0.1);
        let fwd_3d = cam_fwd.normalize_or_zero();
        let mut to_spawn: Vec<Particle> = Vec::new();
        for slot in &mut self.dls_stage_emitters {
            let d2 = slot.spec.pos_render.distance_squared(cam_pos);
            let in_range = slot.active && d2 < slot.spec.max_dist_sq;
            // Exact retail `RBR!0x005e9490`: instant `0.0 s` enable/disable (no artificial 2 s ramp).
            slot.gain = if in_range { 1.0 } else { 0.0 };
            if slot.gain <= 0.01 {
                continue;
            }
            // Exact retail `RBR!0x005d9040`: full 3D `dot3(pos - cam, cam_fwd) < -2.0`.
            let rel = slot.spec.pos_render - cam_pos;
            if fwd_3d.length_squared() > 0.5 && rel.dot(fwd_3d) < -2.0 {
                continue;
            }
            slot.emit_accum =
                (slot.emit_accum + slot.spec.rate_hz.clamp(0.1, 30.0) * slot.gain * dt_c).min(6.0);
            while slot.emit_accum >= 1.0 {
                slot.emit_accum -= 1.0;
                to_spawn.push(Particle {
                    pos: slot.spec.pos_render,
                    vel: Vec3::new(0.0, 1.4, 0.0),
                    age: 0.0,
                    lifetime: slot.spec.lifetime_s.clamp(0.5, 8.0),
                    size_start: slot.spec.size_start.clamp(0.1, 4.0),
                    size_end: slot.spec.size_end.clamp(0.2, 8.0),
                    color: slot.spec.color,
                    base_alpha: (slot.spec.base_alpha * slot.gain).clamp(0.02, 0.85),
                    gravity: 0.35,
                    drag: 1.2,
                    mode: 9.0,
                    seed: 0.0,
                    stop_y: None,
                    mass: slot.spec.particle_mass.max(0.1),
                    wind_strength: slot.spec.wind_strength.max(0.0),
                });
            }
        }
        for mut p in to_spawn {
            if self.particles.len() >= MAX_PARTICLES {
                break;
            }
            p.seed = self.next_rand01();
            let jx = (self.next_rand01() - 0.5) * 0.35;
            let jz = (self.next_rand01() - 0.5) * 0.35;
            p.pos += Vec3::new(jx, 0.0, jz);
            self.particles.push(p);
        }
    }

    #[must_use]
    pub(crate) fn active_precip_count(&self) -> usize {
        (self.active_precip_indices as usize) / 6
    }

    #[must_use]
    pub(crate) const fn active_splash_indices(&self) -> u32 {
        self.active_splash_indices
    }

    pub(crate) fn clear(&mut self) {
        self.skid_ring.clear();
        self.skid_cursor = 0;
        self.skid_dirty = false;
        self.active_skid_indices = 0;
        self.wheel_anchors = [None; 4];
        self.emit_accum = [0.0; 4];
        self.wheel_signal_rates = [0.0; 4];
        self.particles.clear();
        self.active_particle_indices = 0;
        self.active_antenna_indices = 0;
        self.active_additive_particle_start = 0;
        self.active_additive_particle_count = 0;
        for s in &mut self.splash_sheets {
            s.clear();
        }
        self.splash_flow = [0.0; 4];
        self.splash_push_accum = [0.0; 4];
        self.active_splash_indices = 0;
        self.exhaust_rate_smooth = 0.0;
        self.exhaust_accum = 0.0;
        self.exhaust_broken_accum = 0.0;
        self.engine_steam_level = 0.0;
        self.engine_steam_accum = 0.0;
        self.engine_fire_active = false;
        self.engine_fire_rolled = false;
        self.engine_fire_accum = 0.0;
        self.engine_firesmoke_accum = 0.0;
        self.antenna_prev_anchor_world = None;
        self.antenna_prev_delta = Vec3::ZERO;
        self.antenna_step_accum_s = 0.0;
        self.antenna_elapsed_s = 0.0;
        for a in &mut self.antennas {
            a.reset();
        }
        for e in &mut self.dls_stage_emitters {
            e.gain = 0.0;
            e.emit_accum = 0.0;
        }
        self.headlight_beams = None;
        self.precip_wind_offset_xz = Vec2::ZERO;
        if !self.precip_time.is_finite() {
            self.precip_time = 0.0;
        }
        if !self.precip_vehicle_vel.is_finite() {
            self.precip_vehicle_vel = Vec3::ZERO;
        }
    }

    /// Refreshes the shipped `particles.dat` sprite array in-place when `game_root` transitions
    /// from `None` (procedural fallback) to `Some(root)` without rebuilding any GPU pipelines.
    pub(crate) fn reload_atlases(&self, queue: &wgpu::Queue, atlases: &ShippedSpriteAtlases) {
        ShippedSpriteAtlases::write_rgba8_array_layers(
            queue,
            &self.atlas_tex,
            PARTICLE_LAYER_SIZE,
            &atlases.particle_layers,
        );
    }

    /// Full scene-swap reset preserving GPU pipelines, atlas, and scratch capacities.
    pub(crate) fn reset_for_scene(&mut self, is_snow: bool, intensity: f32) {
        self.clear();
        self.set_precipitation(is_snow, intensity);
        self.precip_time = 0.0;
        self.precip_wind_offset_xz = Vec2::ZERO;
        self.precip_vehicle_vel = Vec3::ZERO;
        self.active_precip_indices = 0;
        self.wind_render = Vec3::ZERO;
        self.skidmark_table = None;
        self.dls_stage_emitters.clear();
        self.headlight_beams = None;
        self.rng_state = 0x5EED_CAFE_1234_5678;
    }

    /// Breaks continuous skidmark & water-splash ribbon anchors across a vehicle teleport
    /// (Call-for-Help / Quick Rewind / spectator recovery) without erasing previously laid skidmarks.
    pub(crate) fn break_skid_anchors(&mut self) {
        self.wheel_anchors = [None; 4];
        self.emit_accum = [0.0; 4];
        self.wheel_signal_rates = [0.0; 4];
        // `A5-O4-2` / `A6-O4-2`: clear airborne particles on discontinuous pose cuts/seeks so
        // pre-teleport dust/smoke/flames do not ghost across the discontinuity.
        self.particles.clear();
        self.active_particle_indices = 0;
        self.active_antenna_indices = 0;
        self.active_additive_particle_start = 0;
        self.active_additive_particle_count = 0;
        for s in &mut self.splash_sheets {
            s.clear();
        }
        self.splash_flow = [0.0; 4];
        self.splash_push_accum = [0.0; 4];
        self.active_splash_indices = 0;
        self.antenna_prev_anchor_world = None;
        self.antenna_prev_delta = Vec3::ZERO;
        self.antenna_step_accum_s = 0.0;
        self.antenna_elapsed_s = 0.0;
        for a in &mut self.antennas {
            a.reset();
        }
    }

    /// Configures dynamic 4-node roof whip antenna rest chains for the active car (`HedgeHog3D!0x10018b00`).
    pub(crate) fn set_antennas(&mut self, chains: &[[Vec3; 4]]) {
        self.antennas = chains
            .iter()
            .filter(|c| (c[3] - c[0]).length_squared() >= 1e-6)
            .take(4)
            .copied()
            .map(AntennaWhipState::new)
            .collect();
        self.antenna_prev_anchor_world = None;
        self.antenna_prev_delta = Vec3::ZERO;
        self.antenna_step_accum_s = 0.0;
        self.antenna_elapsed_s = 0.0;
        self.antenna_visible = false;
    }

    /// Steps the exact `HedgeHog3D.dll!0x100152d0`/`0x10019280` 4-node XZ spring-damper at fixed
    /// 60 Hz cadence, normalizing displacement by elapsed wall time so high/low/jittery frame
    /// rates match 60 Hz with zero steady-state cruise thrashing.
    pub(crate) fn update_antennas(&mut self, car_world: Mat4, exterior_visible: bool, dt: f32) {
        self.antenna_car_world = car_world;
        self.antenna_visible = exterior_visible && !self.antennas.is_empty();
        if self.antennas.is_empty() || !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let anchor_world = car_world.transform_point3(self.antennas[0].rest[0]);
        if !anchor_world.is_finite() {
            return;
        }
        let Some(prev_anchor) = self.antenna_prev_anchor_world else {
            self.antenna_prev_anchor_world = Some(anchor_world);
            self.antenna_prev_delta = Vec3::ZERO;
            self.antenna_step_accum_s = 0.0;
            self.antenna_elapsed_s = 0.0;
            return;
        };
        const FIXED_ANTENNA_DT: f32 = 1.0 / 60.0;
        let dt_c = dt.clamp(0.0, 0.1);
        self.antenna_elapsed_s = (self.antenna_elapsed_s + dt_c).min(0.25);
        self.antenna_step_accum_s = (self.antenna_step_accum_s + dt_c).min(0.1);
        if self.antenna_step_accum_s < FIXED_ANTENNA_DT {
            return;
        }
        let steps = (self.antenna_step_accum_s / FIXED_ANTENNA_DT).floor().max(1.0) as usize;
        self.antenna_step_accum_s -= steps as f32 * FIXED_ANTENNA_DT;
        let elapsed = self.antenna_elapsed_s.max(1e-4);
        let total_delta = prev_anchor - anchor_world;
        let target_delta_60hz = total_delta * (FIXED_ANTENNA_DT / elapsed);
        self.antenna_prev_anchor_world = Some(anchor_world);
        self.antenna_elapsed_s = 0.0;

        let total_accel = target_delta_60hz - self.antenna_prev_delta;
        if !total_delta.is_finite()
            || !total_accel.is_finite()
            || total_delta.length() >= 5.0
            || total_accel.length() >= 5.0
        {
            for a in &mut self.antennas {
                a.reset();
            }
            self.antenna_prev_delta = Vec3::ZERO;
            return;
        }
        let per_step_accel = total_accel / steps as f32;
        let inv_car = car_world.inverse();
        for _ in 0..steps {
            self.antenna_prev_delta += per_step_accel;
            // Exact `HedgeHog3D!0x10015404` teleport guard (`>= 1.0f`).
            if per_step_accel.length() < 1.0 {
                let accel_local = inv_car.transform_vector3(per_step_accel);
                if accel_local.is_finite() {
                    for a in &mut self.antennas {
                        a.step_local_accel(accel_local);
                    }
                }
            }
        }
    }

    /// Returns current car-local tip positions `pos[3]` for active whip antennas (testing/diagnostics).
    #[must_use]
    pub(crate) fn antenna_tip_positions(&self) -> Vec<Vec3> {
        self.antennas.iter().map(|a| a.pos[3]).collect()
    }

    /// Ensures space in `self.particles` for high-priority bursts (`g_pop`, `g_debris_*`) by
    /// evicting the oldest low-priority wheel-dust/spray particle (`mode <= 6.5`) when full (`E3-L2`).
    fn make_burst_room(&mut self) -> bool {
        if self.particles.len() < MAX_PARTICLES {
            return true;
        }
        if let Some((idx, _)) = self
            .particles
            .iter()
            .enumerate()
            .filter(|(_, p)| p.mode <= 6.5)
            .max_by(|(_, a), (_, b)| a.age.total_cmp(&b.age))
        {
            self.particles.swap_remove(idx);
            return true;
        }
        false
    }

    /// Emits retail exhaust vapor (`g_exhaust`/`g_exhaust_arctic`), damaged-cylinder dark soot
    /// (`g_exhaust_broken`), and ALS/overrun backfire pop flames (`g_pop`) at `[Point_exhaust*]`
    /// (`RBR!0x005dea10`, `0x00518cf0`, `0x0050e520`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn emit_car_exhaust(
        &mut self,
        tips_world: &[Vec3],
        car_pos_r: Vec3,
        car_vel_r: Vec3,
        car_ang_vel_r: Vec3,
        car_back_dir_r: Vec3,
        rpm_norm: f32,
        throttle: f32,
        cyl_damage_sum: f32,
        backfire_pop: f32,
        is_arctic: bool,
        dt: f32,
    ) {
        if tips_world.is_empty()
            || !dt.is_finite()
            || dt <= 0.0
            || !car_pos_r.is_finite()
            || !car_vel_r.is_finite()
            || !car_ang_vel_r.is_finite()
        {
            return;
        }
        let dt_clamped = dt.clamp(0.0, 0.1);
        let safe_rpm = if rpm_norm.is_finite() {
            rpm_norm.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let safe_thr = if throttle.is_finite() {
            throttle.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let safe_cyl = if cyl_damage_sum.is_finite() {
            cyl_damage_sum.max(0.0)
        } else {
            0.0
        };
        let safe_pop = if backfire_pop.is_finite() {
            backfire_pop.max(0.0)
        } else {
            0.0
        };
        if !self.exhaust_rate_smooth.is_finite() {
            self.exhaust_rate_smooth = 0.0;
        }
        if !self.exhaust_accum.is_finite() {
            self.exhaust_accum = 0.0;
        }
        if !self.exhaust_broken_accum.is_finite() {
            self.exhaust_broken_accum = 0.0;
        }
        let rate_raw = (0.18 + safe_rpm * 0.55 + safe_thr * 0.27).clamp(0.0, 1.0);
        // Framerate-independent exponential smoothing matching `RBR!0x00518cf6` `0.7 * cur + 0.3 * prev` at 30 Hz.
        let smooth_alpha = 1.0 - (-dt_clamped * 36.12).exp();
        self.exhaust_rate_smooth += smooth_alpha * (rate_raw - self.exhaust_rate_smooth);
        self.exhaust_accum += self.exhaust_rate_smooth * 2.0 * (dt_clamped * 30.0);
        let soot = (0.5 * safe_cyl).clamp(0.0, 1.0);
        self.exhaust_broken_accum += soot * (dt_clamped * 24.0);

        let pop_count = if safe_pop > 0.8 {
            (((safe_pop - 0.8) * 25.0).floor() as usize).clamp(1, 2)
        } else {
            0
        };
        let back_dir = if car_back_dir_r.is_finite() {
            car_back_dir_r.normalize_or(Vec3::Z)
        } else {
            Vec3::Z
        };

        // 1. `g_pop_emitter` (`0x005deb73`, sprite `g_pop.dds`, life `0.13 s`, size `0.27..0.28`).
        if pop_count > 0 {
            for &tip in tips_world {
                if !tip.is_finite() {
                    continue;
                }
                let r_world = tip - car_pos_r;
                let base_vel = car_vel_r * 0.95 + car_ang_vel_r.cross(r_world);
                for _ in 0..pop_count {
                    if !self.make_burst_room() {
                        break;
                    }
                    let seed = self.next_rand01();
                    let jitter = Vec3::new(
                        (self.next_rand01() - 0.5) * 0.04,
                        (self.next_rand01() - 0.5) * 0.04,
                        (self.next_rand01() - 0.5) * 0.04,
                    );
                    self.particles.push(Particle {
                        pos: tip + back_dir * 0.06 + jitter,
                        vel: base_vel + back_dir * (1.2 + seed * 0.8),
                        age: 0.0,
                        lifetime: 0.13,
                        size_start: 0.27,
                        size_end: 0.28,
                        color: [1.0, 0.78, 0.32],
                        base_alpha: 0.85,
                        gravity: 0.0,
                        drag: 2.0,
                        mode: 10.0,
                        seed,
                        stop_y: None,
                        mass: 1.0,
                        wind_strength: 0.0,
                    });
                }
            }
        }

        // 2. `g_exhaust_emitter` / `g_exhaust_arctic_emitter` (`g_fog.dds`, life `0.5 s`, size `0.15->0.30`).
        let mut spawned = 0usize;
        while self.exhaust_accum >= 1.0 && spawned < 4 {
            self.exhaust_accum -= 1.0;
            let tip = tips_world[spawned % tips_world.len()];
            spawned += 1;
            if !tip.is_finite() || self.particles.len() >= MAX_PARTICLES {
                continue;
            }
            let r_world = tip - car_pos_r;
            let base_vel = car_vel_r * 0.95 + car_ang_vel_r.cross(r_world);
            let seed = self.next_rand01();
            self.particles.push(Particle {
                pos: tip + back_dir * 0.04,
                vel: base_vel + back_dir * (1.5 + self.exhaust_rate_smooth * 2.5) + Vec3::Y * 0.25,
                age: 0.0,
                lifetime: 0.50,
                size_start: 0.15,
                size_end: 0.30,
                color: [0.95, 0.96, 0.98],
                base_alpha: if is_arctic { 0.65 } else { 0.34 },
                gravity: 0.20,
                drag: 3.0,
                mode: 9.0,
                seed,
                stop_y: None,
                mass: 1.0,
                wind_strength: 0.45,
            });
        }
        self.exhaust_accum = self.exhaust_accum.min(2.0);

        // 3. `g_exhaust_broken_emitter` (`0x00518d2a`: dark soot `(0.13,0.13,0.13)`, life `0.5 s`, size `0.2->0.4`).
        let mut broken_spawned = 0usize;
        while self.exhaust_broken_accum >= 1.0 && broken_spawned < 4 {
            self.exhaust_broken_accum -= 1.0;
            let tip = tips_world[broken_spawned % tips_world.len()];
            broken_spawned += 1;
            if !tip.is_finite() || self.particles.len() >= MAX_PARTICLES {
                continue;
            }
            let r_world = tip - car_pos_r;
            let base_vel = car_vel_r * 0.95 + car_ang_vel_r.cross(r_world);
            let seed = self.next_rand01();
            self.particles.push(Particle {
                pos: tip + back_dir * 0.05,
                vel: base_vel + back_dir * 2.0 + Vec3::Y * 0.35,
                age: 0.0,
                lifetime: 0.50,
                size_start: 0.20,
                size_end: 0.40,
                color: [0.13, 0.13, 0.13],
                base_alpha: 0.72,
                gravity: 0.25,
                drag: 2.6,
                mode: 9.0,
                seed,
                stop_y: None,
                mass: 1.0,
                wind_strength: 0.45,
            });
        }
        self.exhaust_broken_accum = self.exhaust_broken_accum.min(2.0);
    }

    /// Forces engine bay fire active (deterministic test helper for `RBR!0x004ef680`).
    pub(crate) fn trigger_engine_fire(&mut self) {
        self.engine_fire_rolled = true;
        self.engine_fire_active = true;
    }

    /// Emits radiator boiling steam (`g_engine_steam`, `RBR!0x00518610`/`0x005e2eef`) and
    /// 5%-roll catastrophic engine fire + black smoke (`g_fire`/`g_firesmoke`, `RBR!0x004ef680`)
    /// sampled on a bonnet quad anchored at `[Point_engine]` (`CAR_ENGINE_STRIP`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn emit_engine_steam_and_fire(
        &mut self,
        bonnet_center_r: Vec3,
        car_right_r: Vec3,
        car_fwd_r: Vec3,
        car_up_r: Vec3,
        car_vel_r: Vec3,
        radiator_damage: f32,
        coolant_temp_k: f32,
        water_splash_boost: f32,
        engine_killed: bool,
        dt: f32,
    ) {
        if !bonnet_center_r.is_finite()
            || !car_right_r.is_finite()
            || !car_fwd_r.is_finite()
            || !car_up_r.is_finite()
            || !car_vel_r.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
        {
            return;
        }
        let dt_clamped = dt.clamp(0.0, 0.1);
        let safe_rad = if radiator_damage.is_finite() {
            radiator_damage.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let safe_coolant = if coolant_temp_k.is_finite() {
            coolant_temp_k
        } else {
            293.15
        };
        let safe_splash = if water_splash_boost.is_finite() && water_splash_boost > 0.0 {
            water_splash_boost
        } else {
            0.0
        };
        if !self.engine_steam_level.is_finite() {
            self.engine_steam_level = 0.0;
        }
        if !self.engine_steam_accum.is_finite() {
            self.engine_steam_accum = 0.0;
        }
        let sample_bonnet = |this: &mut Self| -> Vec3 {
            let u = (this.next_rand01() - 0.5) * 0.75;
            let v = (this.next_rand01() - 0.5) * 0.85;
            bonnet_center_r + car_right_r * u + car_fwd_r * v + car_up_r * 0.12
        };

        // 1. Radiator steam (`0x00518610` -> `0x005dd400` -> `0x005e2eef`): framerate-independent
        //    `dt` accumulator (~12..30/s across 30..240 FPS) and `dt`-scaled water splash boost.
        if safe_rad > 0.05 && safe_coolant > 373.15 {
            let boil = ((safe_coolant - 373.15) / 25.0).clamp(0.25, 2.0);
            self.engine_steam_level =
                (self.engine_steam_level + safe_rad * boil * 14.0 * dt_clamped).min(10.0);
        }
        if safe_splash > 0.0 {
            self.engine_steam_level =
                (self.engine_steam_level + safe_splash * 6.0 * dt_clamped).min(10.0);
        }
        if self.engine_steam_level > 0.0 {
            if self.engine_steam_level >= 2.5 {
                let rate_hz = (self.engine_steam_level * 3.2).clamp(8.0, 28.0);
                self.engine_steam_accum += rate_hz * dt_clamped;
                let mut steam_spawned = 0usize;
                while self.engine_steam_accum >= 1.0
                    && steam_spawned < 4
                    && self.particles.len() < MAX_PARTICLES
                {
                    self.engine_steam_accum -= 1.0;
                    steam_spawned += 1;
                    let pos = sample_bonnet(self);
                    let seed = self.next_rand01();
                    self.particles.push(Particle {
                        pos,
                        vel: car_vel_r * 0.5 + car_up_r * (1.2 + seed * 0.6),
                        age: 0.0,
                        lifetime: 1.0,
                        size_start: 0.75,
                        size_end: 1.50,
                        color: [0.96, 0.97, 1.0],
                        base_alpha: 0.68,
                        gravity: 0.45,
                        drag: 1.8,
                        mode: 9.0,
                        seed,
                        stop_y: None,
                        mass: 1.0,
                        wind_strength: 0.45,
                    });
                }
                self.engine_steam_accum = self.engine_steam_accum.min(4.0);
            } else {
                self.engine_steam_accum = 0.0;
            }
            self.engine_steam_level = (self.engine_steam_level - dt_clamped * 2.5).max(0.0);
        } else {
            self.engine_steam_accum = 0.0;
        }

        // 2. Engine fire (`0x004ef680`: 5% roll on catastrophic engine kill -> `g_fire` 20/s + `g_firesmoke`).
        if engine_killed && !self.engine_fire_rolled {
            self.engine_fire_rolled = true;
            if self.next_rand01() < 0.05 {
                self.engine_fire_active = true;
            }
        } else if !engine_killed {
            self.engine_fire_rolled = false;
            self.engine_fire_active = false;
        }
        if self.engine_fire_active {
            self.engine_fire_accum += 20.0 * dt_clamped;
            while self.engine_fire_accum >= 1.0 && self.particles.len() < MAX_PARTICLES {
                self.engine_fire_accum -= 1.0;
                let pos = sample_bonnet(self);
                let seed = self.next_rand01();
                self.particles.push(Particle {
                    pos,
                    vel: car_vel_r * 0.45 + car_up_r * (0.8 + seed * 0.8),
                    age: 0.0,
                    lifetime: 0.60,
                    size_start: 0.35,
                    size_end: 0.42,
                    color: [1.0, 0.62, 0.18],
                    base_alpha: 0.88,
                    gravity: 0.6,
                    drag: 1.5,
                    mode: 11.0,
                    seed,
                    stop_y: None,
                    mass: 1.0,
                    wind_strength: 0.0,
                });
            }
            self.engine_fire_accum = self.engine_fire_accum.min(4.0);

            self.engine_firesmoke_accum += 40.0 * dt_clamped;
            while self.engine_firesmoke_accum >= 1.0 && self.particles.len() < MAX_PARTICLES {
                self.engine_firesmoke_accum -= 1.0;
                let pos = sample_bonnet(self) + car_up_r * 0.15;
                let seed = self.next_rand01();
                self.particles.push(Particle {
                    pos,
                    vel: car_vel_r * 0.35 + car_up_r * (1.4 + seed * 1.0),
                    age: 0.0,
                    lifetime: 2.0,
                    size_start: 0.45,
                    size_end: 1.75,
                    color: [0.06, 0.06, 0.06],
                    base_alpha: 0.74,
                    gravity: 0.50,
                    drag: 1.4,
                    mode: 3.0,
                    seed,
                    stop_y: None,
                    mass: 1.0,
                    wind_strength: 0.45,
                });
            }
            self.engine_firesmoke_accum = self.engine_firesmoke_accum.min(6.0);
        }
    }

    /// Emits retail crash debris (`g_debris_{a,b,c}.dds` stopping on ground hit, life `16 s`,
    /// grav `-9.81`, vel_inherit `0.025`) and `g_debris_smoke` (`g_fog.dds`, life `1.0 s`, grav `-2.0`)
    /// using exact `RBR!0x005df5f0`/`0x005df570` 8-knot LUTs and `>45°` rollover `5×` multiplier!
    pub(crate) fn emit_crash_debris(
        &mut self,
        impact_pos_r: Vec3,
        ground_y_r: f32,
        car_vel_r: Vec3,
        car_up_r: Vec3,
        damage_impulse_ns: f32,
    ) {
        if !impact_pos_r.is_finite()
            || !car_vel_r.is_finite()
            || !car_up_r.is_finite()
            || !damage_impulse_ns.is_finite()
            || damage_impulse_ns <= 1_000.0
        {
            return;
        }
        // Exact `RBR!0x005df5f0`: rollover boost when tilt > 45 deg (`pi/4`).
        let tilt = car_up_r.normalize_or(Vec3::Y).y.clamp(-1.0, 1.0).acos();
        let eff_damage = if tilt > std::f32::consts::FRAC_PI_4 {
            let mult = ((tilt - std::f32::consts::FRAC_PI_4) * (4.0 / std::f32::consts::PI))
                .min(1.0);
            damage_impulse_ns * (1.0 + 4.0 * mult)
        } else {
            damage_impulse_ns
        };
        const LUT_X: [f32; 8] = [
            0.0, 7430.0, 11487.0, 19688.0, 25636.0, 33162.0, 37781.0, 46000.0,
        ];
        const LUT_A: [f32; 8] = [0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 4.0, 4.0];
        const LUT_B: [f32; 8] = [0.0, 0.0, 1.0, 3.0, 4.0, 5.0, 5.0, 6.0];
        const LUT_C: [f32; 8] = [0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 4.0, 4.0];
        const LUT_SMOKE: [f32; 8] = [0.0, 7.0, 12.0, 18.0, 30.0, 30.0, 30.0, 30.0];
        let eval_lut = |ys: &[f32; 8]| -> usize {
            if eff_damage <= LUT_X[0] {
                return ys[0] as usize;
            }
            for i in 0..7 {
                if eff_damage <= LUT_X[i + 1] {
                    let t = (eff_damage - LUT_X[i]) / (LUT_X[i + 1] - LUT_X[i]);
                    return (ys[i] + (ys[i + 1] - ys[i]) * t + 0.5).floor() as usize;
                }
            }
            ys[7] as usize
        };
        let counts = [
            (eval_lut(&LUT_A), 0.40f32, 12.0f32),
            (eval_lut(&LUT_B), 0.20f32, 13.0f32),
            (eval_lut(&LUT_C), 0.40f32, 14.0f32),
        ];
        let floor_y = if ground_y_r.is_finite() {
            ground_y_r + 0.04
        } else {
            impact_pos_r.y - 0.5
        };
        for (cnt, size, mode) in counts {
            for _ in 0..cnt {
                if !self.make_burst_room() {
                    break;
                }
                let ang = self.next_rand01() * std::f32::consts::TAU;
                let spd = 2.5 + self.next_rand01() * 5.5;
                let vy = 2.2 + self.next_rand01() * 4.2;
                let seed = self.next_rand01();
                self.particles.push(Particle {
                    pos: impact_pos_r
                        + Vec3::new(ang.cos() * 0.35, 0.25 + seed * 0.4, ang.sin() * 0.35),
                    vel: car_vel_r * 0.025 + Vec3::new(ang.cos() * spd, vy, ang.sin() * spd),
                    age: 0.0,
                    lifetime: 16.0,
                    size_start: size,
                    size_end: size,
                    color: [0.72, 0.70, 0.68],
                    base_alpha: 0.90,
                    gravity: -9.81,
                    drag: 0.35,
                    mode,
                    seed,
                    stop_y: Some(floor_y),
                    mass: 5.0,
                    wind_strength: 0.0,
                });
            }
        }
        let smoke_cnt = eval_lut(&LUT_SMOKE).min(24);
        for _ in 0..smoke_cnt {
            if !self.make_burst_room() {
                break;
            }
            let ang = self.next_rand01() * std::f32::consts::TAU;
            let spd = 1.0 + self.next_rand01() * 2.8;
            let seed = self.next_rand01();
            self.particles.push(Particle {
                pos: impact_pos_r + Vec3::new(ang.cos() * 0.5, 0.3 + seed * 0.3, ang.sin() * 0.5),
                vel: Vec3::new(ang.cos() * spd, 1.4 + seed * 1.6, ang.sin() * spd),
                age: 0.0,
                lifetime: 1.0,
                size_start: 0.55,
                size_end: 1.75,
                color: [0.68, 0.64, 0.58],
                base_alpha: 0.52,
                gravity: -2.0,
                drag: 2.2,
                mode: 9.0,
                seed,
                stop_y: None,
                mass: 1.0,
                wind_strength: 0.45,
            });
        }
    }

    #[must_use]
    pub(crate) fn counts(&self) -> (usize, usize) {
        (self.skid_ring.len(), self.particles.len())
    }

    fn next_rand01(&mut self) -> f32 {
        // Deterministic xorshift64* PRNG for repeatable headless & interactive trails.
        let mut x = self.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng_state = x;
        let v = x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40;
        (v as f32) / ((1u32 << 24) as f32)
    }

    /// Emits radial rotor-downwash dust plumes beneath the Rescue Helicopter (`RBR!0x0049bf90`:
    /// active when `heli_agl < 30 m`, radial speed `15 m/s`, vertical lift `+0.5 m/s`).
    pub(crate) fn emit_helicopter_downwash(
        &mut self,
        ground_pos: Vec3,
        intensity_01: f32,
        is_snow: bool,
        dt: f32,
    ) {
        if !ground_pos.is_finite() || !intensity_01.is_finite() || !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let intensity = intensity_01.clamp(0.0, 1.0);
        if intensity <= 0.01 {
            return;
        }
        let count = ((intensity * dt * 95.0).round() as usize).clamp(1, 12);
        let color = if is_snow {
            [0.86, 0.89, 0.94]
        } else {
            [0.64, 0.56, 0.45]
        };
        for _ in 0..count {
            if self.particles.len() >= MAX_PARTICLES {
                break;
            }
            let ang = self.next_rand01() * std::f32::consts::TAU;
            let rad = 0.6 + self.next_rand01() * 2.8;
            let spd = 9.0 + self.next_rand01() * 6.0;
            let vy = 0.5 + self.next_rand01() * 0.9;
            let lifetime = 0.75 + self.next_rand01() * 0.65;
            let seed = self.next_rand01();
            let dir = Vec3::new(ang.cos(), 0.0, ang.sin());
            self.particles.push(Particle {
                pos: ground_pos + dir * rad + Vec3::Y * 0.25,
                vel: dir * spd + Vec3::Y * vy,
                age: 0.0,
                lifetime,
                size_start: 0.65,
                size_end: 2.8,
                color,
                base_alpha: (0.28 + 0.34 * intensity).clamp(0.0, 0.65),
                gravity: -0.35,
                drag: 2.2,
                mode: if is_snow { 3.0 } else { 1.0 },
                seed,
                stop_y: None,
                mass: 1.0,
                wind_strength: 0.45,
            });
        }
    }

    /// Advances active particles and emits new skidmark ribbon segments + surface-aware wheel
    /// spray plumes/clods for the 4 wheels.
    pub(crate) fn update(&mut self, wheels: &[WheelEffectInput; 4], dt: f32) {
        if !dt.is_finite() {
            return;
        }
        let dt = dt.clamp(0.0, 0.1);
        if dt <= 1e-6 {
            return;
        }

        // 1. Advance and expire existing particles.
        let mut i = 0;
        while i < self.particles.len() {
            let p = &mut self.particles[i];
            p.age += dt;
            if !p.age.is_finite() || p.age >= p.lifetime || !p.pos.is_finite() || !p.vel.is_finite() {
                self.particles.swap_remove(i);
                continue;
            }
            let damping = (-p.drag * dt).exp();
            p.vel *= damping;
            // Retail particle affector type 4 (`RBR!0x005d8b00`, `STAGE-B-S6-8`): horizontal wind
            // drag on XZ only (`alpha = clamp(affector.strength * dt / particle.mass, 0.0, 1.0)`),
            // discarding Z-up vertical drag.
            if (p.mode <= 4.5 || (p.mode - 9.0).abs() < 0.1)
                && self.wind_render.length_squared() > 1e-4
                && p.wind_strength > 0.0
            {
                let k = (p.wind_strength * dt / p.mass.max(1e-3)).clamp(0.0, 1.0);
                p.vel.x += (self.wind_render.x - p.vel.x) * k;
                p.vel.z += (self.wind_render.z - p.vel.z) * k;
            }
            p.vel.y += p.gravity * dt;
            p.pos += p.vel * dt;
            if let Some(floor_y) = p.stop_y
                && p.pos.y <= floor_y
            {
                p.pos.y = floor_y;
                p.vel = Vec3::ZERO;
                p.gravity = 0.0;
            }
            i += 1;
        }

        // 1b. Age and expire existing 8 twin-curtain water-crossing splash ribbons (`RBR!0x005ef450`).
        self.splash_time_s = (self.splash_time_s + dt) % 1000.0;
        for sheet in &mut self.splash_sheets {
            sheet.age_and_expire(dt);
        }

        // 2. Process each wheel for skidmarks & surface-aware particle emission.
        for (wi, w) in wheels.iter().enumerate() {
            if !w.grounded
                || !w.normal_load.is_finite()
                || w.normal_load < 350.0
                || !w.contact_pos.is_finite()
                || !w.velocity.is_finite()
            {
                self.wheel_anchors[wi] = None;
                continue;
            }

            let speed = w.velocity.length();
            let slip_r = if w.slip_ratio.is_finite() {
                w.slip_ratio.abs()
            } else {
                0.0
            };
            let slip_a = if w.slip_angle.is_finite() {
                w.slip_angle.abs()
            } else {
                0.0
            };
            let slip_mag = slip_r.hypot(slip_a * 1.35);
            let water_depth_m = if w.water_depth_m.is_finite() {
                w.water_depth_m.max(0.0)
            } else {
                0.0
            };
            let tyre_width = if w.tyre_width.is_finite() {
                w.tyre_width
            } else {
                0.24
            };
            let contact_n = if w.contact_normal.is_finite() {
                w.contact_normal.normalize_or(Vec3::Y)
            } else {
                Vec3::Y
            };
            let effective_surface = if water_depth_m > 0.03 {
                EffectSurfaceKind::Water
            } else {
                w.surface
            };

            // ---- Skidmark / Tyre-Rut Ribbon (`RBR!0x005e30d0`, `0x005e2a30`, `ngp_dll:0x10038ba0`) ----
            let ps_preset = self
                .skidmark_table
                .as_ref()
                .and_then(|t| {
                    w.material_id
                        .and_then(|mid| t.lookup_material(mid))
                        .or_else(|| t.lookup_surface(effective_surface))
                })
                .copied();
            let (skid_color, skid_alpha, skid_strip, flush_interval_s_opt, half_w) =
                if let Some(preset) = ps_preset {
                    let (_, base_a) = skid_style(effective_surface, slip_mag, speed);
                    // Retail `0x005e3143..0x005e3184`: drive alpha from rubber wear, loose surface
                    // depth, and loose dirt flow channels (synthesizing from slip/speed when caller
                    // passes zeros in synthetic tests).
                    let rubber = if w.rubber_wear > 0.0 {
                        w.rubber_wear
                    } else {
                        slip_mag
                    };
                    let depth = if w.loose_depth > 0.0 {
                        w.loose_depth
                    } else if matches!(
                        effective_surface,
                        EffectSurfaceKind::Gravel | EffectSurfaceKind::Dirt | EffectSurfaceKind::Snow
                    ) {
                        (0.35 + slip_mag * 0.5).clamp(0.0, 1.0)
                    } else {
                        water_depth_m
                    };
                    let dirt = if w.dirt_flow > 0.0 {
                        w.dirt_flow
                    } else {
                        (slip_mag * (speed / 12.0).clamp(0.0, 2.0)).clamp(0.0, 4.0)
                    };
                    let ps_a = preset.eval_alpha(rubber, depth, dirt);
                    let a = if base_a > 0.04 || ps_a > 0.04 {
                        ps_a.max(base_a * 0.65).clamp(0.0, 0.90)
                    } else {
                        0.0
                    };
                    // Retail `0x005e3273..0x005e335a`: half-width = `0.5 * tyre_width * size_modifier`.
                    let hw = (0.5 * tyre_width * preset.size_modifier.max(0.25)).clamp(0.08, 0.45);
                    (
                        preset.rgb,
                        a,
                        (preset.texture_index.min(7)) as f32,
                        Some(preset.flush_interval_s.clamp(0.05, 1.0)),
                        hw,
                    )
                } else {
                    let (c, a) = skid_style(effective_surface, slip_mag, speed);
                    (
                        c,
                        a,
                        skid_strip_index(effective_surface),
                        None,
                        (tyre_width * 0.52).clamp(0.08, 0.24),
                    )
                };
            if skid_alpha > 0.04 {
                let n = contact_n;
                // Retail `RBR!0x005e9010` / `0x739958`: 0.03 m Z-lift above road surface.
                let lifted = w.contact_pos + n * 0.03;

                if let Some(mut prev) = self.wheel_anchors[wi] {
                    prev.elapsed_s += dt;
                    let delta = lifted - prev.pos;
                    let dist = delta.length();
                    let should_flush = if let Some(flush_s) = flush_interval_s_opt {
                        (prev.elapsed_s >= flush_s && (0.05..=4.0).contains(&dist))
                            || (0.85..=4.0).contains(&dist)
                    } else {
                        (0.22..=4.0).contains(&dist)
                    };
                    if should_flush {
                        let fwd = delta / dist;
                        let mut right = n.cross(fwd).normalize_or(prev.right);
                        // Avoid self-intersecting bowtie twists on 180° hairpin/reverse turns by
                        // keeping ribbon orientation continuous across sharp direction reversals.
                        if right.dot(prev.right) < 0.0 {
                            right = -right;
                        }
                        // Retail `RBR!0x005e9120` / `NGP!0x1003b2b0` aspect-preserving V tiling:
                        // `v1 = v0 + 2.0 * dist / width` (`width = 2.0 * half_w` => `dist / half_w`).
                        let v0 = prev.v_acc;
                        let v1 = v0 + dist / half_w.max(0.05);
                        let p0 = prev.pos - prev.right * half_w;
                        let p1 = prev.pos + prev.right * half_w;
                        let p2 = lifted + right * half_w;
                        let p3 = lifted - right * half_w;
                        let c_prev = [prev.color[0], prev.color[1], prev.color[2], prev.alpha];
                        let c_cur = [skid_color[0], skid_color[1], skid_color[2], skid_alpha];
                        let strip = skid_strip;
                        let quad = SkidQuad {
                            v: [
                                EffectVertex {
                                    position: p0.to_array(),
                                    uv: [0.0, v0],
                                    color: c_prev,
                                    params: [0.0, strip],
                                },
                                EffectVertex {
                                    position: p1.to_array(),
                                    uv: [1.0, v0],
                                    color: c_prev,
                                    params: [0.0, strip],
                                },
                                EffectVertex {
                                    position: p2.to_array(),
                                    uv: [1.0, v1],
                                    color: c_cur,
                                    params: [0.0, strip],
                                },
                                EffectVertex {
                                    position: p3.to_array(),
                                    uv: [0.0, v1],
                                    color: c_cur,
                                    params: [0.0, strip],
                                },
                            ],
                        };
                        self.push_skid_quad(quad);
                        self.wheel_anchors[wi] = Some(SkidAnchor {
                            pos: lifted,
                            right,
                            color: skid_color,
                            alpha: skid_alpha,
                            v_acc: v1 % 64.0,
                            elapsed_s: 0.0,
                        });
                    } else if dist > 4.0 {
                        // Discontinuity (reset / stage teleport): start fresh anchor.
                        self.wheel_anchors[wi] = None;
                    } else {
                        self.wheel_anchors[wi] = Some(prev);
                    }
                } else if speed > 0.6 {
                    let fwd = (w.velocity - n * w.velocity.dot(n)).normalize_or(Vec3::Z);
                    let right = n.cross(fwd).normalize_or(Vec3::X);
                    self.wheel_anchors[wi] = Some(SkidAnchor {
                        pos: lifted,
                        right,
                        color: skid_color,
                        alpha: skid_alpha,
                        v_acc: 0.0,
                        elapsed_s: 0.0,
                    });
                }
            } else {
                self.wheel_anchors[wi] = None;
            }

            // ---- Twin-Curtain 3D Water-Crossing Splash Ribbons (`RBR!0x005de140`, `0x005ea3c0`) ----
            let in_water = water_depth_m > 0.03 && speed > 1.5;
            let raw_flow = if in_water {
                let d_norm = eval_splash_depth_lut(water_depth_m);
                let s_norm = (speed / 14.0).clamp(0.18, 2.2);
                d_norm * s_norm
            } else {
                0.0
            };
            let smooth_k = (1.0 - (-dt * 12.0).exp()).clamp(0.0, 1.0);
            self.splash_flow[wi] += (raw_flow - self.splash_flow[wi]) * smooth_k;
            if in_water && self.splash_flow[wi] > 1e-4 {
                self.splash_push_accum[wi] += dt;
                let left_idx = wi * 2;
                let right_idx = wi * 2 + 1;
                let need_seed = self.splash_sheets[left_idx].slices.is_empty();
                if need_seed || self.splash_push_accum[wi] >= SPLASH_PUSH_CADENCE_S {
                    if !need_seed {
                        self.splash_push_accum[wi] =
                            (self.splash_push_accum[wi] - SPLASH_PUSH_CADENCE_S).min(SPLASH_PUSH_CADENCE_S);
                    } else {
                        self.splash_push_accum[wi] = 0.0;
                    }
                    let fwd_w = w.velocity.normalize_or(Vec3::Z);
                    let side_w = Vec3::Y.cross(fwd_w).normalize_or(Vec3::X);
                    let flow = self.splash_flow[wi].clamp(0.15, 2.2);
                    let intensity = (flow * 0.65).clamp(0.25, 1.0);
                    for (side_slot, side_sign) in [(left_idx, -1.0f32), (right_idx, 1.0f32)] {
                        let base_pos = w.contact_pos
                            + side_w * (side_sign * 0.16)
                            + Vec3::Y * 0.06;
                        let vel_out = side_w * (side_sign * (2.5 + 2.3 * flow));
                        let vel_fwd = w.velocity * 0.30 - fwd_w * (1.1 + 0.6 * flow);
                        let vel_up = Vec3::Y * (4.4 + 3.0 * flow);
                        self.splash_sheets[side_slot].push_slice(
                            base_pos,
                            vel_out + vel_fwd + vel_up,
                            intensity,
                        );
                    }
                }
            } else {
                self.splash_push_accum[wi] = 0.0;
            }

            // ---- Surface-Aware Wheel Spray Particles (`RBR!0x005ddba0`/`0x005ddc60`) ----
            let base_rate = particle_emit_rate(effective_surface, speed, slip_mag, water_depth_m);
            let mut matched_ps_class: Option<(f32, f32, [f32; 3])> = None;
            let rate = if let Some(mid) = w.material_id
                && let Some(table) = self.skidmark_table.as_ref()
                && let Some(handler) = table.lookup_signal_handler(mid)
            {
                if let Some(pc) = table.lookup_particle_class_for_emitter(&handler.emitter_name) {
                    let c = pc.color.start_rgba;
                    let rgb = if c[0] + c[1] + c[2] > 0.01 {
                        [c[0].clamp(0.0, 1.0), c[1].clamp(0.0, 1.0), c[2].clamp(0.0, 1.0)]
                    } else {
                        [0.0; 3]
                    };
                    matched_ps_class = Some((pc.life_time, pc.weight, rgb));
                }
                let mass_flow = if w.dirt_flow > 0.0 {
                    w.dirt_flow
                } else {
                    (slip_mag * speed * 0.08).clamp(0.0, 3.0)
                };
                let smoke_flow = if w.rubber_wear > 0.0 {
                    w.rubber_wear * speed
                } else {
                    (slip_mag * speed * 0.5).clamp(0.0, 40.0)
                };
                let sig_state = eval_ps_signal_handler_state(
                    handler,
                    mass_flow,
                    smoke_flow,
                    speed,
                    self.wheel_signal_rates[wi],
                );
                self.wheel_signal_rates[wi] = sig_state;
                // Exact `RBR!0x005ddd49..0x005ddec6`: when a stage `PS_*.ini` signal handler
                // matches, emit `sig_state.max(0.0)` directly without overriding legitimate
                // zero/negative suppression with heuristic `base_rate`.
                sig_state.max(0.0)
            } else {
                self.wheel_signal_rates[wi] = 0.0;
                base_rate
            };
            if rate.is_finite() && rate > 0.1 {
                if !self.emit_accum[wi].is_finite() {
                    self.emit_accum[wi] = 0.0;
                }
                self.emit_accum[wi] = (self.emit_accum[wi] + rate * dt).min(12.0);
                let count = self.emit_accum[wi].floor() as usize;
                self.emit_accum[wi] -= count as f32;
                let fwd = w.velocity.normalize_or(Vec3::Z);
                let side = Vec3::Y.cross(fwd).normalize_or(Vec3::X);
                let origin = if w.spray_origin.is_finite()
                    && w.spray_origin.distance(w.contact_pos) < 1.8
                {
                    w.spray_origin
                } else {
                    w.contact_pos + Vec3::Y * 0.18
                };

                for _ in 0..count {
                    self.spawn_wheel_particle(
                        effective_surface,
                        origin,
                        w.velocity,
                        fwd,
                        side,
                        speed,
                        slip_mag,
                        matched_ps_class,
                    );
                }
            }
        }
    }

    fn push_skid_quad(&mut self, quad: SkidQuad) {
        if self.skid_ring.len() < MAX_SKID_SEGMENTS {
            self.skid_ring.push(quad);
        } else {
            self.skid_ring[self.skid_cursor] = quad;
            self.skid_cursor = (self.skid_cursor + 1) % MAX_SKID_SEGMENTS;
        }
        self.skid_dirty = true;
    }

    #[allow(clippy::too_many_arguments)]
    fn spawn_wheel_particle(
        &mut self,
        surface: EffectSurfaceKind,
        origin: Vec3,
        vel: Vec3,
        fwd: Vec3,
        side: Vec3,
        speed: f32,
        slip_mag: f32,
        ps_class: Option<(f32, f32, [f32; 3])>,
    ) {
        if self.particles.len() >= MAX_PARTICLES {
            return;
        }
        let r0 = self.next_rand01() - 0.5;
        let r1 = self.next_rand01();
        let r2 = self.next_rand01() - 0.5;
        let seed = self.next_rand01();

        let jitter = side * (r0 * 0.24) + Vec3::Y * (r1 * 0.14);
        let kick_speed = (speed * 0.35 + slip_mag * 5.0).clamp(1.2, 12.0);

        let mut particle = match surface {
            EffectSurfaceKind::Gravel | EffectSurfaceKind::Dirt => {
                // 25% crisp flying gravel clods, 75% billowing tan dust cloud plumes.
                if seed < 0.26 {
                    let color = if surface == EffectSurfaceKind::Gravel {
                        [0.34, 0.30, 0.25]
                    } else {
                        [0.28, 0.22, 0.16]
                    };
                    Particle {
                        pos: origin + jitter,
                        vel: vel * 0.30 - fwd * (kick_speed * 0.85) + side * (r2 * 2.4)
                            + Vec3::Y * (1.8 + r1 * 2.6),
                        age: 0.0,
                        lifetime: 0.45 + r1 * 0.35,
                        size_start: 0.06 + r1 * 0.04,
                        size_end: 0.05 + r1 * 0.03,
                        color,
                        base_alpha: 0.88,
                        gravity: -9.81,
                        drag: 0.6,
                        mode: 5.0,
                        seed,
                        stop_y: None,
                        mass: 4.0,
                        wind_strength: 0.1,
                    }
                } else {
                    let color = if surface == EffectSurfaceKind::Gravel {
                        [0.64, 0.56, 0.44]
                    } else {
                        [0.52, 0.42, 0.31]
                    };
                    let intensity = ((speed / 24.0) + slip_mag * 0.65).clamp(0.25, 1.0);
                    Particle {
                        pos: origin + jitter,
                        vel: vel * 0.22 - fwd * (kick_speed * 0.40) + side * (r2 * 1.4)
                            + Vec3::Y * (0.7 + r1 * 1.4),
                        age: 0.0,
                        lifetime: 0.95 + r1 * 0.75,
                        size_start: 0.34 + r1 * 0.18,
                        size_end: 1.65 + r1 * 0.85,
                        color,
                        base_alpha: 0.38 * intensity,
                        gravity: -0.35,
                        drag: 1.65,
                        mode: 1.0,
                        seed,
                        stop_y: None,
                        mass: 1.0,
                        wind_strength: 0.45,
                    }
                }
            }
            EffectSurfaceKind::Snow => {
                let intensity = ((speed / 22.0) + slip_mag * 0.65).clamp(0.30, 1.0);
                Particle {
                    pos: origin + jitter,
                    vel: vel * 0.28 - fwd * (kick_speed * 0.45) + side * (r2 * 1.7)
                        + Vec3::Y * (1.0 + r1 * 1.8),
                    age: 0.0,
                    lifetime: 0.85 + r1 * 0.65,
                    size_start: 0.38 + r1 * 0.18,
                    size_end: 1.85 + r1 * 0.75,
                    color: [0.88, 0.93, 0.99],
                    base_alpha: 0.48 * intensity,
                    gravity: -0.85,
                    drag: 1.8,
                    mode: 3.0,
                    seed,
                    stop_y: None,
                    mass: 0.8,
                    wind_strength: 0.55,
                }
            }
            EffectSurfaceKind::Water => {
                let is_drop = seed < 0.32;
                Particle {
                    pos: origin + jitter,
                    vel: vel * 0.35 - fwd * (kick_speed * 0.55) + side * (r2 * 3.0)
                        + Vec3::Y * (2.2 + r1 * 3.2),
                    age: 0.0,
                    lifetime: if is_drop { 0.45 + r1 * 0.25 } else { 0.75 + r1 * 0.5 },
                    size_start: if is_drop { 0.07 } else { 0.36 + r1 * 0.16 },
                    size_end: if is_drop { 0.06 } else { 1.45 + r1 * 0.65 },
                    color: [0.80, 0.88, 0.94],
                    base_alpha: if is_drop { 0.75 } else { 0.46 },
                    gravity: if is_drop { -9.81 } else { -2.4 },
                    drag: if is_drop { 0.8 } else { 1.9 },
                    mode: if is_drop { 5.0 } else { 4.0 },
                    seed,
                    stop_y: None,
                    mass: if is_drop { 3.0 } else { 1.0 },
                    wind_strength: if is_drop { 0.15 } else { 0.45 },
                }
            }
            EffectSurfaceKind::Tarmac => {
                // Tyre smoke on hard tarmac slip / braking lockups.
                let smoke_strength = ((slip_mag - 0.22) * 1.6).clamp(0.18, 1.0);
                Particle {
                    pos: origin + jitter * 0.6,
                    vel: vel * 0.18 - fwd * (kick_speed * 0.25) + side * (r2 * 0.9)
                        + Vec3::Y * (0.45 + r1 * 0.85),
                    age: 0.0,
                    lifetime: 0.75 + r1 * 0.55,
                    size_start: 0.28 + r1 * 0.14,
                    size_end: 1.35 + r1 * 0.55,
                    color: [0.76, 0.78, 0.82],
                    base_alpha: 0.36 * smoke_strength,
                    gravity: 0.25,
                    drag: 1.9,
                    mode: 2.0,
                    seed,
                    stop_y: None,
                    mass: 0.85,
                    wind_strength: 0.50,
                }
            }
            EffectSurfaceKind::Grass => {
                let is_clod = seed < 0.45;
                Particle {
                    pos: origin + jitter,
                    vel: vel * 0.25 - fwd * (kick_speed * 0.65) + side * (r2 * 2.1)
                        + Vec3::Y * (1.2 + r1 * 2.0),
                    age: 0.0,
                    lifetime: if is_clod { 0.5 + r1 * 0.3 } else { 0.85 + r1 * 0.45 },
                    size_start: if is_clod { 0.07 } else { 0.28 },
                    size_end: if is_clod { 0.06 } else { 1.15 },
                    color: if is_clod {
                        [0.24, 0.30, 0.15]
                    } else {
                        [0.44, 0.41, 0.30]
                    },
                    base_alpha: if is_clod { 0.82 } else { 0.30 },
                    gravity: if is_clod { -9.81 } else { -0.8 },
                    drag: if is_clod { 0.7 } else { 1.8 },
                    mode: if is_clod { 5.0 } else { 1.0 },
                    seed,
                    stop_y: None,
                    mass: if is_clod { 4.0 } else { 1.0 },
                    wind_strength: if is_clod { 0.10 } else { 0.45 },
                }
            }
        };
        if let Some((life_time, weight, rgb)) = ps_class {
            if life_time.is_finite() && life_time > 0.05 {
                particle.lifetime = life_time.clamp(0.1, 8.0);
            }
            if weight.is_finite() && weight > 0.005 {
                particle.mass = weight.clamp(0.01, 20.0);
            }
            if rgb[0] + rgb[1] + rgb[2] > 0.01 {
                // Blend authored `; Particle Classes` RGB tint with baseline surface shade.
                for (dst, &src) in particle.color[..3].iter_mut().zip(rgb.iter()) {
                    *dst = 0.5 * *dst + 0.5 * src;
                }
            }
        }
        self.particles.push(particle);
    }

    /// Uploads skidmarks, particles, splashes, and 3D precipitation using optional extra
    /// multi-view forward directions (`openRBRTriples` / `openRBRVR`) so side monitors do not
    /// cull precipitation outside the center camera cone and billboards avoid `cos(angle)` skew.
    pub(crate) fn upload(
        &mut self,
        queue: &wgpu::Queue,
        camera: &Camera,
        extra_view_fwds: &[Vec3],
    ) {
        if self.skid_dirty {
            self.skid_verts_scratch.clear();
            // Iterate oldest -> newest across ring wrap so newer skidmarks always blend over older ones,
            // applying retail/NGP oldest-32-segment linear alpha fade `(i + 1) / 32.0` (`NGP!0x1003b420`).
            let (tail, head) = if self.skid_ring.len() == MAX_SKID_SEGMENTS && self.skid_cursor > 0 {
                let split = self.skid_cursor.min(self.skid_ring.len());
                (&self.skid_ring[split..], &self.skid_ring[..split])
            } else {
                (self.skid_ring.as_slice(), &[][..])
            };
            let total_skids = tail.len() + head.len();
            let fade_tail = total_skids >= MAX_SKID_SEGMENTS - 32;
            for (idx, q) in tail.iter().chain(head.iter()).enumerate() {
                if fade_tail && idx < 32 {
                    let fade = (idx + 1) as f32 * 0.03125;
                    let mut faded = q.v;
                    for v in &mut faded {
                        v.color[3] *= fade;
                    }
                    self.skid_verts_scratch.extend_from_slice(&faded);
                } else {
                    self.skid_verts_scratch.extend_from_slice(&q.v);
                }
            }
            self.active_skid_indices = ((self.skid_verts_scratch.len() / 4) * 6) as u32;
            if !self.skid_verts_scratch.is_empty() {
                queue.write_buffer(&self.skid_vb, 0, bytemuck::cast_slice(&self.skid_verts_scratch));
            }
            self.skid_dirty = false;
        }

        self.particle_verts_scratch.clear();
        self.active_particle_indices = 0;
        self.active_additive_particle_start = 0;
        self.active_additive_particle_count = 0;
            let multi_view_wide = !extra_view_fwds.is_empty();
            let push_particle_quad = |verts: &mut Vec<EffectVertex>, p: Particle, cam_right: Vec3, cam_up: Vec3| {
                let t = (p.age / p.lifetime).clamp(0.0, 1.0);
                let size = p.size_start + (p.size_end - p.size_start) * t.sqrt();
                let half = size * 0.5;
                // Smooth fade-in over first 12%, gentle fade-out toward end of life.
                let fade_in = (t / 0.12).clamp(0.0, 1.0);
                let fade_out = (1.0 - t) * (1.0 - t * 0.35);
                let alpha = (p.base_alpha * fade_in * fade_out).clamp(0.0, 0.92);
                if alpha < 0.01 {
                    return;
                }
                let eff_right = if multi_view_wide {
                    let to_p = p.pos - camera.eye;
                    Vec3::Y.cross(to_p).normalize_or(cam_right)
                } else {
                    cam_right
                };
                // Retail velocity-stretched streak quad (`RBR!0x005edd20`: head -> head + vel * scale,
                // ribbon half-width = 0.025 m).
                if (p.mode - 6.0).abs() < 0.1 && p.vel.length_squared() > 0.25 {
                    let head = p.pos;
                    let tail = p.pos + p.vel * 0.04;
                    let side = eff_right * 0.025;
                    let col = [p.color[0], p.color[1], p.color[2], alpha];
                    let params = [p.mode, p.seed];
                    verts.push(EffectVertex {
                        position: (head - side).to_array(),
                        uv: [0.0, 0.0],
                        color: col,
                        params,
                    });
                    verts.push(EffectVertex {
                        position: (head + side).to_array(),
                        uv: [1.0, 0.0],
                        color: col,
                        params,
                    });
                    verts.push(EffectVertex {
                        position: (tail + side).to_array(),
                        uv: [1.0, 1.0],
                        color: col,
                        params,
                    });
                    verts.push(EffectVertex {
                        position: (tail - side).to_array(),
                        uv: [0.0, 1.0],
                        color: col,
                        params,
                    });
                    return;
                }
                let r = eff_right * half;
                let u = cam_up * half;
                let col = [p.color[0], p.color[1], p.color[2], alpha];
                let params = [p.mode, p.seed];
                verts.push(EffectVertex {
                    position: (p.pos - r + u).to_array(),
                    uv: [0.0, 0.0],
                    color: col,
                    params,
                });
                verts.push(EffectVertex {
                    position: (p.pos + r + u).to_array(),
                    uv: [1.0, 0.0],
                    color: col,
                    params,
                });
                verts.push(EffectVertex {
                    position: (p.pos + r - u).to_array(),
                    uv: [1.0, 1.0],
                    color: col,
                    params,
                });
                verts.push(EffectVertex {
                    position: (p.pos - r - u).to_array(),
                    uv: [0.0, 1.0],
                    color: col,
                    params,
                });
            };
        let is_additive_flame = |mode: f32| (9.5..11.5).contains(&mode);
        if !self.particles.is_empty() {
            let cam_right = camera.right();
            let cam_up = camera.up_vector();

            // Back-to-front ordering along view axis keeps translucent dust plumes artifact-free.
            self.particle_order_scratch.clear();
            for (idx, p) in self.particles.iter().enumerate() {
                self.particle_order_scratch
                    .push((idx, (p.pos - camera.eye).length_squared()));
            }
            self.particle_order_scratch
                .sort_by(|a, b| b.1.total_cmp(&a.1));

            // 1. Alpha-blended particles (dust, smoke, steam, debris).
            for i in 0..self.particle_order_scratch.len() {
                let idx = self.particle_order_scratch[i].0;
                let p = self.particles[idx];
                if !is_additive_flame(p.mode) {
                    push_particle_quad(&mut self.particle_verts_scratch, p, cam_right, cam_up);
                }
            }
        }

        // Dynamic roof whip antennas (`HedgeHog3D.dll!0x10019000`): rendered as tapered `#323232`
        // camera-facing quads in their own dedicated `antenna_vb` (`mode = 15.0`) inside post-shadow
        // car rendering — never gated by `ParticleQuality` or VR particle settings — with retail
        // distance fade `clamp(1.0 - (d - 1.5) / 30.0, 0.0, 1.0)`.
        self.antenna_verts_scratch.clear();
        self.active_antenna_indices = 0;
        if self.antenna_visible && !self.antennas.is_empty() {
            let car_pos = self.antenna_car_world.w_axis.truncate();
            let dist = (car_pos - camera.eye).length();
            let alpha = (1.0 - (dist - 1.5) * (1.0 / 30.0)).clamp(0.0, 1.0);
            if alpha > 0.01 {
                let col = [50.0 / 255.0, 50.0 / 255.0, 50.0 / 255.0, alpha * 0.92];
                let params = [15.0, 0.0];
                const HALF_RADII: [f32; 4] = [0.0055, 0.0045, 0.0035, 0.0022];
                for a in &self.antennas {
                    let wp = a.pos.map(|p| self.antenna_car_world.transform_point3(p));
                    for seg in 0..3 {
                        if self.antenna_verts_scratch.len() + 4 > MAX_ANTENNA_QUADS * 4 {
                            break;
                        }
                        let p0 = wp[seg];
                        let p1 = wp[seg + 1];
                        let dir = (p1 - p0).normalize_or(Vec3::Y);
                        let view = (camera.eye - (p0 + p1) * 0.5).normalize_or(Vec3::Z);
                        let side = dir.cross(view).normalize_or(camera.right());
                        let r0 = side * HALF_RADII[seg];
                        let r1 = side * HALF_RADII[seg + 1];
                        self.antenna_verts_scratch.push(EffectVertex {
                            position: (p0 - r0).to_array(),
                            uv: [0.0, 0.0],
                            color: col,
                            params,
                        });
                        self.antenna_verts_scratch.push(EffectVertex {
                            position: (p0 + r0).to_array(),
                            uv: [1.0, 0.0],
                            color: col,
                            params,
                        });
                        self.antenna_verts_scratch.push(EffectVertex {
                            position: (p1 + r1).to_array(),
                            uv: [1.0, 1.0],
                            color: col,
                            params,
                        });
                        self.antenna_verts_scratch.push(EffectVertex {
                            position: (p1 - r1).to_array(),
                            uv: [0.0, 1.0],
                            color: col,
                            params,
                        });
                    }
                }
            }
        }
        self.active_antenna_indices = ((self.antenna_verts_scratch.len() / 4) * 6) as u32;
        if !self.antenna_verts_scratch.is_empty() {
            queue.write_buffer(
                &self.antenna_vb,
                0,
                bytemuck::cast_slice(&self.antenna_verts_scratch),
            );
        }

        self.active_particle_indices = ((self.particle_verts_scratch.len() / 4) * 6) as u32;
        self.active_additive_particle_start = self.active_particle_indices;

        // 2. Additive-blended flame particles (`g_pop.dds`, `g_fire_64.dds`; `PS_British.ini` `BLEND_ADD`).
        if !self.particles.is_empty() {
            let cam_right = camera.right();
            let cam_up = camera.up_vector();
            for i in 0..self.particle_order_scratch.len() {
                if self.particle_verts_scratch.len() + 4 > MAX_PARTICLE_QUADS * 4 {
                    break;
                }
                let idx = self.particle_order_scratch[i].0;
                let p = self.particles[idx];
                if is_additive_flame(p.mode) {
                    push_particle_quad(&mut self.particle_verts_scratch, p, cam_right, cam_up);
                }
            }
        }
        let total_particle_indices = ((self.particle_verts_scratch.len() / 4) * 6) as u32;
        self.active_additive_particle_count =
            total_particle_indices.saturating_sub(self.active_additive_particle_start);
        if !self.particle_verts_scratch.is_empty() {
            queue.write_buffer(
                &self.particle_vb,
                0,
                bytemuck::cast_slice(&self.particle_verts_scratch),
            );
        }

        // Build curved 6-vertex parabolic cross-section ribbons for all active water-crossing sheets
        // (`RBR!0x005ea3c0..0x005ea720`: `t_min = max(age - 0.3, 0)`, `g = -20.81 m/s^2`).
        self.splash_verts_scratch.clear();
        self.splash_inds_scratch.clear();
        for sheet in &self.splash_sheets {
            let n_slices = sheet.slices.len();
            if n_slices < 2 {
                continue;
            }
            let base_v = self.splash_verts_scratch.len() as u32;
            for (si, slice) in sheet.slices.iter().enumerate() {
                let t_min = (slice.age - SPLASH_CURTAIN_WIDTH_S).max(0.0);
                let age_frac = ((SPLASH_MAX_AGE_S - slice.age) / SPLASH_MAX_AGE_S).clamp(0.0, 1.0);
                let end_fade = if si == 0 || si + 1 == n_slices {
                    0.15
                } else {
                    1.0
                };
                let alpha = (0.82 * slice.intensity * age_frac.sqrt() * end_fade).clamp(0.0, 0.90);
                let col = [0.88, 0.93, 0.97, alpha];
                let params = [8.0, self.splash_time_s];
                for vi in 0..SPLASH_VERTS_PER_SLICE {
                    let frac = vi as f32 * 0.2;
                    let t_i = slice.age + (t_min - slice.age) * frac;
                    let px = slice.pos0.x + slice.vel.x * t_i;
                    let pz = slice.pos0.z + slice.vel.z * t_i;
                    let py = (slice.pos0.y + 0.08).max(
                        slice.pos0.y
                            + slice.vel.y * t_i * age_frac
                            + 0.5 * SPLASH_GRAVITY * t_i * t_i,
                    );
                    self.splash_verts_scratch.push(EffectVertex {
                        position: [px, py, pz],
                        uv: [slice.u_coord, frac],
                        color: col,
                        params,
                    });
                }
            }
            let stride = SPLASH_VERTS_PER_SLICE as u32;
            for si in 0..(n_slices - 1) as u32 {
                let row0 = base_v + si * stride;
                let row1 = base_v + (si + 1) * stride;
                for vi in 0..(stride - 1) {
                    let i00 = row0 + vi;
                    let i01 = row0 + vi + 1;
                    let i10 = row1 + vi;
                    let i11 = row1 + vi + 1;
                    self.splash_inds_scratch
                        .extend_from_slice(&[i00, i10, i11, i00, i11, i01]);
                }
            }
        }
        self.active_splash_indices = self.splash_inds_scratch.len().min(MAX_SPLASH_INDICES) as u32;
        if self.active_splash_indices > 0 {
            let v_count = self.splash_verts_scratch.len().min(MAX_SPLASH_VERTS);
            queue.write_buffer(
                &self.splash_vb,
                0,
                bytemuck::cast_slice(&self.splash_verts_scratch[..v_count]),
            );
            queue.write_buffer(
                &self.splash_ib,
                0,
                bytemuck::cast_slice(&self.splash_inds_scratch[..self.active_splash_indices as usize]),
            );
        }

        // Build camera-relative 3D falling rain streaks or swirling snowflakes (`RBR!0x005e2850`).
        self.precip_verts_scratch.clear();
        self.active_precip_indices = 0;
        if self.precip_intensity > 0.01 {
            let headlight_quota = if self.headlight_beams.is_some() { 120usize } else { 0usize };
            let ambient_cap = MAX_PRECIP_PARTICLES.saturating_sub(headlight_quota);
            let count = ((ambient_cap as f32) * self.precip_intensity)
                .round()
                .clamp(0.0, ambient_cap as f32) as usize;
            let cam_fwd = camera.forward();
            let cam_right = camera.right();
            let cam_up = camera.up_vector();
            let active_precip_cfg = if self.precip_is_snow {
                self.precip_snow_cfg
            } else {
                self.precip_rain_cfg
            };
            // Retail `CPrecipBox::Init` (`RBR!0x005daa90`, `STAGE-B-S6-12`): `15.0 m` rain / `10.0 m` snow.
            let span_xz = if self.precip_is_snow { 10.0 } else { 15.0 };
            let span_y = active_precip_cfg.fall_height_m.clamp(4.0, 30.0);
            let fwd_shift = if multi_view_wide {
                // Keep precipitation box centered closer to the camera so angled side monitors
                // (`±60°`) remain filled across their entire horizontal field of view.
                active_precip_cfg.forward_dist_m.clamp(0.0, 4.0)
            } else {
                5.0 + active_precip_cfg.forward_dist_m.clamp(0.0, 10.0)
            };
            let box_center = camera.eye + cam_fwd * fwd_shift;
            let visible_in_any_view = |to_p: Vec3| -> bool {
                to_p.dot(cam_fwd) >= 0.35
                    || extra_view_fwds.iter().any(|&fwd| to_p.dot(fwd) >= 0.35)
            };
            let min_corner = box_center - Vec3::new(span_xz * 0.5, span_y * 0.42, span_xz * 0.5);
            let t = self.precip_time;
            let rel_vel = if active_precip_cfg.add_car_velocity {
                self.precip_vehicle_vel.clamp_length_max(32.0)
            } else {
                Vec3::ZERO
            };
            let wind_x_base = self.wind_render.x;
            let wind_z_base = self.wind_render.z;
            let wind_off_x = self.precip_wind_offset_xz.x;
            let wind_off_z = self.precip_wind_offset_xz.y;

            for idx in 0..count {
                let h0 = hash_u32_unit((idx as u32).wrapping_mul(0x9E37_79B1) ^ 0x1357_2468);
                let h1 = hash_u32_unit((idx as u32).wrapping_mul(0x85EB_CA6B) ^ 0x2468_1357);
                let h2 = hash_u32_unit((idx as u32).wrapping_mul(0xC2B2_AE35) ^ 0xFACE_B00C);
                let h3 = hash_u32_unit((idx as u32).wrapping_mul(0x27D4_EB2D) ^ 0xDEAD_BEEF);

                let (pos, v_dir, half_w, half_h, mode, alpha, color) = if self.precip_is_snow {
                    let fall_speed = 1.65 + h3 * 0.95;
                    let drift_x =
                        (t * (0.9 + h3 * 0.7) + h0 * 27.0).sin() * 1.1 + t * 0.65 + wind_off_x;
                    let drift_z =
                        (t * (0.8 + h1 * 0.6) + h2 * 31.0).cos() * 1.1 + t * 0.35 + wind_off_z;
                    let wx = min_corner.x
                        + (h0 * span_xz + drift_x - min_corner.x).rem_euclid(span_xz);
                    let wy = min_corner.y
                        + (h1 * span_y - t * fall_speed - min_corner.y).rem_euclid(span_y);
                    let wz = min_corner.z
                        + (h2 * span_xz + drift_z - min_corner.z).rem_euclid(span_xz);
                    let p = Vec3::new(wx, wy, wz);
                    let sz = 0.042 + h3 * 0.048;
                    (
                        p,
                        cam_up,
                        sz,
                        sz,
                        7.0,
                        (0.60 + h3 * 0.28) * (0.55 + 0.45 * self.precip_intensity),
                        [0.95, 0.97, 1.0],
                    )
                } else {
                    let fall_speed = 15.5 + h3 * 5.0;
                    let wind_x = 1.4 + wind_x_base;
                    let wind_z = 0.7 + wind_z_base;
                    let wx = min_corner.x
                        + (h0 * span_xz + t * 1.4 + wind_off_x - min_corner.x).rem_euclid(span_xz);
                    let wy = min_corner.y
                        + (h1 * span_y - t * fall_speed - min_corner.y).rem_euclid(span_y);
                    let wz = min_corner.z
                        + (h2 * span_xz + t * 0.7 + wind_off_z - min_corner.z).rem_euclid(span_xz);
                    let p = Vec3::new(wx, wy, wz);
                    let streak_vel = Vec3::new(wind_x, -fall_speed, wind_z) - rel_vel * 0.35;
                    let streak_dir = streak_vel.normalize_or(Vec3::NEG_Y);
                    let half_len = 0.22 + h3 * 0.14;
                    let half_thick = 0.0085 + h3 * 0.0045;
                    (
                        p,
                        streak_dir,
                        half_thick,
                        half_len,
                        6.0,
                        (0.36 + h3 * 0.26) * (0.55 + 0.45 * self.precip_intensity),
                        [0.84, 0.90, 0.98],
                    )
                };

                let to_p = pos - camera.eye;
                let dist_sq = to_p.length_squared();
                // Keep raindrops/snowflakes outside cockpit glass & avoid near-plane popping.
                if !pos.is_finite() || !dist_sq.is_finite() || dist_sq < 1.15 || dist_sq > (span_xz * span_xz) {
                    continue;
                }
                if !visible_in_any_view(to_p) {
                    continue;
                }
                let dist = dist_sq.sqrt();
                let dist_fade = (1.0 - (dist / span_xz)).clamp(0.0, 1.0);
                let final_alpha = (alpha * (0.35 + 0.65 * dist_fade)).clamp(0.0, 0.88);
                if !final_alpha.is_finite() || final_alpha < 0.02 {
                    continue;
                }

                let (r_vec, u_vec) = if self.precip_is_snow {
                    let eff_right = if multi_view_wide {
                        Vec3::Y.cross(to_p).normalize_or(cam_right)
                    } else {
                        cam_right
                    };
                    (eff_right * half_w, cam_up * half_h)
                } else {
                    let side = to_p.cross(v_dir).normalize_or(cam_right);
                    (side * half_w, v_dir * half_h)
                };

                let col = [color[0], color[1], color[2], final_alpha];
                let params = [mode, h3];
                self.precip_verts_scratch.push(EffectVertex {
                    position: (pos - r_vec + u_vec).to_array(),
                    uv: [0.0, 0.0],
                    color: col,
                    params,
                });
                self.precip_verts_scratch.push(EffectVertex {
                    position: (pos + r_vec + u_vec).to_array(),
                    uv: [1.0, 0.0],
                    color: col,
                    params,
                });
                self.precip_verts_scratch.push(EffectVertex {
                    position: (pos + r_vec - u_vec).to_array(),
                    uv: [1.0, 1.0],
                    color: col,
                    params,
                });
                self.precip_verts_scratch.push(EffectVertex {
                    position: (pos - r_vec - u_vec).to_array(),
                    uv: [0.0, 1.0],
                    color: col,
                    params,
                });
            }

            // Headlight-cone illuminated quartic-radius rain/snow (`RBR!0x005df0c0`):
            // `r = lerp(near_r, far_r, u^4)` sampled along `u * cone_len * 2.0` inside intact beams.
            if let Some((beam_active, beam_pos, beam_dir)) = self.headlight_beams {
                let hl_count = ((headlight_quota as f32) * self.precip_intensity)
                    .round()
                    .clamp(0.0, headlight_quota as f32) as usize;
                let near_r = 0.16f32;
                let far_r = 2.9f32;
                let cone_len = 14.0f32;
                for i in 0..hl_count {
                    let b = i & 1;
                    if !beam_active[b] {
                        continue;
                    }
                    let h0 = hash_u32_unit((i as u32).wrapping_mul(0x9E37_79B1) ^ 0x55AA_1234);
                    let h1 = hash_u32_unit((i as u32).wrapping_mul(0x85EB_CA6B) ^ 0xAA55_5678);
                    let h2 = hash_u32_unit((i as u32).wrapping_mul(0xC2B2_AE35) ^ 0x33CC_9ABC);
                    let h3 = hash_u32_unit((i as u32).wrapping_mul(0x27D4_EB2D) ^ 0x77EE_DEF0);
                    let fall_cyc = if self.precip_is_snow { 1.4 } else { 7.5 };
                    let u_t = (h0 + t * 0.25 * (0.6 + h3)).fract();
                    let r = near_r + (far_r - near_r) * u_t.powi(4);
                    let dir = beam_dir[b];
                    let side_a = dir.cross(Vec3::Y).normalize_or(cam_right);
                    let side_b = side_a.cross(dir).normalize_or(cam_up);
                    let ang = h1 * std::f32::consts::TAU;
                    let rad_j = (h2 * 2.0 - 1.0) * r;
                    let fall_off = ((h3 + t * fall_cyc).fract() - 0.5) * (r * 1.4 + 0.6);
                    let pos = beam_pos[b]
                        + dir * (u_t * cone_len * 2.0)
                        + side_a * (ang.cos() * rad_j)
                        + side_b * (ang.sin() * rad_j - fall_off * 0.35);
                    if !pos.is_finite() || !visible_in_any_view(pos - camera.eye) {
                        continue;
                    }
                    let beam_fade = (1.0 - u_t).powf(1.2) * (0.45 + 0.55 * self.precip_intensity);
                    let col = [1.0, 0.96, 0.86, beam_fade.clamp(0.05, 0.82)];
                    let (r_vec, u_vec, mode) = if self.precip_is_snow {
                        let sz = 0.036 + h3 * 0.034;
                        let eff_right = if multi_view_wide {
                            Vec3::Y.cross(pos - camera.eye).normalize_or(cam_right)
                        } else {
                            cam_right
                        };
                        (eff_right * sz, cam_up * sz, 7.0f32)
                    } else {
                        let v_dir = Vec3::new(wind_x_base, -16.0, wind_z_base) - rel_vel * 0.3;
                        let s_dir = v_dir.normalize_or(Vec3::NEG_Y);
                        let s_side = (pos - camera.eye).cross(s_dir).normalize_or(cam_right);
                        (s_side * 0.011, s_dir * 0.24, 6.0f32)
                    };
                    let params = [mode, h3];
                    self.precip_verts_scratch.push(EffectVertex {
                        position: (pos - r_vec + u_vec).to_array(),
                        uv: [0.0, 0.0],
                        color: col,
                        params,
                    });
                    self.precip_verts_scratch.push(EffectVertex {
                        position: (pos + r_vec + u_vec).to_array(),
                        uv: [1.0, 0.0],
                        color: col,
                        params,
                    });
                    self.precip_verts_scratch.push(EffectVertex {
                        position: (pos + r_vec - u_vec).to_array(),
                        uv: [1.0, 1.0],
                        color: col,
                        params,
                    });
                    self.precip_verts_scratch.push(EffectVertex {
                        position: (pos - r_vec - u_vec).to_array(),
                        uv: [0.0, 1.0],
                        color: col,
                        params,
                    });
                }
            }

            self.active_precip_indices = ((self.precip_verts_scratch.len() / 4) * 6) as u32;
            if !self.precip_verts_scratch.is_empty() {
                queue.write_buffer(
                    &self.precip_vb,
                    0,
                    bytemuck::cast_slice(&self.precip_verts_scratch),
                );
            }
        }
    }

    pub(crate) fn draw_skidmarks<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        frame_bg: &'a wgpu::BindGroup,
    ) -> bool {
        if self.active_skid_indices == 0 {
            return false;
        }
        pass.set_pipeline(&self.skid_pipeline);
        pass.set_bind_group(0, frame_bg, &[]);
        pass.set_bind_group(1, &self.atlas_bg, &[]);
        pass.set_vertex_buffer(0, self.skid_vb.slice(..));
        pass.set_index_buffer(self.quad_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.active_skid_indices, 0, 0..1);
        true
    }

    /// Renders dynamic roof whip antennas (`HedgeHog3D.dll!0x10015772 -> 0x10019000`) inside the
    /// post-shadow car pass, completely independent of `ParticleQuality` and VR particle gates.
    pub(crate) fn draw_car_antennas<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        frame_bg: &'a wgpu::BindGroup,
    ) -> bool {
        if self.active_antenna_indices == 0 {
            return false;
        }
        pass.set_pipeline(&self.particle_pipeline);
        pass.set_bind_group(0, frame_bg, &[]);
        pass.set_bind_group(1, &self.atlas_bg, &[]);
        pass.set_vertex_buffer(0, self.antenna_vb.slice(..));
        pass.set_index_buffer(self.quad_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.active_antenna_indices, 0, 0..1);
        true
    }

    /// Renders twin-curtain water-crossing splash sheets, wheel spray particles, and 3D rain/snow
    /// sharing a single pipeline and atlas bind-group (`0` extra pipelines).
    pub(crate) fn draw_particles_and_precipitation<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        frame_bg: &'a wgpu::BindGroup,
    ) -> bool {
        if self.active_particle_indices == 0
            && self.active_additive_particle_count == 0
            && self.active_precip_indices == 0
            && self.active_splash_indices == 0
        {
            return false;
        }
        pass.set_pipeline(&self.particle_pipeline);
        pass.set_bind_group(0, frame_bg, &[]);
        pass.set_bind_group(1, &self.atlas_bg, &[]);
        if self.active_splash_indices > 0 {
            pass.set_vertex_buffer(0, self.splash_vb.slice(..));
            pass.set_index_buffer(self.splash_ib.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..self.active_splash_indices, 0, 0..1);
        }
        if self.active_particle_indices > 0
            || self.active_additive_particle_count > 0
            || self.active_precip_indices > 0
        {
            pass.set_index_buffer(self.quad_ib.slice(..), wgpu::IndexFormat::Uint32);
            if self.active_particle_indices > 0 {
                pass.set_vertex_buffer(0, self.particle_vb.slice(..));
                pass.draw_indexed(0..self.active_particle_indices, 0, 0..1);
            }
            if self.active_precip_indices > 0 {
                pass.set_vertex_buffer(0, self.precip_vb.slice(..));
                pass.draw_indexed(0..self.active_precip_indices, 0, 0..1);
            }
            if self.active_additive_particle_count > 0 {
                pass.set_pipeline(&self.particle_additive_pipeline);
                pass.set_vertex_buffer(0, self.particle_vb.slice(..));
                let start = self.active_additive_particle_start;
                pass.draw_indexed(start..start + self.active_additive_particle_count, 0, 0..1);
            }
        }
        true
    }
}

/// Retail 6-point piecewise-linear water-depth splash flow LUT (`RBR!0x005de140`, `.data:0x007d64c0`,
/// `.rdata:0x0074d6c4..0x0074d724`: all 5 retail tables are identically `0.0` across `[0.0, 0.025]` m).
fn eval_splash_depth_lut(depth_m: f32) -> f32 {
    const BP: [f32; 6] = [0.0, 0.025, 0.06, 0.135, 0.20, 0.40];
    const VAL: [f32; 6] = [0.0, 0.0, 0.45, 0.85, 1.05, 1.40];
    if depth_m <= BP[0] {
        return 0.0;
    }
    for i in 0..5 {
        if depth_m <= BP[i + 1] {
            let t = (depth_m - BP[i]) / (BP[i + 1] - BP[i]);
            return VAL[i] + (VAL[i + 1] - VAL[i]) * t;
        }
    }
    VAL[5]
}

/// Maps `EffectSurfaceKind` to its matching column strip (`0..=7`) inside RBR's `256×64`
/// 8-column `Textures/particles.dat -> skidmarks.dds` atlas.
const fn skid_strip_index(surface: EffectSurfaceKind) -> f32 {
    match surface {
        EffectSurfaceKind::Tarmac => 4.0,
        EffectSurfaceKind::Gravel => 7.0,
        EffectSurfaceKind::Dirt | EffectSurfaceKind::Grass => 5.0,
        EffectSurfaceKind::Snow => 7.0,
        EffectSurfaceKind::Water => 1.0,
    }
}

fn skid_style(surface: EffectSurfaceKind, slip_mag: f32, speed: f32) -> ([f32; 3], f32) {
    match surface {
        EffectSurfaceKind::Tarmac => {
            if slip_mag < 0.16 || speed < 1.2 {
                return ([0.06, 0.06, 0.07], 0.0);
            }
            let a = ((slip_mag - 0.16) * 1.45).clamp(0.0, 0.78);
            ([0.05, 0.05, 0.06], a)
        }
        EffectSurfaceKind::Gravel => {
            if speed < 1.5 {
                return ([0.24, 0.19, 0.13], 0.0);
            }
            let base = ((speed - 1.5) / 14.0).clamp(0.0, 0.32);
            let slip_add = (slip_mag * 0.65).clamp(0.0, 0.42);
            ([0.24, 0.19, 0.13], (base + slip_add).clamp(0.0, 0.72))
        }
        EffectSurfaceKind::Dirt => {
            if speed < 1.5 {
                return ([0.19, 0.14, 0.09], 0.0);
            }
            let base = ((speed - 1.5) / 12.0).clamp(0.0, 0.38);
            let slip_add = (slip_mag * 0.65).clamp(0.0, 0.40);
            ([0.19, 0.14, 0.09], (base + slip_add).clamp(0.0, 0.75))
        }
        EffectSurfaceKind::Snow => {
            if speed < 1.0 {
                return ([0.44, 0.52, 0.64], 0.0);
            }
            let base = ((speed - 1.0) / 10.0).clamp(0.0, 0.42);
            let slip_add = (slip_mag * 0.55).clamp(0.0, 0.35);
            ([0.44, 0.52, 0.64], (base + slip_add).clamp(0.0, 0.74))
        }
        EffectSurfaceKind::Grass => {
            if speed < 1.5 {
                return ([0.16, 0.15, 0.09], 0.0);
            }
            let base = ((speed - 1.5) / 14.0).clamp(0.0, 0.30);
            let slip_add = (slip_mag * 0.55).clamp(0.0, 0.38);
            ([0.16, 0.15, 0.09], (base + slip_add).clamp(0.0, 0.68))
        }
        EffectSurfaceKind::Water => ([0.12, 0.16, 0.20], 0.0),
    }
}

fn particle_emit_rate(
    surface: EffectSurfaceKind,
    speed: f32,
    slip_mag: f32,
    water_depth_m: f32,
) -> f32 {
    match surface {
        EffectSurfaceKind::Water => {
            let depth_boost = (water_depth_m * 10.0).clamp(0.6, 2.5);
            ((speed * 2.8 + slip_mag * 18.0) * depth_boost).clamp(0.0, 55.0)
        }
        EffectSurfaceKind::Gravel | EffectSurfaceKind::Dirt => {
            if speed < 2.5 && slip_mag < 0.25 {
                0.0
            } else {
                (speed * 1.5 + slip_mag * 28.0).clamp(0.0, 48.0)
            }
        }
        EffectSurfaceKind::Snow => {
            if speed < 2.0 && slip_mag < 0.20 {
                0.0
            } else {
                (speed * 1.7 + slip_mag * 24.0).clamp(0.0, 50.0)
            }
        }
        EffectSurfaceKind::Tarmac => {
            if slip_mag < 0.26 || speed < 2.0 {
                0.0
            } else {
                ((slip_mag - 0.26) * 45.0).clamp(0.0, 32.0)
            }
        }
        EffectSurfaceKind::Grass => {
            if speed < 3.0 && slip_mag < 0.25 {
                0.0
            } else {
                (speed * 0.9 + slip_mag * 18.0).clamp(0.0, 30.0)
            }
        }
    }
}

#[inline]
fn hash_u32_unit(mut x: u32) -> f32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7FEB_352D);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846C_A68B);
    x ^= x >> 16;
    (x & 0x00FF_FFFF) as f32 * (1.0 / 16_777_216.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage1b3_m7_helicopter_downwash_emits_dust_and_snow_modes() {
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("test_frame_bgl"),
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
        let atlases = ShippedSpriteAtlases::load(None);
        let mut fx = EffectsRenderer::new(
            &device,
            &queue,
            &frame_bgl,
            wgpu::TextureFormat::Rgba8UnormSrgb,
            crate::renderer::preferred_depth_stencil_format(device.features()),
            1,
            &atlases,
        );
        fx.emit_helicopter_downwash(Vec3::ZERO, 1.0, false, 0.05);
        assert!(!fx.particles.is_empty(), "expected dust downwash particles");
        assert!(
            fx.particles.iter().all(|p| (p.mode - 1.0).abs() < 1e-4),
            "M7: non-snow helicopter downwash must emit dust mode=1.0 (not skidmark 0.0), got {:?}",
            fx.particles.first().map(|p| p.mode)
        );
        fx.particles.clear();
        fx.emit_helicopter_downwash(Vec3::ZERO, 1.0, true, 0.05);
        assert!(!fx.particles.is_empty(), "expected snow downwash particles");
        assert!(
            fx.particles.iter().all(|p| (p.mode - 3.0).abs() < 1e-4),
            "M7: snow helicopter downwash must emit snow mode=3.0 (not skidmark 0.0), got {:?}",
            fx.particles.first().map(|p| p.mode)
        );
    }

    #[test]
    fn stage1b3_m8_skid_strip_index_matches_ps_ini_columns() {
        assert_eq!(skid_strip_index(EffectSurfaceKind::Tarmac), 4.0);
        assert_eq!(skid_strip_index(EffectSurfaceKind::Gravel), 7.0);
        assert_eq!(skid_strip_index(EffectSurfaceKind::Grass), 5.0);
        assert_eq!(skid_strip_index(EffectSurfaceKind::Dirt), 5.0);
        assert_eq!(
            skid_strip_index(EffectSurfaceKind::Snow),
            7.0,
            "M8: PS_Arctic.ini / PS_BTBSnow.ini map Arctic/Snow skidmarks to column 7 (not 0)"
        );
        assert_eq!(
            skid_strip_index(EffectSurfaceKind::Water),
            1.0,
            "M8: PS_MontBlanc.ini maps wet/water skidmarks to column 1 (not 3)"
        );
    }

    #[test]
    fn stage1b3_l8_splash_depth_lut_zero_at_25mm_threshold() {
        assert_eq!(
            eval_splash_depth_lut(0.025),
            0.0,
            "L8: RBR!0x005de140 splash depth LUTs are all 0.0 across [0.0, 0.025] m"
        );
        assert_eq!(eval_splash_depth_lut(0.02), 0.0);
        assert!(eval_splash_depth_lut(0.06) > 0.0);
    }

    #[test]
    fn stage1d_b4_ngp_skidmark_fallback_and_wind_xz_drag_and_dls_emitter() {
        // 1. NGP 6-category skidmark synthesis on empty PS_MontBlanc_LOW-like INI (`ngp_dll:0x10038ba0`).
        let empty_ini = ParticleSystemIni::default();
        let meta = vec![
            (10u8, 1u8, true),  // Gravel, drivable
            (20u8, 2u8, true),  // Tarmac, drivable
            (30u8, 3u8, true),  // Snow, drivable
            (40u8, 4u8, true),  // Dirt, drivable
            (50u8, 5u8, true),  // Grass, drivable
            (60u8, 0u8, true),  // RoughOrUndefined, drivable
            (70u8, 2u8, false), // Non-drivable -> not rewritten
        ];
        let table = SkidmarkTable::from_particle_system_ini(&empty_ini, &meta);
        assert_eq!(table.presets.len(), 6);
        assert_eq!(table.lookup_material(10).expect("gravel").material_id, 0x11);
        assert_eq!(table.lookup_material(20).expect("tarmac").material_id, 0x25);
        assert_eq!(table.lookup_material(30).expect("snow").material_id, 0x67);
        assert_eq!(table.lookup_material(40).expect("dirt").material_id, 0x85);
        assert_eq!(table.lookup_material(50).expect("grass").material_id, 0x69);
        assert_eq!(table.lookup_material(60).expect("rough").material_id, 0x81);
        assert!(table.lookup_material(70).is_none());

        // 2. Signal handler rate (`RBR!0x005ddba0`).
        let sh = PsSignalHandler {
            material_id: 17,
            emitter_name: "gravel_dust".to_string(),
            mass_flow_reduction: 0.0,
            mass_flow_modifier: 10.0,
            mass_flow_perturbation: 0.0,
            smoke_flow_reduction: 0.0,
            smoke_flow_modifier: 0.5,
            smoke_flow_perturbation: 0.0,
            equalization: 0.5,
            velocity_modifier: 1.0,
            velocity_perturbation: 0.0,
            flags: 1,
            car_speed_factor: 0.2,
            speed_reduction: 0.0,
            speed_modifier: 0.2,
            limit: 20.0,
        };
        let r1 = eval_ps_signal_handler_rate(&sh, 0.5, 10.0, 10.0, 0.0);
        assert!((r1 - 6.0).abs() < 1e-4, "expected (5+5+2)*0.5 = 6.0, got {r1}");

        // 3. Horizontal XZ wind drag leaves Y velocity untouched (`0x005d8b00`), DLS emitter fades in within max_dist_sq.
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("b4_fx_bgl"),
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
        let atlases = ShippedSpriteAtlases::load(None);
        let mut fx = EffectsRenderer::new(
            &device,
            &queue,
            &frame_bgl,
            wgpu::TextureFormat::Rgba8UnormSrgb,
            crate::renderer::preferred_depth_stencil_format(device.features()),
            1,
            &atlases,
        );
        fx.set_wind_render(Vec3::new(10.0, 50.0, -6.0));
        fx.particles.push(Particle {
            pos: Vec3::new(0.0, 2.0, 0.0),
            vel: Vec3::ZERO,
            age: 0.0,
            lifetime: 5.0,
            size_start: 0.5,
            size_end: 1.0,
            color: [1.0; 3],
            base_alpha: 0.5,
            gravity: 0.0,
            drag: 0.0,
            mode: 1.0,
            seed: 0.5,
            stop_y: None,
            mass: 0.5,
            wind_strength: 1.0,
        });
        fx.update(&[WheelEffectInput::default(); 4], 0.1);
        // `alpha = clamp(1.0 * 0.1 / 0.5, 0, 1) = 0.2`: `vel.xz = wind_render.xz * 0.2`.
        assert!((fx.particles[0].vel.x - fx.wind_render.x * 0.2).abs() < 1e-4);
        assert!((fx.particles[0].vel.z - fx.wind_render.z * 0.2).abs() < 1e-4);
        assert_eq!(fx.particles[0].vel.y, 0.0, "0x005d8b00 must leave vertical velocity untouched");

        // Negative raw signal preserves signed state (`-2.0`) across ticks (`0x005ddd49..0x005ddec6`),
        // while emitted rate is clamped `>= 0.0`.
        let sh_neg = PsSignalHandler {
            mass_flow_reduction: -10.0,
            mass_flow_modifier: 1.0,
            equalization: 0.5,
            limit: 20.0,
            ..sh.clone()
        };
        let state_neg = eval_ps_signal_handler_state(&sh_neg, 0.0, 0.0, 0.0, 6.0);
        assert!(
            (state_neg - (-2.0)).abs() < 1e-5,
            "0x005ddd49 must preserve signed stored state (-2.0), got {state_neg}"
        );
        let r_decay = eval_ps_signal_handler_rate(&sh_neg, 0.0, 0.0, 0.0, 6.0);
        assert!((r_decay - 0.0).abs() < 1e-5, "0x005ddc60 must clamp emitted rate >= 0, got {r_decay}");

        fx.particles.clear();
        fx.set_dls_stage_emitters(vec![DlsStageEmitterSpec {
            name: "Chimney".to_string(),
            pos_render: Vec3::new(0.0, 5.0, -10.0),
            max_dist_sq: 10_000.0,
            rate_hz: 20.0,
            lifetime_s: 3.0,
            size_start: 0.5,
            size_end: 2.0,
            color: [0.75, 0.75, 0.78],
            base_alpha: 0.45,
            wind_strength: 0.5,
            particle_mass: 1.0,
        }]);
        // Exact retail `0x005e9490`: instant `0.0 s` switch (first 0.1 s step at 20 Hz spawns 2 particles!).
        fx.step_dls_stage_emitters(Vec3::ZERO, Vec3::NEG_Z, 0.1);
        assert_eq!(fx.dls_stage_emitters[0].gain, 1.0);
        assert!(!fx.particles.is_empty(), "in-range DLS emitter must switch on instantly (0.0 s)");

        // Regression A-H4: gusting wind at high `precip_time` must integrate smoothly via
        // `precip_wind_offset_xz`, never strobing by `t * d(wind)/dt`.
        fx.set_precipitation(false, 1.0);
        fx.precip_time = 250.0;
        fx.set_wind_render(Vec3::new(5.0, 0.0, 2.0));
        fx.step_precipitation(1.0 / 60.0, Vec3::ZERO);
        let off_a = fx.precip_wind_offset_xz;
        fx.set_wind_render(Vec3::new(-5.0, 0.0, -2.0));
        fx.step_precipitation(1.0 / 60.0, Vec3::ZERO);
        let off_b = fx.precip_wind_offset_xz;
        let step_dx = (off_b.x - off_a.x).abs().min(300.0 - (off_b.x - off_a.x).abs());
        assert!(
            step_dx < 0.25,
            "wind gust reversal at t=250s must shift precip smoothly (<0.25m), got {step_dx}"
        );
        // A5-O2-4: wrapping `precip_wind_offset_xz` across `300.0` must be continuous mod BOTH
        // retail `15.0 m` rain and `10.0 m` snow spans (pre-fix `440 % 15 == 5 m` jump).
        fx.precip_wind_offset_xz = Vec2::new(299.9, 0.0);
        fx.set_wind_render(Vec3::new(12.0, 0.0, 0.0));
        fx.step_precipitation(1.0 / 60.0, Vec3::ZERO);
        let wrapped_x = fx.precip_wind_offset_xz.x;
        assert!(wrapped_x < 1.0, "expected wrap past 300.0, got {wrapped_x}");
        for span in [15.0_f32, 10.0_f32] {
            let a = 299.9_f32.rem_euclid(span);
            let b = wrapped_x.rem_euclid(span);
            let diff = (b - a).abs().min(span - (b - a).abs());
            assert!(
                (diff - 0.2).abs() < 1e-3,
                "A5-O2-4: wrap across 300.0 must be continuous mod {span} m (got diff={diff})"
            );
        }

        // Regression A-M2: `clear()` resets DLS emitter gain & headlights; `reset_for_scene` clears skidmark_table.
        fx.set_skidmark_table(Some(SkidmarkTable::from_particle_system_ini(
            &ParticleSystemIni::default(),
            &[(22, 1, true)],
        )));
        fx.clear();
        assert!(fx.dls_stage_emitters.iter().all(|e| e.gain == 0.0 && e.emit_accum == 0.0));
        assert!(fx.headlight_beams.is_none());
        fx.reset_for_scene(false, 0.0);
        assert!(fx.skidmark_table.is_none());

        // Phase 2 `0x005dffd0` + `0x005dfb50`: `lookup_signal_handler` resolves through
        // `; Material Aliases` (`material_alias_lut`), independent of `; Skidmark Aliases`,
        // and `lookup_particle_class_for_emitter` resolves `; Particle Classes` metadata.
        let maps = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if maps.join("PS_Australia.ini").is_file() {
            let au_ini = rbr_formats::ini::parse_particle_system_ini(
                &std::fs::read(maps.join("PS_Australia.ini")).expect("read PS_Australia.ini"),
            );
            let au_table = SkidmarkTable::from_particle_system_ini(&au_ini, &[]);
            // Material 137 aliases -> 113 in `; Material Aliases` (and has a handler on 113)
            // while remaining 137 in `; Skidmark Aliases` (no direct handler on 137).
            let h137 = au_table
                .lookup_signal_handler(137)
                .expect("material 137 must resolve to signal handler 113 via Material Aliases");
            assert_eq!(h137.material_id, 113);
            let pc = au_table
                .lookup_particle_class_for_emitter(&h137.emitter_name)
                .expect("emitter must resolve to its authored Particle Class");
            assert!(pc.life_time > 0.0);
        }
    }

    #[test]
    fn outer_r4_a5_o4_2_break_skid_anchors_clears_airborne_particles_and_accumulators() {
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("o4_a5_2_fx_bgl"),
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
        let atlases = ShippedSpriteAtlases::load(None);
        let mut fx = EffectsRenderer::new(
            &device,
            &queue,
            &frame_bgl,
            wgpu::TextureFormat::Rgba8UnormSrgb,
            crate::renderer::preferred_depth_stencil_format(device.features()),
            1,
            &atlases,
        );
        // Emit skidmark segments + airborne dust particles + non-zero accumulators.
        let w = WheelEffectInput {
            grounded: true,
            contact_pos: Vec3::new(0.0, 0.0, -1.0),
            contact_normal: Vec3::Y,
            spray_origin: Vec3::new(0.0, 0.15, -1.0),
            velocity: Vec3::new(0.0, 0.0, -18.0),
            slip_ratio: 0.75,
            slip_angle: 0.25,
            normal_load: 4200.0,
            tyre_width: 0.22,
            surface: EffectSurfaceKind::Gravel,
            water_depth_m: 0.0,
            ..Default::default()
        };
        let mut w2 = w;
        w2.contact_pos.z = -1.6;
        w2.spray_origin.z = -1.6;
        fx.update(&[w, w, w, w], 0.05);
        fx.update(&[w2, w2, w2, w2], 0.05);
        fx.emit_helicopter_downwash(Vec3::ZERO, 1.0, false, 0.05);
        assert!(!fx.skid_ring.is_empty(), "precondition: skid strip recorded");
        assert!(!fx.particles.is_empty(), "precondition: airborne particles active");

        // `A5-O4-2`: break_skid_anchors() clears airborne particles & accumulators while keeping
        // existing ground skidmarks intact.
        fx.break_skid_anchors();
        assert_eq!(
            fx.particles.len(),
            0,
            "A5-O4-2: break_skid_anchors must purge airborne particles across teleport/seek"
        );
        assert!(
            !fx.skid_ring.is_empty(),
            "A5-O4-2: break_skid_anchors must preserve previously laid ground skidmarks"
        );
        assert_eq!(fx.emit_accum, [0.0; 4]);
        assert_eq!(fx.wheel_signal_rates, [0.0; 4]);
    }
}
