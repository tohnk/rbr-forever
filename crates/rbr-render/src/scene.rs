//! Unified GPU-ready scene representation shared by stage and car loaders.
//!
//! Provenance: hedgehog3d_dll:0x10080540, hedgehog3d_dll:0x10080670, hedgehog3d_dll:0x100806d0, hedgehog3d_dll:0x10001040, hedgehog3d_dll:0x1007a130, hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10066f00, hedgehog3d_dll:0x10067930, hedgehog3d_dll:0x10027590, hedgehog3d_dll:0x10027900, rbr_rx_dll:0x100198b0, rbr_rx_dll:0x10019c70, rbr_sse_non4gb:0x00445380, rbr_sse_non4gb:0x0043d550, rbr_sse_non4gb:0x005f71e0, rbr_sse_non4gb:0x005f7670, rbr_sse_non4gb:0x00602240

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use glam::{Mat3, Mat4, Vec3};
use rbr_formats::dds::DdsImage;
use rbr_formats::dls::DlsAnimationTrigger;
use rbr_formats::ini::{
    CarIniData, CarLightFlareDef, CarLightKind, TrackWeatherPreset, WeatherPresetKind,
};
use rbr_formats::lbs::{LbsAnimatedPlacement, LbsAnimationGroup, LbsUvAddressMode};
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgc::{SgcDeformData, SgcDetachablePanelKind};
use rbr_formats::sgs::SgsCharacter;

/// Total dynamic model matrix slots in `FrameUniform::models`:
/// - `0`: static world (`Identity`)
/// - `1`: car body
/// - `2..=5`: car wheels `[LF, RF, LB, RB]`
/// - `6`: ghost car body
/// - `7..=10`: ghost wheels `[LF, RF, LB, RB]`
/// - `11`: animated exterior steering wheel (`e_steeringwheel`)
/// - `12..=18`: 7 detachable car body panels (`SgcDetachablePanelKind::ALL`)
/// - `19`: camera-follow sky/cloud dome (`Mat4::from_translation(eye_pos)`, `CHH_KClouds`)
/// - `20`: animated exterior left windshield wiper (`e_wiper_l`)
/// - `21`: animated exterior right windshield wiper (`e_wiper_r`)
/// - `22`: animated cockpit interior steering wheel (`i_steeringwheel`)
/// - `23`: animated cockpit interior left windshield wiper (`i_wiper_l`)
/// - `24`: animated cockpit interior right windshield wiper (`i_wiper_r`)
/// - `25..=28`: non-spinning wheel-hub brake discs/uprights `[LF, RF, LB, RB]` (`e_brakedisc_*`)
/// - `29..=32`: wheel knuckle/upright assemblies `[LF, RF, LB, RB]` (`e_wheelgrunk_*`, `locomotion_dll:0x1001ba50`)
/// - `33..=48`: 16 articulated 2-point aim suspension linkages `corner*4 + part` (`e_wheel{hang,prop,stag,susp}_*`)
pub const MAX_MODEL_SLOTS: usize = 64;
/// Dynamic model slot for exterior steering wheel (`e_steeringwheel`).
pub const STEERING_WHEEL_SLOT: u32 = 11;
/// First dynamic model slot for detachable car panels (`12 + panel.index()`).
pub const DETACHABLE_PANEL_SLOT_BASE: u32 = 12;
/// Dynamic model slot translating camera-following cloud domes (`Maps/Clouds.lbs`) to `camera.eye`.
pub const CAMERA_FOLLOW_SLOT: u32 = 19;
/// Dynamic model slot for exterior left windshield wiper (`e_wiper_l`).
pub const WIPER_LEFT_SLOT: u32 = 20;
/// Dynamic model slot for exterior right windshield wiper (`e_wiper_r`).
pub const WIPER_RIGHT_SLOT: u32 = 21;
/// Dynamic model slot for interior cockpit steering wheel (`i_steeringwheel`).
pub const INTERIOR_STEERING_WHEEL_SLOT: u32 = 22;
/// Dynamic model slot for interior cockpit left windshield wiper (`i_wiper_l`).
pub const INTERIOR_WIPER_LEFT_SLOT: u32 = 23;
/// Dynamic model slot for interior cockpit right windshield wiper (`i_wiper_r`).
pub const INTERIOR_WIPER_RIGHT_SLOT: u32 = 24;
/// First dynamic model slot for wheel-hub brake discs (`25 + wheel_idx`, `RR-2`).
pub const BRAKEDISC_SLOT_BASE: u32 = 25;
/// First dynamic model slot for unsprung wheel knuckles/uprights (`29 + corner`, `e_wheelgrunk_*`).
pub const GRUNK_SLOT_BASE: u32 = 29;
/// First dynamic model slot for 2-point aim suspension linkages (`33 + corner * 4 + part`,
/// where `part = 0:hang, 1:prop, 2:stag, 3:susp`; `locomotion_dll:0x1001b880`/`0x1001ba50`).
pub const SUSP_LINK_SLOT_BASE: u32 = 33;

/// Per-car rest-pose metadata for one articulated wheel suspension linkage (`e_wheel{hang,prop,stag,susp}_*`,
/// `locomotion_dll:0x1001b880`, `0x1001ba50`, `0x1001d370`).
///
/// Provenance: locomotion_dll:0x1001b880, locomotion_dll:0x1001ba50, locomotion_dll:0x1001d370
#[derive(Debug, Clone, Copy)]
pub struct ArticulatedWheelLink {
    /// Corner index: `0=LF, 1=RF, 2=LB, 3=RB`.
    pub corner: u8,
    /// Linkage kind: `0=hang` (wishbone), `1=prop` (driveshaft), `2=stag` (tie rod), `3=susp` (strut).
    pub part: u8,
    /// Rest-pose pivot origin of the linkage node in car-local `.sgc` space (after `local_shift`).
    pub link_rest_pos: Vec3,
    /// Rest-pose aim target (`Point_e_wheel{part}_{c}`) in car-local `.sgc` space.
    pub target_rest_pos: Vec3,
    /// `true` for hub-mounted linkages (`hang/prop/stag`), `false` for chassis-mounted strut (`susp`).
    pub link_is_on_grunk: bool,
}

/// Computes the exact retail `CLM_CharacterCar::UpdateWheelAndSuspensionLinkages` (`0x1001ba50`)
/// orthonormal 3×3 aim basis in car-local space for linkage `(corner, part)` pointing from
/// `p_link` to `p_target`.
///
/// Provenance: locomotion_dll:0x1001ba50
#[must_use]
pub fn compute_linkage_aim_basis(
    corner: usize,
    part: u8,
    p_link: Vec3,
    p_target: Vec3,
) -> Option<Mat3> {
    let is_right = (corner % 2) == 1;
    let is_left = !is_right;
    let (aim_axis, up_axis, negate_aim) = if part == 3 {
        (1usize, 0usize, true)
    } else {
        (0usize, 1usize, is_left)
    };
    let mut dir = p_target - p_link;
    if negate_aim {
        dir = -dir;
    }
    let len_sq = dir.length_squared();
    if !len_sq.is_finite() || len_sq < 1e-10 {
        return None;
    }
    let mut basis = [Vec3::X, Vec3::Y, Vec3::Z];
    basis[aim_axis] = dir / len_sq.sqrt();

    let mut up_ref = match up_axis {
        0 => Vec3::X,
        1 => Vec3::Y,
        _ => Vec3::Z,
    };
    if is_right {
        up_ref = -up_ref;
    }
    basis[up_axis] = up_ref;

    let third = 2usize; // always Z for (aim=0, up=1) and (aim=1, up=0)
    let mut c3 = basis[(third + 1) % 3].cross(basis[(third + 2) % 3]);
    if c3.length_squared() < 1e-10 {
        // Fallback perpendicular vector when nearly collinear with up_ref.
        c3 = basis[aim_axis].cross(Vec3::Z);
        if c3.length_squared() < 1e-10 {
            c3 = basis[aim_axis].cross(Vec3::Y);
        }
    }
    basis[third] = c3.normalize_or_zero();
    basis[up_axis] = basis[(up_axis + 1) % 3]
        .cross(basis[(up_axis + 2) % 3])
        .normalize_or_zero();
    if basis[third].length_squared() < 0.5 || basis[up_axis].length_squared() < 0.5 {
        return None;
    }
    Some(Mat3::from_cols(basis[0], basis[1], basis[2]))
}

/// Computes the car-local transform for one [`ArticulatedWheelLink`] given the corner's unsprung
/// upright transform `local_grunk` (`locomotion_dll:0x1001ba50`). At rest (`local_grunk == I`),
/// returns exact `Mat4::IDENTITY`.
#[must_use]
pub fn eval_articulated_link_local_matrix(link: &ArticulatedWheelLink, local_grunk: Mat4) -> Mat4 {
    let (p_link, p_target) = if link.link_is_on_grunk {
        (
            local_grunk.transform_point3(link.link_rest_pos),
            link.target_rest_pos,
        )
    } else {
        (
            link.link_rest_pos,
            local_grunk.transform_point3(link.target_rest_pos),
        )
    };
    let Some(basis_rest) = compute_linkage_aim_basis(
        link.corner as usize,
        link.part,
        link.link_rest_pos,
        link.target_rest_pos,
    ) else {
        return if link.link_is_on_grunk {
            local_grunk
        } else {
            Mat4::IDENTITY
        };
    };
    let Some(basis_cur) =
        compute_linkage_aim_basis(link.corner as usize, link.part, p_link, p_target)
    else {
        return if link.link_is_on_grunk {
            local_grunk
        } else {
            Mat4::IDENTITY
        };
    };
    let delta_rot = basis_cur * basis_rest.transpose();
    Mat4::from_translation(p_link)
        * Mat4::from_mat3(delta_rot)
        * Mat4::from_translation(-link.link_rest_pos)
}

/// Per-lamp retail `CCarLightSystem` damage & visibility state (`RBR!0x004f20c0..0x004f22a0`, `RR-12`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CarLightDamageState {
    /// Front headlight bulb integrity `[LF, RF]`.
    pub headlight_works: [bool; 2],
    /// Front headlight glass lens integrity `[LF, RF]` (hides `lightglass_lf/rf` when `false`).
    pub headlight_glass_intact: [bool; 2],
    /// Rear brake/tail lamp bulb integrity `[LB, RB]`.
    pub taillight_works: [bool; 2],
    /// Rear taillight glass lens integrity `[LB, RB]` (hides `lightglass_lb/rb` when `false`).
    pub taillight_glass_intact: [bool; 2],
    /// Rear reverse lamp bulb integrity `[LB, RB]`.
    pub reverse_works: [bool; 2],
    /// Auxiliary night-stage bonnet lightpod (`extralight`) integrity.
    pub extralight_intact: bool,
}

impl Default for CarLightDamageState {
    fn default() -> Self {
        Self {
            headlight_works: [true; 2],
            headlight_glass_intact: [true; 2],
            taillight_works: [true; 2],
            taillight_glass_intact: [true; 2],
            reverse_works: [true; 2],
            extralight_intact: true,
        }
    }
}

/// Optional lamp-specific visibility role on a car `.sgc` mesh (`RR-12`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CarLampRole {
    /// `lightglass_lf` (hidden when `headlight_glass_intact[0] == false`).
    LightGlassFrontLeft,
    /// `lightglass_rf` (hidden when `headlight_glass_intact[1] == false`).
    LightGlassFrontRight,
    /// `lightglass_lb` / `lightglass_lr` (hidden when `taillight_glass_intact[0] == false`).
    LightGlassRearLeft,
    /// `lightglass_rb` / `lightglass_rr` (hidden when `taillight_glass_intact[1] == false`).
    LightGlassRearRight,
    /// Night-stage auxiliary lightpod mesh (`extralight`, shown when dusk/night & headlights on).
    ExtraLightPod,
    /// Thermal glowing brake rotor mesh (`e_brakedisc_{lf,rf,lb,rb}_lit`, `91/108` mod cars).
    /// Corner index `0=LF, 1=RF, 2=LB, 3=RB`; shown when `brake_surf_temp_k[corner] >= 573.15 K`.
    BrakeDiscLit(u8),
    /// Cold brake rotor mesh on cars whose INI bound it mutually exclusively to `SwitchBox=brake_*`;
    /// hidden while `BrakeDiscLit(corner)` is glowing hot so the two rotors never z-fight.
    BrakeDiscCold(u8),
}

/// Live vehicle lighting state driving `SwitchBox` mesh visibility and emissive light flares
/// (`HedgeHog3D.dll!0x10068e30`, `0x10016fd0`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VehicleLightState {
    pub brake: bool,
    pub reverse: bool,
    pub headlights: bool,
}

impl VehicleLightState {
    /// Returns whether a light of category `kind` is currently illuminated.
    #[must_use]
    pub const fn is_kind_on(self, kind: CarLightKind) -> bool {
        match kind {
            CarLightKind::Brake => self.brake,
            CarLightKind::Reverse => self.reverse,
            CarLightKind::Headlight | CarLightKind::Taillight => self.headlights,
            CarLightKind::LightGlass => true,
        }
    }
}

/// CPU-retained data needed to re-evaluate `HedgeHog3D.dll!0x10003b80` live vertex deformation
/// for one deformable `.sgc` car mesh and stream updated vertices into the GPU vertex buffer.
#[derive(Debug, Clone)]
pub struct DeformableCarMesh {
    /// Starting vertex index in `SceneData::vertices` / `Renderer::vertex_buffer`.
    pub vertex_start: u32,
    /// Original un-deformed GPU vertices (retaining base normals, UVs, and colors).
    pub base_vertices: Vec<GpuVertex>,
    /// Original mesh-local un-deformed vertex positions (in `.sgc` space prior to `mesh_mat`).
    pub local_base_positions: Vec<[f32; 3]>,
    /// Static transform mapping `.sgc` local vertex positions into car-local vertex buffer space.
    pub mesh_mat: Mat4,
    /// Pre-authored `.sgc` morph vectors + 64-zone vertex-weight lists (`HedgeHog3D.dll!0x1000acf0`).
    pub deform: SgcDeformData,
}

/// Interior rally crew seat role (`HedgeHog3D.dll!0x10007620`, `0x10066260`).
///
/// Allows hiding the driver mesh in driver-eye `Cockpit` camera (so the helmet/torso never clip
/// the lens) while keeping the co-driver visible in the passenger seat and rendering both crew
/// members from exterior cameras (`Chase`, `Hero`, `TV`, `Backseat`, `Free`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CrewRole {
    Driver,
    CoDriver,
}

/// Live digital display state for the 3D stage-start countdown clock (`HedgeHog3D.dll!0x100706c0`,
/// `0x10070b20`, `Textures/start_clock_digits.dds`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StartClockDisplayState {
    pub active: bool,
    pub minutes: u32,
    pub seconds: u32,
    pub centiseconds: u32,
    /// `false` = red countdown light (`+0.27`), `true` = green GO light (`-0.27`).
    pub green_light: bool,
}

impl Default for StartClockDisplayState {
    fn default() -> Self {
        Self {
            active: true,
            minutes: 0,
            seconds: 5,
            centiseconds: 0,
            green_light: false,
        }
    }
}

impl StartClockDisplayState {
    /// Formats a pre-start countdown (`remaining_s >= 0.0`, red light) or live stage clock
    /// (`elapsed_s >= 0.0`, green light), clamping non-finite or overflow values to `00:00:00..=99:59:99`.
    #[must_use]
    pub fn from_seconds(seconds_total: f32, green_light: bool) -> Self {
        let clamped = if seconds_total.is_finite() {
            seconds_total.clamp(0.0, 5999.99)
        } else {
            0.0
        };
        let total_cs = (clamped * 100.0).round() as u32;
        let centiseconds = total_cs % 100;
        let total_s = total_cs / 100;
        let seconds = total_s % 60;
        let minutes = (total_s / 60).min(99);
        Self {
            active: true,
            minutes,
            seconds,
            centiseconds,
            green_light,
        }
    }

    /// Returns the 8 glyph indices into `Textures/start_clock_digits.dds` (`0..=9`, `10` = `:`)
    /// matching `HedgeHog3D.dll!0x10070b20` (`MM:SS:CC`, UV stride `0.078125`).
    #[must_use]
    pub const fn glyph_indices(self) -> [u32; 8] {
        [
            (self.minutes / 10) % 10,
            self.minutes % 10,
            10,
            (self.seconds / 10) % 10,
            self.seconds % 10,
            10,
            (self.centiseconds / 10) % 10,
            self.centiseconds % 10,
        ]
    }
}

/// Car-local `.sgc` dummy node anchors extracted for LocoMotion interior driver/co-driver rigging
/// (`LocoMotion.dll!0x1001d630`).
#[derive(Debug, Clone, Default)]
pub struct CarCrewAnchors {
    /// Car-local `D_driver_use` seat anchor matrix (shifted by `car_ground_offset_y`).
    pub driver_node: Option<Mat4>,
    /// Car-local `D_codriver_use` seat anchor matrix (shifted by `car_ground_offset_y`).
    pub codriver_node: Option<Mat4>,
    /// Car-local `D_hand L` steering-wheel left-hand target.
    pub hand_l_pos: Option<Vec3>,
    /// Car-local `D_hand R` steering-wheel right-hand target.
    pub hand_r_pos: Option<Vec3>,
    /// Car-local `D_hand R_gear` / `Point_gearbox` gearstick target.
    pub hand_r_gear_pos: Option<Vec3>,
    /// Car-local `D_hand R_handbrake` handbrake target.
    pub hand_r_handbrake_pos: Option<Vec3>,
}

/// Driver-local (meters) `.sgc` cabin anchors extracted for `driver_ik` (`D4-12`):
/// drives car-specific gearshift/handbrake reach targets (including RHD left-arm reach on
/// `MAZDA_323_BFMR`) and rim-locked steering-wheel hand tracking.
#[derive(Debug, Clone, Copy, Default)]
pub struct DriverRigAnchors {
    /// True on RHD cars (`D_driver_use.x < -0.05`, e.g. `MAZDA_323_BFMR`): shifts & pulls
    /// handbrake with the LEFT arm while keeping the RIGHT hand locked to the steering wheel.
    pub is_rhd: bool,
    /// Car-authored `D_hand R_gear` / `Point_gearbox` target in driver-local meters.
    pub gear_pos_local_m: Option<Vec3>,
    /// Car-authored `D_hand R_handbrake` target in driver-local meters.
    pub handbrake_pos_local_m: Option<Vec3>,
    /// Car-authored steering wheel hub center in driver-local meters.
    pub wheel_center_local_m: Option<Vec3>,
    /// Unit steering wheel rotation axis (`+Z` of steering node) in driver-local space.
    pub wheel_axis_local: Option<Vec3>,
}

/// Runtime animation state & proximity behavior for an `.sgs` skinned character instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CharacterBehaviorKind {
    /// Static looping idle/countdown clip.
    StaticLoop,
    /// Interior rally driver rigged via `LM_Driver.ini` (`LocoMotion.dll!0x1001ea00`).
    InteriorDriver,
    /// Interior rally co-driver reading pacenotes in passenger seat.
    InteriorCoDriver,
    /// Stage start-line countdown marshal synced to start-clock countdown.
    StartMarshal,
    /// Trackside photographer / media / marshal switching to dodge/action clip when car approaches.
    TracksideReactive,
    /// Trackside wildlife hazard (`deer_01`, `moose_01`, `bird_03`, etc.) bolting when car approaches.
    WildlifeHazard,
    /// Preloaded car-flip / roadside push regional spectator (`load_car_flip1..5.lua`,
    /// `RBR!0x00445380` / `0x0043d550`, `slot` in `0..=4`).
    CarFlipSpectator { slot: u8 },
    /// Retail 2-leg windscreen bird strike (`load_birdstrike.lua`, `run_birdstrike.lua`,
    /// `RBR!0x005f71e0` / `0x005f7670`).
    BirdStrike {
        /// Retail `LuaRandom(1, N)` denominator (`1` in `montblanc`, `200` elsewhere).
        spawn_prob_denom: u32,
        /// Deterministic placement index on this stage.
        placement_idx: u32,
    },
    /// Retail Champion-tier rescue helicopter (`load_rescuechopper.lua`, `SGS/rescuechopper.sgs`,
    /// `RBR!0x0049bc90` / `0x0049c170`).
    RescueHelicopter,
}

/// CPU-retained `.sgs` skinned character + `.sga` animation clip(s) placed in the scene so
/// `Renderer::update_animated_characters` can stream live posed vertices into VRAM each frame.
#[derive(Debug, Clone)]
pub struct AnimatedCharacterInstance {
    pub name: String,
    pub character: SgsCharacter,
    pub animation: Option<SgaAnimation>,
    /// Optional secondary action/startle/dodge `.sga` clip played when triggered by car proximity
    /// (also `anim_bird_strike1a.sga` for `BirdStrike`, `rescuechopper_fly_in.sga` for `RescueHelicopter`).
    pub action_animation: Option<SgaAnimation>,
    /// Optional tertiary `.sga` clip (`anim_bird_strike1b.sga` rebound leg for `BirdStrike`,
    /// `rescuechopper_takeoff.sga` stretcher descent for `RescueHelicopter`).
    pub secondary_action_animation: Option<SgaAnimation>,
    /// World placement matrix (for `transform_slot == 0`) or car-local seat matrix (`slot == 1`).
    pub world_matrix: Mat4,
    /// Original rest placement matrix (used to reset dynamic set-pieces on restart/rewind).
    pub rest_world_matrix: Mat4,
    /// Dynamic transform slot (`0` = world static trackside, `1` = attached to car body).
    pub transform_slot: u32,
    /// Coordinate scale from `.sgs` raw units to meters (`0.001` mm, `0.01` cm, or `1.0` m).
    pub unit_scale: f32,
    /// Phase offset (seconds) so multiple spectators/marshals do not move in lockstep.
    pub time_offset_s: f32,
    /// Behavior state machine governing playback & car-proximity reactions.
    pub behavior: CharacterBehaviorKind,
    /// Proximity trigger radius in meters for `TracksideReactive` / `WildlifeHazard` (`0.0` = always idle).
    pub trigger_radius_m: f32,
    /// Elapsed seconds since this character was triggered (`None` if still in idle state).
    pub triggered_elapsed_s: Option<f32>,
    /// Original `.lbs` `(2, 14)` `node_id` for matching `.dls` `AnimationTrigger` velocity-lead
    /// events (`RBR!0x00477ff0`, `RR-13`).
    pub node_id: Option<u32>,
    /// Bypasses `125 m` CPU skinning cull and `220 m` draw cull (`LoadCharacterNoCull`).
    pub no_cull: bool,
    /// When `true`, skips CPU skinning and hides this character's GPU draws (`CarFlipSpectator`,
    /// `RescueHelicopter`, and dormant `BirdStrike`).
    pub hidden: bool,
    /// Internal BirdStrike FSM stage (`0=idle`, `1=strike1a`, `2=strike1b`, `3=done`).
    pub birdstrike_stage: u8,
    /// Deterministic seeded windscreen UV `(u ∈ [0.1,0.9], v ∈ [0.3,0.7])` for `BirdStrike`.
    pub birdstrike_uv: [f32; 2],
    /// Whether this `BirdStrike` placement passed its `1 / spawn_prob_denom` roll (or force override).
    pub birdstrike_armed: bool,
    /// Elapsed playback time (s) for active `CarFlipSpectator` (`0..3.5 s`) or `RescueHelicopter` (`0..24.0 s`).
    pub event_elapsed_s: f32,
    /// Optional driver-local car cabin anchors for `InteriorDriver` IK (`D4-12`).
    pub driver_anchors: Option<DriverRigAnchors>,
    /// True when the character's Lua `load_*.lua` `CreateCollisionMesh()` returned nonzero
    /// (`146/217` shipped scripts -> `r = 0.3 m, z = +1.0 m` spectator proxy, `RBR!0x00440980`).
    pub create_collision_mesh: bool,
    /// Optional target Lua state returned by `run_*.lua` `Trigger(state, isStart)` (`RBR!0x00443d00`,
    /// e.g. `Some(1)` for marshals/spectators, `Some(4)` for `run_cow_walk_*`).
    pub trigger_next_state: Option<u32>,
    /// Per-mesh `(mesh_index, vertex_start, base_vertices)` slices in `SceneData::vertices`.
    pub mesh_slices: Vec<(usize, u32, Vec<GpuVertex>)>,
}

/// One live 6-DOF tumbling non-car breakable prop submitted to `Renderer::update_dynamic_props`.
#[derive(Debug, Clone, Copy)]
pub struct DynamicPropRenderItem {
    /// LH Y-up world transform (`det = +1`) centered on the prop.
    pub model_matrix: Mat4,
    /// Half-extents in LH Y-up local axes `(half_x, half_y_up, half_z_horiz)` in meters.
    pub half_extents: Vec3,
    /// Linear RGB tint.
    pub color_rgb: [f32; 3],
}

/// Optional per-panel detached/loose transform submitted to `Renderer::set_detached_panels`.
#[derive(Debug, Clone, Copy, Default)]
pub struct DetachedPanelPose {
    pub detached: bool,
    /// Active tumbling rigid-body transform in LH Y-up render space (`None` if evicted).
    pub world_matrix: Option<Mat4>,
    /// Optional local-space sag/flap transform applied around the panel pivot while in retail
    /// state `1` (loose/dangling or latch-popped flapping, `RBR!0x00521d90`/`0x0051f350`).
    pub local_offset: Option<Mat4>,
}

/// Interleaved GPU vertex used for both stage geometry (unlit/pre-lit) and car geometry (lit).
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
pub struct GpuVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    pub uv0: [f32; 2],
    pub uv1: [f32; 2],
    pub uv2: [f32; 2],
    pub uv3: [f32; 2],
    /// Extra per-vertex scalar weights (`[shadow_strength, spec_strength]` for `LbsShadowSpec`, `RR2-3`).
    pub weights: [f32; 2],
}

impl GpuVertex {
    pub const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![
            0 => Float32x3,
            1 => Float32x3,
            2 => Float32x4,
            3 => Float32x2,
            4 => Float32x2,
            5 => Float32x2,
            6 => Float32x2,
            11 => Float32x2,
        ],
    };
}

/// Draw pass ordering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RenderLayer {
    /// Horizon / superbowl distant scenery (drawn before stage opaque, gentler fog).
    Sky,
    /// Depth-only `.lbs` `(1, 4)` `CHH_ClipPlanes` Z-prepass drawn strictly after `SuperBowl`
    /// (`Sky`) and before `Reflection` / `Opaque` (`HedgeHog3D.dll!0x10028ed0`: Pass 1
    /// `!cull_backface` `D3DCULL_NONE`, Pass 2 `cull_backface` `D3DCULL_CCW`).
    ClipPlanes,
    /// Pre-terrain `.lbs` `(1, 7)` `CHH_KReflectionObject` lake/sky reflections drawn right after
    /// `SuperBowl` and before `Opaque` terrain strictly in `.lbs` authoring order with `ZWrite=false`
    /// and `SRCALPHA/INVSRCALPHA` (`HedgeHog3D.dll!0x1007566b`, `0x10030da0`, `0x10057bb5`).
    Reflection,
    /// Solid opaque terrain, road, buildings, props, and opaque car panels.
    Opaque,
    /// Alpha-tested double-sided foliage, fences, rally tape, and transparent track plates.
    Cutout,
    /// Alpha-blended surfaces (car glass, headlight lenses, translucent overlays).
    Transparent,
    /// Depth-only `.sgc` `pc_e_premove` (`NHedgehog::COcclusionGeometry`, `HedgeHog3D.dll!0x10074ad0`)
    /// cabin shell drawn strictly after `Transparent` car glass and before 3D world particles,
    /// gated strictly to exterior car-visible cameras (`!cockpit_interior && !bumper_cam`).
    ParticleOcclusion,
}

/// Level-of-detail / quality-tier culling class for `.lbs` `GeomBlocks`, `ObjectBlocks`, and
/// `InteractiveObjects` (`HedgeHog3D.dll!0x10027590`, `0x1002a790`, `0x1002cea0`, `0x1002d3a0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LodClass {
    Always,
    Near,
    Far,
    /// `.lbs` `InteractiveObjects` culled against `HH3D!0x101d87a4` (`250`/`400`/`1000 m` High,
    /// `100 m` Medium, `60`/`200`/`1000 m` Low, `150 m` Custom/Develop).
    InteractiveObject,
    /// Primary `.lbs` `ObjectBlocks` culled against `HH3D!0x101d87a8` (`1500 m` High, `300 m` Med, `0 m` Low).
    ObjBlockPrimary,
    /// Detail `.lbs` `ObjectBlocks` culled against `HH3D!0x101d87ac` and skipped when `RenderQuality == Low`.
    ObjBlockDetail,
}

impl LodClass {
    /// Matches `HedgeHog3D.dll!0x10027590` High preset: near `< 600m`, far `> 550m`, others at default distance.
    #[must_use]
    pub fn visible_at(self, distance_m: f32) -> bool {
        match self {
            Self::Always => true,
            Self::Near => distance_m < 600.0,
            Self::Far => distance_m > 550.0,
            Self::InteractiveObject => distance_m < 250.0,
            Self::ObjBlockPrimary | Self::ObjBlockDetail => distance_m < 1500.0,
        }
    }
}

/// Secondary material shading mode matching `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u32)]
pub enum BtbShaderMode {
    /// Standard classic RBR / `BTB_Diffuse` / `BTB_DiffuseVertLerp`.
    #[default]
    Standard = 0,
    /// `BTB_DiffuseBump` / `BTB_DiffuseBumpVertLerp`: tangent-space normal map in `tex2`.
    Bump = 1,
    /// `BTB_DiffuseSpecular` / `BTB_DiffuseSpecularVertLerp`: Blinn-Phong specular map in `tex3`.
    Specular = 2,
    /// `BTB_DiffuseBumpSpecular` / `BTB_DiffuseBumpSpecularVertLerp`: normal in `tex2` + specular in `tex3`.
    BumpSpecular = 3,
    /// `BTB_DiffuseMultiplyAdd` / `BTB_DiffuseMultiplyAddVertLerp`: `surface * tex2 + tex3`.
    MultiplyAdd = 4,
    /// Classic `.lbs` `GeomBlocks` with baked `ShadowTexture` (`tex2`, `uv2`, `uv3.x`) and/or
    /// `SpecularTexture` (`tex3`, `uv0`, `uv3.y`) (`HedgeHog3D.dll!0x100553b0`, `RR-8`).
    LbsShadowSpec = 5,
    /// Classic `.lbs` `(1, 8)` translucent animated water surface (`HedgeHog3D.dll!0x10057080`, `RR-4`).
    LbsWater = 6,
    /// Classic `.lbs` `ObjectBlocks` wind-swaying foliage (`RLSingleTextureSway.vso`, `HedgeHog3D.dll!0x100671c0`).
    LbsFoliageSway = 7,
}

/// RSF `Plugins/RBRHUD/Shaders/car/ps/general/CarGlassInternal.pso` windscreen opacity controls
/// (`RBRHUD.dll!0x10362c6f..0x10366597`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindscreenShaderParams {
    /// Multiplier applied to semi-transparent interior windscreen pixels (`0.0..=1.0`, default `1.0`).
    pub opacity: f32,
    /// Alpha cutoff preserving opaque trim/sunstrip when `transparent_regions_only == true` (default `0.85`).
    pub transparency_threshold: f32,
    /// When `true` (default), pixels with `tex0.a >= transparency_threshold` retain full `tex0.a`.
    pub transparent_regions_only: bool,
}

impl Default for WindscreenShaderParams {
    fn default() -> Self {
        Self {
            opacity: 1.0,
            transparency_threshold: 0.85,
            transparent_regions_only: true,
        }
    }
}

impl WindscreenShaderParams {
    #[must_use]
    pub fn from_rbrhud_config(cfg: &rbr_formats::rbrhud::RbrHudConfig) -> Self {
        Self {
            opacity: if cfg.windscreen_opacity.is_finite() {
                cfg.windscreen_opacity.clamp(0.0, 1.0)
            } else {
                1.0
            },
            transparency_threshold: if cfg.windscreen_transparency_threshold.is_finite() {
                cfg.windscreen_transparency_threshold.clamp(0.0, 1.0)
            } else {
                0.85
            },
            transparent_regions_only: cfg.windscreen_transparent_regions_only,
        }
    }
}

/// Per-frame GPU draw & culling telemetry recorded by [`crate::Renderer::render_to_view`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FrameRenderStats {
    /// Total non-empty logical draws (`DrawSurface`s + `InstancedDrawGroup`s) registered in the scene.
    pub total_draws: usize,
    /// Draws submitted in the main camera pass after frustum and LOD culling.
    pub main_draws_submitted: usize,
    /// Static draws skipped by 6-plane main-camera frustum culling.
    pub main_draws_culled_frustum: usize,
    /// Static draws skipped by distance LOD / BTB `lod_out` culling.
    pub main_draws_culled_lod: usize,
    /// Triangles submitted in the main camera pass.
    pub main_tris_submitted: u64,
    /// Draws submitted in the retail car-only directional shadow pass.
    pub shadow_draws_submitted: usize,
    /// Static/dynamic draws skipped by orthographic shadow frustum/LOD culling.
    pub shadow_draws_culled: usize,
    /// Instanced draw calls submitted in the main camera pass (subset of `main_draws_submitted`).
    pub instanced_draws_submitted: usize,
    /// Total surviving instances rendered across main-pass instanced draw calls.
    pub instances_submitted: usize,
    /// Total instances culled (frustum or LOD/distance) in the main pass Pass-1 cull.
    pub instances_culled: usize,
    /// Dynamic car environment cubemap faces rendered this frame (`6` on prime, `1` steady, `0` skipped).
    pub env_cube_faces_updated: usize,
    /// Total draws submitted across active car environment cubemap face pass(es) this frame.
    pub env_cube_draws_submitted: usize,
    /// Total `set_pipeline` calls across shadow, env-cubemap, and main 3D passes.
    pub pipeline_switches: usize,
    /// Total `set_bind_group` calls across shadow, env-cubemap, and main 3D passes.
    pub bind_group_switches: usize,
    /// `set_bind_group` calls inside the main 3D pass.
    pub main_bind_group_switches: usize,
    /// `set_bind_group` calls inside the directional car shadow pass.
    pub shadow_bind_group_switches: usize,
    /// Deduplicated texture bind-group count for the active uploaded scene.
    pub unique_tex_sets: usize,
    /// Deduplicated `DrawUniform` slot count for the active uploaded scene.
    pub unique_draw_uniforms: usize,
}

/// Per-instance GPU transform payload bound at vertex slot `1` (`@location(7..=10)`, `64 B`).
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
#[repr(C)]
pub struct GpuInstance {
    /// Column-major 4×4 model-to-world transform matrix.
    pub model: [[f32; 4]; 4],
}

impl GpuInstance {
    /// Identity matrix stored at slot `0` of the persistent GPU instance buffer for all
    /// non-instanced static/dynamic draws and sub-renderers.
    pub const IDENTITY: Self = Self {
        model: [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    };

    /// `wgpu` instance vertex buffer layout at `@location(7..=10)` (`11 <= 16` total attributes).
    pub const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Instance,
        attributes: &wgpu::vertex_attr_array![
            7 => Float32x4,
            8 => Float32x4,
            9 => Float32x4,
            10 => Float32x4,
        ],
    };

    #[must_use]
    pub fn from_mat4(mat: Mat4) -> Self {
        Self {
            model: mat.to_cols_array_2d(),
        }
    }
}

/// One static world placement inside an [`InstancedDrawGroup`], carrying per-instance culling bounds
/// and visibility distance (`BTB` `LODOut` can vary across placements of the same `.x` mesh).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StaticInstance {
    pub gpu: GpuInstance,
    pub bounds_min: Vec3,
    pub bounds_max: Vec3,
    /// Optional per-instance minimum visibility distance in meters (`BTB` `LODIn`, `0.0` = no min).
    pub min_draw_dist: f32,
    pub max_draw_dist: f32,
    pub lod: LodClass,
    /// Optional breakable prop ID linking this instanced placement to a knocked rigid body (`RR-10`).
    pub source_prop_id: Option<u32>,
}

/// Repeated static stage/BTB mesh rendered via hardware GPU instancing (Model A chunked CPU cull).
#[derive(Debug, Clone)]
pub struct InstancedDrawGroup {
    pub layer: RenderLayer,
    pub vertex_offset: u32,
    pub first_index: u32,
    pub index_count: u32,
    pub tex0: usize,
    pub tex1: Option<usize>,
    pub tex2: Option<usize>,
    pub tex3: Option<usize>,
    pub has_second_tex: bool,
    pub vert_lerp_blend: bool,
    pub btb_shader_mode: BtbShaderMode,
    pub specular_color: [f32; 3],
    pub alpha_cutout: bool,
    pub alpha_ref: f32,
    /// When `true` on a `Cutout` BTB foliage/glass material, emits a matching Pass-2 `Transparent`
    /// fringe draw reusing the exact surviving Pass-1 main-camera instance slice.
    pub has_transparent_pass: bool,
    /// Forces `world_n = vec3(0, 1, 0)` in `vs_main` (`BTB_Diffuse*Up.fx`).
    pub btb_up_normal: bool,
    /// Computes BTB sun+hemisphere vertex shade in `vs_main` into `out.color.rgb` (preserving `color.a`).
    pub btb_vertex_shade: bool,
    pub lit: bool,
    pub base_color: [f32; 4],
    pub shininess: f32,
    pub uv_address_u: LbsUvAddressMode,
    pub uv_address_v: LbsUvAddressMode,
    pub instances: Vec<StaticInstance>,
}

/// Bit flags packed into `DrawUniform::inst_flags.w` for progressive car mud, scrape, and
/// 3D window crack multi-texture blending (`HedgeHog3D.dll!0x1007d1f0`, `0x10017f50`).
pub const CAR_WEAR_FLAG_MUD: u32 = 1 << 0;
pub const CAR_WEAR_FLAG_SCRAPE: u32 = 1 << 1;
pub const CAR_WEAR_FLAG_GLASS: u32 = 1 << 2;
pub const CAR_WEAR_WINDOW_SLOT_SHIFT: u32 = 3;
/// RSF `RBRHUD/Shaders/car/ps/fog/CarTextureNoDirtEmMask.pso`: `tex3` holds linear RGBA emissive
/// mask (`a` = always-on self-illumination; `rgb` = conditional dark/overcast/headlight backlight).
pub const CAR_WEAR_FLAG_EMISSIVE_MASK: u32 = 1 << 6;
/// RSF `RBRHUD/Shaders/car/vs/fog/CarTextureNoDirt*.vso`: bypass distance fog on cockpit interior draws.
pub const CAR_WEAR_FLAG_INTERIOR_NO_FOG: u32 = 1 << 7;
/// Retail `CShaderCar*` material class bit shift inside `car_wear_flags` (bits `8..=10`).
pub const CAR_SHADER_CLASS_SHIFT: u32 = 8;
/// 3-bit mask for retail car shader class (`0..=7`).
pub const CAR_SHADER_CLASS_MASK: u32 = 0x7;
/// Generic/legacy lit surface (crew, props, fallback meshes without explicit `FaceBlock*_Shader`).
pub const CAR_SHADER_CLASS_GENERIC: u32 = 0;
/// `CarPaint` (`CarPaint1.pso`: hemi ambient, specular + EnvCube masked by `tex0.a * (1 - 0.8*mud)`).
pub const CAR_SHADER_CLASS_PAINT: u32 = 1;
/// `CarPaintInt` (`CarPaintInternal.pso`: hemi ambient, specular + EnvCube, scrape only, no `tex0.a` mask).
pub const CAR_SHADER_CLASS_PAINT_INT: u32 = 2;
/// `CarGlass` (`CarGlass.pso`: flat ambient, specular + `EnvCube^2 * lin_Fresnel`, `+0.5*lin_Fresnel` alpha).
pub const CAR_SHADER_CLASS_GLASS: u32 = 3;
/// `CarIntGlass` (`General/CarGlassInternal.pso`: flat ambient, NO spec/EnvCube/fog, RBRHUD windscreen opacity).
pub const CAR_SHADER_CLASS_INT_GLASS: u32 = 4;
/// `CarRim` / `CarLight` (`CarRim.pso`: flat ambient, Cook-Torrance specular ONLY, ZERO EnvCube).
pub const CAR_SHADER_CLASS_RIM_LIGHT: u32 = 5;
/// `CarPlastic` (`CarPlastic.pso`: flat ambient, Cook-Torrance specular ONLY, ZERO EnvCube).
pub const CAR_SHADER_CLASS_PLASTIC: u32 = 6;
/// `CarTexture`/`CarTire`/`CarTextureNoDirt`/`CarColor*`: ZERO specular, ZERO EnvCube.
pub const CAR_SHADER_CLASS_TEXTURE: u32 = 7;
/// Hemisphere ambient flag (bit 11): enabled for `CarPaint`, `CarPaintInt`, `CarTexture`, `CarTire`.
pub const CAR_WEAR_FLAG_HEMI_AMBIENT: u32 = 1 << 11;
/// Multiply texture alpha by vertex alpha `in.color.a` (`bit 12`): used by retail `.lbs` `(1, 7)`
/// `reflection_faces` (`HedgeHog3D.dll!0x10057bb5`, `Audit C M7`) whose `DXT3` `REFLEX*.dds` and
/// `WATER_REFLECTION` vertices carry both texture and vertex transparency.
pub const CAR_WEAR_FLAG_MODULATE_VCOL_ALPHA: u32 = 1 << 12;
/// Retail `CShaderCarRim` (`HedgeHog3D.dll!0x1007df85`, `CarRim.pso`): `tex1` holds the optional
/// `<car>_shaders.ini` `FriendlyName = Gloss` texture whose alpha (`t2.w`) masks rim specular.
pub const CAR_WEAR_FLAG_GLOSS: u32 = 1 << 13;
/// Car wear flag bit 14: `CHH_TextureEffectTireDirt` (`HedgeHog3D.dll!0x10046820`) 0.015-step
/// quantized tire dirt channel (stored in `FrameUniform.headlight_params.w`).
pub const CAR_WEAR_FLAG_TIRE_DIRT: u32 = 1 << 14;

/// Cockpit sub-part classification supporting `NGPCarMenu` per-part cockpit visibility overrides
/// (`CockpitSteeringWheel`, `CockpitWipers`, `CockpitWindscreen`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum CockpitPartKind {
    #[default]
    None,
    SteeringWheel,
    Wiper,
    Windscreen,
}

/// Tri-state visibility override matching `NGPCarMenu.ini.sample` (`0=Default`, `1=Hide`, `2=Show`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum CockpitPartVisibility {
    #[default]
    Default,
    Hide,
    Show,
}

impl CockpitPartVisibility {
    #[must_use]
    pub const fn from_ini_u8(v: u8) -> Self {
        match v {
            1 => Self::Hide,
            2 => Self::Show,
            _ => Self::Default,
        }
    }

    #[must_use]
    pub const fn to_ini_u8(self) -> u8 {
        match self {
            Self::Default => 0,
            Self::Hide => 1,
            Self::Show => 2,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Default => "DEFAULT",
            Self::Hide => "HIDE",
            Self::Show => "SHOW",
        }
    }

    #[must_use]
    pub const fn cycle(self, delta: i32) -> Self {
        let cur = self.to_ini_u8() as i32;
        Self::from_ini_u8((cur + delta).rem_euclid(3) as u8)
    }
}

/// Global cockpit part visibility overrides (`NGPCarMenu.ini.sample:260-275`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct CockpitVisibilityOverrides {
    pub steering_wheel: CockpitPartVisibility,
    pub wipers: CockpitPartVisibility,
    pub windscreen: CockpitPartVisibility,
}

impl CockpitVisibilityOverrides {
    /// Returns `true` when `part` should be hidden in cockpit/interior view.
    #[must_use]
    pub const fn hides_in_cockpit(self, part: CockpitPartKind) -> bool {
        match part {
            CockpitPartKind::None => false,
            CockpitPartKind::SteeringWheel => {
                matches!(self.steering_wheel, CockpitPartVisibility::Hide)
            }
            CockpitPartKind::Wiper => matches!(self.wipers, CockpitPartVisibility::Hide),
            CockpitPartKind::Windscreen => matches!(self.windscreen, CockpitPartVisibility::Hide),
        }
    }

    /// Returns `true` when `part` is explicitly forced visible (`Show` / `2`) in cockpit view,
    /// overriding car `.ini` `Switch=true, Predicate=NotUsed` hides (`NGPCarMenu.ini.sample:256`, `D1-8`).
    #[must_use]
    pub const fn shows_in_cockpit(self, part: CockpitPartKind) -> bool {
        match part {
            CockpitPartKind::None => false,
            CockpitPartKind::SteeringWheel => {
                matches!(self.steering_wheel, CockpitPartVisibility::Show)
            }
            CockpitPartKind::Wiper => matches!(self.wipers, CockpitPartVisibility::Show),
            CockpitPartKind::Windscreen => matches!(self.windscreen, CockpitPartVisibility::Show),
        }
    }
}

/// Camera-view visibility scope for car `.sgc` surfaces (`HedgeHog3D.dll!0x1001e090`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum CarViewScope {
    /// Rendered in both exterior and cockpit views (stage, wheels, crew, shared rearview mirror).
    #[default]
    Both,
    /// Exterior-only `e_*` car geometry hidden in `Cockpit` view when the car provides `i_*`
    /// interior geometry.
    ExteriorOnly,
    /// Interior-only `i_*` high-LOD cockpit geometry rendered only in `Cockpit` main pass
    /// (excluded from exterior cameras, CSM shadows, mirror RTT, and env cubemap RTT).
    InteriorOnly,
}

/// One draw call over a slice of a scene's vertex/index buffers.
#[derive(Debug, Clone)]
pub struct DrawSurface {
    pub layer: RenderLayer,
    pub lod: LodClass,
    pub bounds_center: Vec3,
    /// Tight world-space AABB minimum (for static slot `0`) or local-space minimum.
    /// Leave as `Vec3::splat(f32::INFINITY)` to auto-compute from indexed vertices on upload.
    pub bounds_min: Vec3,
    /// Tight world-space AABB maximum (for static slot `0`) or local-space maximum.
    pub bounds_max: Vec3,
    /// Optional per-draw minimum visibility distance in meters (`BTB` `LODIn`, `0.0` = no minimum).
    pub min_draw_dist: f32,
    /// Optional per-draw maximum visibility distance in meters (`0.0` = no extra cap beyond `lod`).
    pub max_draw_dist: f32,
    pub vertex_offset: u32,
    pub first_index: u32,
    pub index_count: u32,
    pub tex0: usize,
    pub tex1: Option<usize>,
    /// Optional auxiliary map slot 2 (`normalTexture` for Bump/BumpSpecular, `multiplierTexture` for MultiplyAdd).
    pub tex2: Option<usize>,
    /// Optional auxiliary map slot 3 (`specularTexture` for Specular/BumpSpecular, `additiveTexture` for MultiplyAdd).
    pub tex3: Option<usize>,
    pub has_second_tex: bool,
    /// When `true` alongside `has_second_tex`, uses pure vertex-alpha lerp (`BTB_DiffuseVertLerp.fx`:
    /// `mix(tex0, tex1, color.a)`, keeping `tex0.a`) instead of classic `RLDoubleTexture` (`tex1.a * color.a`).
    pub vert_lerp_blend: bool,
    /// Secondary BTB `.fx` pass mode (`Bump`, `Specular`, `BumpSpecular`, `MultiplyAdd`).
    pub btb_shader_mode: BtbShaderMode,
    /// Specular RGB tint (`SpecularColor` in BTB `materials.ini`).
    pub specular_color: [f32; 3],
    pub alpha_cutout: bool,
    pub alpha_ref: f32,
    pub lit: bool,
    pub is_sky: bool,
    /// Optional self-illumination boost (`> 0.0` for active `_lit` brake/reverse/headlight meshes).
    pub emissive_boost: f32,
    pub base_color: [f32; 4],
    pub shininess: f32,
    /// Dynamic model transform slot in `FrameUniform::models`:
    /// `0` = static world, `1` = car body, `2..=5` = wheels, `6..=10` = ghost,
    /// `11` = steering wheel, `12..=18` = detachable panels.
    pub transform_slot: u32,
    /// Optional RBR `SwitchBox` light visibility predicate `(kind, predicate_on)` (`HedgeHog3D.dll!0x10068e30`).
    pub light_switch: Option<(CarLightKind, bool)>,
    /// Optional detachable panel association (for hiding or decoupling light flares on detached panels).
    pub detachable_panel: Option<SgcDetachablePanelKind>,
    /// Optional interior crew role (`Driver` hidden in driver-eye `Cockpit` camera).
    pub crew_role: Option<CrewRole>,
    /// When `true`, this draw belongs to the player's own vehicle (static or dynamic).
    pub is_player_car: bool,
    /// When `true`, this exterior player-car draw (`CarRim` / `CarTire`, `[car+0xf4]` in
    /// `HedgeHog3D.dll!0x1001e430` / `0x1006ada0`) renders BEFORE the car stencil shadow pass so
    /// the car body casts shadows onto its own exterior wheels while the body itself renders AFTER
    /// the shadow quad and never self-shadows.
    pub is_car_wheel_shadow_receiver: bool,
    /// Optional `START_CLOCK` static launch lamp state (`Some(false)` = red lamp, `Some(true)` =
    /// green lamp), gated dynamically by `StartClockDisplayState`.
    pub start_clock_lamp: Option<bool>,
    /// Optional index into `SceneData::animated_characters` so `update_animated_characters` can
    /// dynamically keep this draw's world-space culling AABB synchronized with root motion.
    pub animated_char_idx: Option<usize>,
    /// Optional breakable stage prop ID matching `StageCollision` (`rbr-physics`); hidden once
    /// the prop is knocked loose and handed off to `update_dynamic_props`.
    pub source_prop_id: Option<u32>,
    /// Car wear shader bitmask (`CAR_WEAR_FLAG_*` + window slot in bits `3..=5`); `0` for non-wear draws.
    pub car_wear_flags: u32,
    /// Camera-view visibility scope (`Both`, `ExteriorOnly`, `InteriorOnly`, `HedgeHog3D.dll!0x1001e090`).
    pub car_view_scope: CarViewScope,
    /// Optional cockpit sub-part classification for `NGPCarMenu` visibility toggles.
    pub cockpit_part: CockpitPartKind,
    /// True for interior toggleable cockpit meshes (`i_steeringwheel`, `i_wiper_l/r`, `i_window_f`)
    /// authored with `Switch=true, Predicate=NotUsed`: hidden under `Default`/`Hide`, rendered
    /// only in cockpit view when `CockpitPartVisibility::Show` (`2`) is active (`D1-8`).
    pub default_hidden_in_cockpit: bool,
    /// Per-draw sampler UV address modes decoded from `.lbs` `flags2` (`RR-11`).
    pub uv_address_u: LbsUvAddressMode,
    pub uv_address_v: LbsUvAddressMode,
    /// Optional lamp-specific visibility role (`lightglass_*`, `extralight`, `RR-12`).
    pub lamp_role: Option<CarLampRole>,
    /// True for opacity-mapped `CarPlastic` draws rendered with `ZWrite=TRUE, AlphaBlend, Cull=NONE`
    /// (`HedgeHog3D.dll!0x1007dc09`, `RR-12`).
    pub car_plastic_opacity: bool,
    /// When `true` on a [`RenderLayer::Transparent`] draw (e.g. retail `CarGlass` / `CarIntGlass`
    /// car windows, `HedgeHog3D.dll!0x1007b930` / `0x1001e168`), renders through `car_transparent_pipeline` with
    /// retail `D3DCULL_CW` backface culling instead of double-sided `transparent_pipeline`.
    pub cull_backface: bool,
    /// Optional lowercase retail `Clouds.lbs` dome stem (e.g. `"us_clear02"`) for zero-rebuild
    /// live `B`-key weather switching (`CHH_KClouds`, `HedgeHog3D.dll!0x10067095`).
    pub cloud_name: Option<String>,
    /// Linear UV scroll rates `[du0, dv0, du1, dv1]` (units/s) for `GeomBlocks` `RL*Anim.vso`
    /// (`HedgeHog3D.dll!0x10035013`).
    pub uv_scroll_01: [f32; 4],
    /// Linear UV scroll rates `[du_spec, dv_spec]` (units/s) for `RL*Specular*Anim.vso`.
    pub uv_scroll_spec: [f32; 2],
    /// Retail `CShaderCarBase` per-material constants `[FresnelMin, FresnelMax, FresnelPower, CookTorranceKs]`
    /// (`HedgeHog3D.dll!0x1007b930`; defaults `[0.0, 1.0, 3.0, 0.55]`).
    pub car_shader_params: [f32; 4],
    /// Retail `CShaderCarBase` `[CookTorranceB, CookTorranceM]` (`HedgeHog3D.dll!0x1007b55d`,
    /// defaults `[1.3, 35.0]`), uploaded in `DrawUniform::uv_scroll_spec.zw`.
    pub car_cook_torrance_bm: [f32; 2],
}

impl Default for DrawSurface {
    fn default() -> Self {
        Self {
            layer: RenderLayer::Opaque,
            lod: LodClass::Always,
            bounds_center: Vec3::ZERO,
            bounds_min: Vec3::splat(f32::INFINITY),
            bounds_max: Vec3::splat(f32::NEG_INFINITY),
            min_draw_dist: 0.0,
            max_draw_dist: 0.0,
            vertex_offset: 0,
            first_index: 0,
            index_count: 0,
            tex0: 0,
            tex1: None,
            tex2: None,
            tex3: None,
            has_second_tex: false,
            vert_lerp_blend: false,
            btb_shader_mode: BtbShaderMode::Standard,
            specular_color: [1.0, 1.0, 1.0],
            alpha_cutout: false,
            alpha_ref: 0.0,
            lit: false,
            is_sky: false,
            emissive_boost: 0.0,
            base_color: [1.0, 1.0, 1.0, 1.0],
            shininess: 32.0,
            transform_slot: 0,
            light_switch: None,
            detachable_panel: None,
            crew_role: None,
            is_player_car: false,
            is_car_wheel_shadow_receiver: false,
            start_clock_lamp: None,
            animated_char_idx: None,
            source_prop_id: None,
            car_wear_flags: 0,
            car_view_scope: CarViewScope::Both,
            cockpit_part: CockpitPartKind::None,
            default_hidden_in_cockpit: false,
            uv_address_u: LbsUvAddressMode::Repeat,
            uv_address_v: LbsUvAddressMode::Repeat,
            lamp_role: None,
            car_plastic_opacity: false,
            cull_backface: false,
            cloud_name: None,
            uv_scroll_01: [0.0; 4],
            uv_scroll_spec: [0.0; 2],
            car_shader_params: [0.0, 1.0, 3.0, 0.55],
            // Negative sentinel `[-1.0, -1.0]` marks non-car / unset `CShaderCarBase` draws so
            // authored `0.0` values (`CookTorranceB=0` / `CookTorranceM=0`) are preserved verbatim (`D4-6`).
            car_cook_torrance_bm: [-1.0, -1.0],
        }
    }
}

/// One pre-generated RGBA8 mip level (box-filtered off the main GPU thread for cached BTB
/// JPEG/PNG textures so warm reloads pay `0.0 ms` of CPU mip generation).
#[derive(Debug, Clone)]
pub struct Rgba8MipLevel {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

/// 2×2 box-filter downsampler used for RGBA8 mipmap generation (handles odd dimensions cleanly).
#[must_use]
pub(crate) fn downsample_rgba8_box(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut dst = vec![0u8; (nw as usize) * (nh as usize) * 4];
    for y in 0..nh as usize {
        let sy0 = (y * 2).min(h as usize - 1);
        let sy1 = (sy0 + 1).min(h as usize - 1);
        for x in 0..nw as usize {
            let sx0 = (x * 2).min(w as usize - 1);
            let sx1 = (sx0 + 1).min(w as usize - 1);
            let i00 = (sy0 * w as usize + sx0) * 4;
            let i10 = (sy0 * w as usize + sx1) * 4;
            let i01 = (sy1 * w as usize + sx0) * 4;
            let i11 = (sy1 * w as usize + sx1) * 4;
            let o = (y * nw as usize + x) * 4;
            for c in 0..4 {
                let sum = u32::from(src[i00 + c])
                    + u32::from(src[i10 + c])
                    + u32::from(src[i01 + c])
                    + u32::from(src[i11 + c]);
                dst[o + c] = (sum / 4) as u8;
            }
        }
    }
    (nw, nh, dst)
}

/// Builds the full box-filtered RGBA8 mipmap chain from mip 0 down to `1×1`.
///
/// Running this on the background loader thread removes single-threaded mipgen stalls from the
/// main GPU thread on cold loads and cuts warm-reload mipgen to `0.0 ms`.
#[must_use]
pub fn build_rgba8_mip_chain(width: u32, height: u32, rgba: Vec<u8>) -> Vec<Rgba8MipLevel> {
    let w = width.max(1);
    let h = height.max(1);
    let expected = (w as usize)
        .checked_mul(h as usize)
        .and_then(|px| px.checked_mul(4));
    if expected != Some(rgba.len()) {
        return vec![Rgba8MipLevel {
            width: 1,
            height: 1,
            data: vec![255, 0, 255, 255],
        }];
    }
    let mip_count = (w.max(h).ilog2() + 1) as usize;
    let mut mips = Vec::with_capacity(mip_count);
    mips.push(Rgba8MipLevel {
        width: w,
        height: h,
        data: rgba,
    });
    while let Some(prev) = mips.last() {
        if prev.width <= 1 && prev.height <= 1 {
            break;
        }
        let (nw, nh, next_data) = downsample_rgba8_box(&prev.data, prev.width, prev.height);
        mips.push(Rgba8MipLevel {
            width: nw,
            height: nh,
            data: next_data,
        });
    }
    mips
}

/// Loaded texture ready for GPU upload (owned or zero-copy `Arc`-shared from [`crate::AssetCache`]).
#[derive(Debug, Clone)]
pub enum TextureAsset {
    Dds {
        name: String,
        image: DdsImage,
    },
    Rgba8 {
        name: String,
        width: u32,
        height: u32,
        data: Vec<u8>,
    },
    SharedDds {
        name: String,
        image: Arc<DdsImage>,
    },
    SharedRgba8Mips {
        name: String,
        mips: Arc<[Rgba8MipLevel]>,
    },
}

impl TextureAsset {
    #[must_use]
    pub fn solid_rgba(name: impl Into<String>, rgba: [u8; 4]) -> Self {
        Self::Rgba8 {
            name: name.into(),
            width: 1,
            height: 1,
            data: rgba.to_vec(),
        }
    }

    #[must_use]
    pub fn name(&self) -> &str {
        match self {
            Self::Dds { name, .. }
            | Self::Rgba8 { name, .. }
            | Self::SharedDds { name, .. }
            | Self::SharedRgba8Mips { name, .. } => name,
        }
    }
}

/// Exact CPU-precomputed Hoffman-Preetham (2002) atmospheric scattering & fog constants matching
/// `HedgeHog3D.dll!0x10080540..0x100806d0`, `0x10001040`, and `0x1007a130..0x1007a487`.
///
/// Provenance: hedgehog3d_dll:0x10080540, hedgehog3d_dll:0x1007a130
#[derive(Debug, Clone, Copy)]
pub struct RetailScatteringConstants {
    /// `c41`: unit vector pointing **toward** the sun after `SunOffset` elevation adjustment.
    pub sun_dir_c41: [f32; 3],
    /// `c55.rgb`: solar transmittance (Rayleigh + Angstrom Mie airmass), `c55.w = Sun_Intensity`.
    pub sun_trans_c55: [f32; 4],
    /// `c56.rgb`: `Terrain_Reflectance_RGB * Terrain_Reflectance`.
    pub terr_refl_c56: [f32; 3],
    /// `c59.rgb`: `beta_dR = beta_dR_base * Rayleigh_Multiplier`.
    pub beta_dr_c59: [f32; 3],
    /// `c60.rgb`: `beta_dM = beta_dM_base * Mie_Multiplier`.
    pub beta_dm_c60: [f32; 3],
    /// `c61.rgb`: `brm = beta_R + beta_M`.
    pub brm_c61: [f32; 3],
    /// `c63.xyz`: Henyey-Greenstein `[1 - g^2, 1 + g, 2*g]` (retail `0x1007a43a` uses `1 + g`).
    pub hg_c63: [f32; 3],
    pub extinction: f32,
    pub inscattering: f32,
    pub skybox_scale: f32,
    pub cloud_scale: f32,
    pub superbowl_scale: f32,
    pub superbowl_fog_start: f32,
    pub superbowl_fog_end: f32,
    pub raw_fog_start: f32,
    pub raw_fog_end: f32,
    pub raw_fog_rgb: [f32; 3],
    pub raw_use_fog: bool,
    pub raw_skybox_saturation: f32,
}

impl Default for RetailScatteringConstants {
    fn default() -> Self {
        Self::from_weather_preset(&TrackWeatherPreset::default_for(
            WeatherPresetKind::Clear,
            0.0,
        ))
    }
}

impl RetailScatteringConstants {
    /// Precomputes Hoffman-Preetham scattering registers from a parsed `TrackSettings*.ini` preset
    /// (`HedgeHog3D.dll!0x10080540`, `0x100806d0`, `0x10001040`, `0x1007a130`, `0x1007a43a`).
    #[must_use]
    pub fn from_weather_preset(preset: &TrackWeatherPreset) -> Self {
        let fin = |v: f32, def: f32| if v.is_finite() { v } else { def };
        let fclamp = |v: f32, lo: f32, hi: f32, def: f32| {
            if v.is_finite() { v.clamp(lo, hi) } else { def }
        };

        // 1. Sun direction c41 (unit vector toward sun, with SunOffset * 20° elevation shift).
        let raw_sun = Vec3::new(
            fin(preset.sun_dir[0], -0.55),
            fin(preset.sun_dir[1], -0.68),
            fin(preset.sun_dir[2], 0.48),
        );
        let sn = if raw_sun.length_squared() > 1e-8 {
            raw_sun.normalize()
        } else {
            Vec3::new(-0.55, -0.68, 0.48).normalize()
        };
        let sun_offset = fclamp(preset.sun_offset, -4.0, 4.0, 0.0);
        let base_theta = (-sn.y).clamp(-1.0, 1.0).acos();
        let theta = (base_theta - sun_offset * 0.349_065_87).clamp(0.0, std::f32::consts::FRAC_PI_2);
        let phi = if sn.x.abs() > 1e-12 {
            (-sn.z).atan2(-sn.x)
        } else {
            4.712_389 // 3*PI/2
        };
        let (st, ct) = theta.sin_cos();
        let (sp, cp) = phi.sin_cos();
        let sun_dir_c41 = Vec3::new(st * cp, ct, st * sp)
            .try_normalize()
            .unwrap_or(Vec3::Y)
            .to_array();

        // 2. Solar transmittance c55 (0x100806d0).
        let turbidity = fclamp(preset.turbidity, -10.0, 50.0, 0.0);
        let theta_deg = theta * 57.295_776;
        let beta_ang = 0.046_083_66 * turbidity - 0.045_860_26;
        let denom_m = ct + 0.15 * (93.885 - theta_deg).max(0.1).powf(-1.253);
        let airmass = (1.0 / denom_m.max(1e-4)).clamp(0.0, 40.0);
        let lambdas = [0.65f32, 0.57f32, 0.475f32];
        let mut trans = [1.0f32; 3];
        for i in 0..3 {
            let l = lambdas[i];
            let t_mie = (-airmass * beta_ang * l.powf(-1.3)).clamp(-40.0, 10.0).exp();
            let t_ray = (-airmass * 0.008_735 * l.powf(-4.08))
                .clamp(-40.0, 10.0)
                .exp();
            trans[i] = fin(t_mie * t_ray, 1.0).clamp(0.0, 16.0);
        }
        let sun_intensity = fclamp(preset.sun_intensity, 0.0, 1000.0, 100.0);

        // 3. Rayleigh & Mie scattering coefficients (0x10001040, 0x1007a130).
        let beta_r_base = [0.000_697_152_8, 0.001_178_913_7, 0.002_444_595_8];
        let beta_dr_base = [4.160_824e-5, 7.036_123e-5, 0.000_145_901_07];
        let c_mie = (6.544 * turbidity - 6.51) * 1e-17;
        let f1 = c_mie * 39.478_42; // 4*pi^2
        let beta_m_base = [
            f1 * 1.363_451_2 * 1.621_301_7e12,
            f1 * 1.363_451_2 * 2.089_874e12,
            f1 * 1.363_451_2 * 2.969_529_5e12,
        ];
        let beta_dm_base = [
            f1 * 0.217 * 2.366_863_8e12,
            f1 * 0.217 * 3.077_870_2e12,
            f1 * 0.217 * 4.432_133e12,
        ];
        let ray_mul = fclamp(preset.rayleigh_multiplier, 0.0, 100.0, 0.25);
        let mie_mul = fclamp(preset.mie_multiplier, 0.0, 100.0, 0.001);
        let mut beta_dr_c59 = [0.0f32; 3];
        let mut beta_dm_c60 = [0.0f32; 3];
        let mut brm_c61 = [0.0f32; 3];
        for i in 0..3 {
            let br = beta_r_base[i] * ray_mul;
            let bm = beta_m_base[i] * mie_mul;
            beta_dr_c59[i] = fin(beta_dr_base[i] * ray_mul, 0.0);
            beta_dm_c60[i] = fin(beta_dm_base[i] * mie_mul, 0.0);
            brm_c61[i] = fin(br + bm, 0.0);
        }

        // Terrain reflectance c56 = Terrain_Reflectance_RGB * Terrain_Reflectance.
        let tr = fclamp(preset.terrain_reflectance, 0.0, 10.0, 0.06);
        let tr_rgb = [
            fclamp(preset.terrain_reflectance_rgb[0], 0.0, 10.0, 0.46),
            fclamp(preset.terrain_reflectance_rgb[1], 0.0, 10.0, 0.46),
            fclamp(preset.terrain_reflectance_rgb[2], 0.0, 10.0, 0.48),
        ];
        let terr_refl_c56 = [tr_rgb[0] * tr, tr_rgb[1] * tr, tr_rgb[2] * tr];

        // c63 = [1 - g^2, 1 + g, 2*g] (exact retail quirk 0x1007a43a..0x1007a487).
        let g = fclamp(preset.greenstein_value, -0.999, 1.0, 0.8);
        let hg_c63 = [1.0 - g * g, 1.0 + g, 2.0 * g];

        // Preserve signed `FogEnd - FogStart` per retail `HedgeHog3D.dll!0x1007a752..0x1007a7fe`
        // (`Audit C L3`: e.g. Bergheim night `TrackSettings151.ini [151O_M_crisp_clear]` uses
        // inverted `FogStart=20, FogEnd=0`, clear beyond 20 m); guard only zero span.
        let raw_fog_start = fclamp(preset.fog_start, -10_000.0, 50_000.0, 160.0);
        let raw_fog_end = {
            let e = fclamp(preset.fog_end, -10_000.0, 100_000.0, raw_fog_start + 800.0);
            if (e - raw_fog_start).abs() < 1e-3 {
                raw_fog_start + 1.0
            } else {
                e
            }
        };
        let sb_fog_start = fclamp(preset.superbowl_fog_start, -10_000.0, 50_000.0, raw_fog_start);
        let sb_fog_end = {
            let e = fclamp(preset.superbowl_fog_end, -10_000.0, 100_000.0, sb_fog_start + 800.0);
            if (e - sb_fog_start).abs() < 1e-3 {
                sb_fog_start + 1.0
            } else {
                e
            }
        };
        let raw_fog_rgb = [
            fclamp(preset.fog_rgb[0], 0.0, 1.0, 0.68),
            fclamp(preset.fog_rgb[1], 0.0, 1.0, 0.76),
            fclamp(preset.fog_rgb[2], 0.0, 1.0, 0.86),
        ];

        Self {
            sun_dir_c41,
            sun_trans_c55: [trans[0], trans[1], trans[2], sun_intensity],
            terr_refl_c56,
            beta_dr_c59,
            beta_dm_c60,
            brm_c61,
            hg_c63,
            extinction: fclamp(preset.extinction, 0.0, 10.0, 0.45),
            inscattering: fclamp(preset.inscattering, 0.0, 10.0, 0.20),
            skybox_scale: fclamp(preset.skybox_scale, 0.0, 1000.0, 90.0),
            cloud_scale: fclamp(preset.cloud_scale, 0.0, 1000.0, 8.0),
            superbowl_scale: fclamp(preset.superbowl_scale, 0.0, 1000.0, 0.2),
            superbowl_fog_start: sb_fog_start,
            superbowl_fog_end: sb_fog_end,
            raw_fog_start,
            raw_fog_end,
            raw_fog_rgb,
            raw_use_fog: preset.use_fog,
            raw_skybox_saturation: fclamp(preset.skybox_saturation, 0.0, 2.0, 0.55),
        }
    }

    /// Exact `rbr_rx.dll!0x100198b0` / `0x10019c70` / `RX_CONTENT/COMMON/FX/scattering.h`
    /// Hoffman-Preetham scattering tables and linear fog registers for BTB/RX stages:
    /// - `g = 1.0` -> `vHG = (0.0, 2.0, 2.0)`
    /// - `ext_mult = 0.54`, `insc_mult = 0.50`, `mie_mult = 0.001`, `rayleigh_mult = 0.03097`
    /// - `vSunColorIntensity = (1.04367, 1.0126, 0.915236, 94.0)`
    /// - `vFogColor = (0.51, 0.58, 0.66)`, `FogStartEnd = (0.0, 2000.0)` (effective `0..4000 m`)
    ///
    /// Provenance: rbr_rx_dll:0x100198b0, rbr_rx_dll:0x10019c70
    #[must_use]
    pub fn for_btb_rx(sun_to_dir: Vec3) -> Self {
        let sun = if sun_to_dir.is_finite() && sun_to_dir.length_squared() > 1e-8 {
            sun_to_dir.normalize()
        } else {
            Vec3::new(0.55, 0.72, 0.42).normalize()
        };
        // Same Hoffman-Preetham physical basis (`n=1.003, pn=0.035, N=2.545e25, 1/lambda=(1.5384615e6, 1.754386e6, 2.1052632e6)`).
        let beta_r_base = [0.000_697_152_8f32, 0.001_178_913_7, 0.002_444_595_8];
        let beta_dr_base = [4.160_824e-5f32, 7.036_123e-5, 0.000_145_901_07];
        let turbidity = 2.0f32;
        let c_mie = (6.544 * turbidity - 6.51) * 1e-17;
        let f1 = c_mie * 39.478_42;
        let beta_m_base = [
            f1 * 1.363_451_2 * 1.621_301_7e12,
            f1 * 1.363_451_2 * 2.089_874e12,
            f1 * 1.363_451_2 * 2.969_529_5e12,
        ];
        let beta_dm_base = [
            f1 * 0.217 * 2.366_863_8e12,
            f1 * 0.217 * 3.077_870_2e12,
            f1 * 0.217 * 4.432_133e12,
        ];
        let ray_mul = 0.03097f32;
        let mie_mul = 0.001f32;
        let mut beta_dr_c59 = [0.0f32; 3];
        let mut beta_dm_c60 = [0.0f32; 3];
        let mut brm_c61 = [0.0f32; 3];
        for i in 0..3 {
            beta_dr_c59[i] = beta_dr_base[i] * ray_mul;
            beta_dm_c60[i] = beta_dm_base[i] * mie_mul;
            brm_c61[i] = beta_r_base[i] * ray_mul + beta_m_base[i] * mie_mul;
        }
        Self {
            sun_dir_c41: sun.to_array(),
            sun_trans_c55: [1.04367, 1.0126, 0.915236, 94.0],
            terr_refl_c56: [0.0276, 0.0276, 0.0288],
            beta_dr_c59,
            beta_dm_c60,
            brm_c61,
            hg_c63: [0.0, 2.0, 2.0], // g = 1.0 -> (1-g^2, 1+g, 2g)
            extinction: 0.54,
            inscattering: 0.50,
            skybox_scale: 90.0,
            cloud_scale: 8.0,
            superbowl_scale: 0.2,
            superbowl_fog_start: 0.0,
            superbowl_fog_end: 2000.0,
            raw_fog_start: 0.0,
            raw_fog_end: 2000.0,
            raw_fog_rgb: [0.51, 0.58, 0.66],
            raw_use_fog: true,
            raw_skybox_saturation: 0.55,
        }
    }
}

/// Lighting, sky gradient, Hoffman-Preetham scattering, fog, and specular parameters extracted
/// from `TrackSettings*.ini` (`HedgeHog3D.dll!0x100526f0`, `0x10067930`).
///
/// Provenance: hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10067930
#[derive(Debug, Clone, Copy)]
pub struct Atmosphere {
    pub weather_kind: WeatherPresetKind,
    /// Unit vector pointing **toward** the sun.
    pub sun_to_dir: Vec3,
    pub sun_intensity: f32,
    pub ambient_color: [f32; 3],
    pub diffuse_color: [f32; 3],
    pub car_ambient_scale: f32,
    pub car_diffuse_scale: f32,
    /// Retail `Car_Shadow_Alpha` (`[0.0..=1.0]`, exact `0.0` on overcast/night/rain).
    pub car_shadow_alpha: f32,
    /// Retail `Car_Deep_Shadow_Alpha` (`[0.0..=1.0]`, controls `Textures/car_dpshad2.tga` decal).
    pub car_deep_shadow_alpha: f32,
    pub use_fog: bool,
    pub fog_color: [f32; 3],
    pub fog_start: f32,
    pub fog_end: f32,
    /// Peak distance fog blend strength (`0.50` clear atmospheric haze .. `0.95` dense fog).
    pub fog_density: f32,
    /// Overcast sky cloudiness factor (`0.0` clear .. `0.95` heavy rain/snow/fog).
    pub overcast_factor: f32,
    pub skybox_saturation: f32,
    pub sky_zenith: [f32; 3],
    pub sky_horizon: [f32; 3],
    /// Surface wetness (`0.0` dry .. `1.0` heavy rain puddles) driving road/car wet specular response.
    pub wetness: f32,
    /// Raw retail `TrackSettings*.ini` `Specular_Alpha` (`0.0..=1.0`).
    pub specular_alpha: f32,
    /// Raw retail `TrackSettings*.ini` `Specular_Glossiness` (`0.5..=20.0`, default `4.0`).
    pub specular_glossiness: f32,
    pub terrain_reflectance: f32,
    /// Falling precipitation density (`0.0` none .. `1.0` heavy rain/snow; `RBR!0x004a9b80 * 0.01`).
    pub precipitation_intensity: f32,
    /// Dusk / night darkness factor (`0.0` daylight .. `0.7` twilight .. `1.0` night) dimming sky &
    /// ambient/stage daylight so dual dynamic car headlight spotlights carve through the dark.
    pub night_dusk_factor: f32,
    /// Active lowercase `Maps/Clouds.lbs` dome basename (inline ASCII, zero-padded to keep `Copy`).
    pub cloud_name_buf: [u8; 32],
    /// Scattering pipeline mode (`0 = Legacy/Synthetic`, `1 = RetailClassicLbs`, `2 = BtbRx`).
    pub scatter_mode: u32,
    /// Exact CPU-precomputed Hoffman-Preetham scattering registers (`HedgeHog3D.dll!0x1007a130`).
    pub scattering: RetailScatteringConstants,
}

impl Default for Atmosphere {
    fn default() -> Self {
        Self {
            weather_kind: WeatherPresetKind::Clear,
            sun_to_dir: Vec3::new(0.55, 0.65, -0.52).normalize(),
            sun_intensity: 1.0,
            ambient_color: [0.46, 0.48, 0.52],
            diffuse_color: [1.0, 0.96, 0.88],
            car_ambient_scale: 1.1,
            car_diffuse_scale: 1.3,
            car_shadow_alpha: 0.52,
            car_deep_shadow_alpha: 1.0,
            use_fog: false,
            fog_color: [0.68, 0.76, 0.86],
            fog_start: 160.0,
            fog_end: 1400.0,
            fog_density: 0.52,
            overcast_factor: 0.0,
            skybox_saturation: 0.55,
            sky_zenith: [0.22, 0.44, 0.78],
            sky_horizon: [0.72, 0.81, 0.90],
            wetness: 0.0,
            specular_alpha: 0.22,
            specular_glossiness: 4.0,
            terrain_reflectance: 0.06,
            precipitation_intensity: 0.0,
            night_dusk_factor: 0.0,
            cloud_name_buf: [0u8; 32],
            scatter_mode: 0,
            scattering: RetailScatteringConstants::default(),
        }
    }
}

impl Atmosphere {
    /// Returns the active lowercase `Maps/Clouds.lbs` basename (e.g. `"us_clear02"`), or `""`.
    #[must_use]
    pub fn cloud_name_str(&self) -> &str {
        let len = self
            .cloud_name_buf
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.cloud_name_buf.len());
        std::str::from_utf8(&self.cloud_name_buf[..len]).unwrap_or("")
    }

    /// Sets the active `Maps/Clouds.lbs` dome basename (lowercased & truncated to 32 ASCII bytes).
    pub fn set_cloud_name(&mut self, name: &str) {
        self.cloud_name_buf = [0u8; 32];
        let trimmed = name.trim();
        for (dst, src) in self.cloud_name_buf.iter_mut().zip(trimmed.bytes()) {
            *dst = src.to_ascii_lowercase();
        }
    }

    /// Applies a [`TrackWeatherPreset`] in place while preserving stage-type `scatter_mode`
    /// (`1` = classic `.lbs` Hoffman-Preetham, `2` = BTB) and, for BTB stages (`scatter_mode == 2`),
    /// preserving the stage-authored `sun_to_dir` and syncing `scattering.sun_dir_c41` so sun
    /// flares stay aligned with BTB lighting (`Audit C H2 / M5`).
    pub fn apply_weather_preset(&mut self, preset: &TrackWeatherPreset) {
        let prev_scatter_mode = self.scatter_mode;
        let prev_night = self.night_dusk_factor;
        let prev_sun = self.sun_to_dir;
        // Preserve per-track `<track>/FX/scattering.h` no-op override (`Bareyo` / `Bareyo II`,
        // `D4-11` / `D4-R2-1`) across post-load `apply_weather_preset` and `[B]` weather toggles.
        let prev_btb_rx_fog = self.scattering.raw_use_fog && self.use_fog;
        let mut next = Self::from_weather_preset(preset);
        next.scatter_mode = prev_scatter_mode;
        next.night_dusk_factor = prev_night;
        if prev_scatter_mode == 2 && prev_sun.is_finite() && prev_sun.length_squared() > 1e-4 {
            let sun = prev_sun.normalize();
            next.sun_to_dir = sun;
            next.scattering = RetailScatteringConstants::for_btb_rx(sun);
            next.scattering.raw_use_fog = prev_btb_rx_fog;
            next.fog_color = [0.51, 0.58, 0.66];
            next.fog_start = 0.0;
            next.fog_end = 4000.0;
            next.use_fog = prev_btb_rx_fog;
        }
        *self = next;
    }

    /// Converts a parsed `Maps/TrackSettings*.ini` [`TrackWeatherPreset`] into GPU-ready lighting,
    /// Hoffman-Preetham scattering, cloud dome, fog, wetness specular, and precipitation parameters
    /// (`HedgeHog3D.dll!0x100526f0`).
    ///
    /// Provenance: hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10067930
    #[must_use]
    pub fn from_weather_preset(preset: &TrackWeatherPreset) -> Self {
        let fclamp = |v: f32, lo: f32, hi: f32, def: f32| -> f32 {
            if v.is_finite() { v.clamp(lo, hi) } else { def }
        };
        let fmax = |v: f32, lo: f32, def: f32| -> f32 {
            if v.is_finite() { v.max(lo) } else { def.max(lo) }
        };

        let mut atmo = Self {
            weather_kind: preset.kind,
            ..Self::default()
        };
        atmo.scattering = RetailScatteringConstants::from_weather_preset(preset);
        atmo.set_cloud_name(if preset.cloud_name.trim().is_empty() {
            match preset.kind {
                WeatherPresetKind::Clear => "us_clear02",
                WeatherPresetKind::PartlyCloudy => "us_partly_clouded",
                WeatherPresetKind::Overcast => "us_overcast",
                WeatherPresetKind::LightFog | WeatherPresetKind::HeavyFog => "us_clouded",
                WeatherPresetKind::LightRain
                | WeatherPresetKind::HeavyRain
                | WeatherPresetKind::LightSnow
                | WeatherPresetKind::HeavySnow => "us_precipitation",
            }
        } else {
            &preset.cloud_name
        });

        // Align `sun_to_dir` (`frame.sun_dir`) with `SunOffset`-adjusted `scattering.sun_dir_c41`
        // (`HedgeHog3D.dll!0x10080540..0x100806ae`, `Audit C M8`) so CSM shadows, Beckmann
        // specular, car/wet specular, sky glow, and sun flares share one sun vector.
        let scatter_sun = Vec3::from(atmo.scattering.sun_dir_c41);
        if scatter_sun.is_finite() && scatter_sun.length_squared() > 1e-4 {
            atmo.sun_to_dir = scatter_sun.normalize();
        } else {
            let raw_sun = Vec3::from(preset.sun_dir);
            if raw_sun.is_finite() {
                let toward_sun = if raw_sun.y < 0.0 { -raw_sun } else { raw_sun };
                if toward_sun.length_squared() > 1e-4 {
                    atmo.sun_to_dir = toward_sun.normalize();
                }
            }
        }

        let overcast = match preset.kind {
            WeatherPresetKind::Clear => 0.0,
            WeatherPresetKind::PartlyCloudy => 0.25,
            WeatherPresetKind::Overcast => 0.72,
            WeatherPresetKind::LightFog => 0.68,
            WeatherPresetKind::HeavyFog => 0.90,
            WeatherPresetKind::LightRain => 0.82,
            WeatherPresetKind::HeavyRain => 0.95,
            WeatherPresetKind::LightSnow => 0.80,
            WeatherPresetKind::HeavySnow => 0.94,
        };
        atmo.overcast_factor = overcast;
        atmo.skybox_saturation = fclamp(preset.skybox_saturation, 0.0, 1.0, 0.75);
        atmo.sun_intensity = fclamp(preset.sun_intensity / 100.0, 0.35, 1.35, 0.85);

        // Exact retail `TrackSettings*.ini` car lighting constants (`HedgeHog3D.dll!0x10066f00` /
        // `0x1007b930`): preserve authored `Ambient*`, `Diffuse*` (including `0.0` on overcast/rain),
        // and `Car_Ambient_Lighting` / `Car_Diffuse_Lighting` without synthetic rescaling or `[0.15, 2.2]` clamps.
        atmo.ambient_color = [
            fclamp(preset.ambient_rgb[0], 0.0, 4.0, 0.50),
            fclamp(preset.ambient_rgb[1], 0.0, 4.0, 0.50),
            fclamp(preset.ambient_rgb[2], 0.0, 4.0, 0.50),
        ];
        atmo.diffuse_color = [
            fclamp(preset.diffuse_rgb[0], 0.0, 4.0, 0.50),
            fclamp(preset.diffuse_rgb[1], 0.0, 4.0, 0.50),
            fclamp(preset.diffuse_rgb[2], 0.0, 4.0, 0.50),
        ];
        atmo.car_ambient_scale = fclamp(preset.car_ambient_lighting, 0.0, 10.0, 1.0);
        atmo.car_diffuse_scale = fclamp(preset.car_diffuse_lighting, 0.0, 10.0, 1.0);
        // Preserve exact retail `Car_Shadow_Alpha` (`0.0` on overcast/night/rain) and `Car_Deep_Shadow_Alpha`.
        atmo.car_shadow_alpha = fclamp(preset.car_shadow_alpha, 0.0, 1.0, 0.24);
        atmo.car_deep_shadow_alpha = fclamp(preset.car_deep_shadow_alpha, 0.0, 1.0, 1.0);

        let fog = [
            fclamp(preset.fog_rgb[0], 0.0, 1.0, 0.72),
            fclamp(preset.fog_rgb[1], 0.0, 1.0, 0.78),
            fclamp(preset.fog_rgb[2], 0.0, 1.0, 0.85),
        ];
        // Neutralize overly saturated blue fog tints on clear skies for legacy/BTB fallback sky.
        let fog_luma = fog[0] * 0.299 + fog[1] * 0.587 + fog[2] * 0.114;
        let lerp3 = |a: [f32; 3], b: [f32; 3], t: f32| {
            [
                a[0] + (b[0] - a[0]) * t,
                a[1] + (b[1] - a[1]) * t,
                a[2] + (b[2] - a[2]) * t,
            ]
        };
        let neutral_haze = [
            (fog_luma * 1.12 + 0.08).clamp(0.28, 0.92),
            (fog_luma * 1.14 + 0.09).clamp(0.30, 0.93),
            (fog_luma * 1.18 + 0.11).clamp(0.34, 0.96),
        ];
        let clear_horiz = lerp3(
            [
                (fog[0] * 1.05 + 0.08).clamp(0.24, 0.92),
                (fog[1] * 1.05 + 0.08).clamp(0.26, 0.93),
                (fog[2] * 1.02 + 0.08).clamp(0.30, 0.95),
            ],
            neutral_haze,
            0.52,
        );
        let clear_zenith = [
            (fog[0] * 0.45).clamp(0.14, 0.48),
            (fog[1] * 0.68).clamp(0.28, 0.68),
            (fog[2] * 0.96 + 0.08).clamp(0.50, 0.88),
        ];
        let cloud_zenith = [
            (fog[0] * 0.80).clamp(0.20, 0.86),
            (fog[1] * 0.82).clamp(0.21, 0.87),
            (fog[2] * 0.85).clamp(0.23, 0.90),
        ];
        atmo.fog_color = if overcast < 0.35 {
            lerp3(fog, neutral_haze, 0.55)
        } else {
            fog
        };
        atmo.sky_horizon = lerp3(clear_horiz, fog, overcast);
        atmo.sky_zenith = lerp3(
            clear_zenith,
            cloud_zenith,
            overcast.max(1.0 - atmo.skybox_saturation * 1.4).clamp(0.0, 1.0),
        );

        let heavy_weather_fog = matches!(
            preset.kind,
            WeatherPresetKind::Overcast
                | WeatherPresetKind::LightFog
                | WeatherPresetKind::HeavyFog
                | WeatherPresetKind::LightRain
                | WeatherPresetKind::HeavyRain
                | WeatherPresetKind::LightSnow
                | WeatherPresetKind::HeavySnow
        );
        atmo.use_fog = heavy_weather_fog || preset.use_fog;
        if heavy_weather_fog {
            let (min_start, min_span, density) = match preset.kind {
                WeatherPresetKind::HeavyFog => (14.0, 125.0, 0.86),
                WeatherPresetKind::LightFog => (24.0, 220.0, 0.70),
                WeatherPresetKind::HeavyRain => (22.0, 195.0, 0.70),
                WeatherPresetKind::HeavySnow => (18.0, 165.0, 0.76),
                WeatherPresetKind::LightRain | WeatherPresetKind::LightSnow => (32.0, 260.0, 0.58),
                _ => (60.0, 420.0, 0.46), // Overcast
            };
            atmo.fog_start = fmax(preset.fog_start, min_start, min_start);
            atmo.fog_end = fmax(preset.fog_end, atmo.fog_start + min_span, atmo.fog_start + min_span);
            atmo.fog_density = density;
        } else {
            atmo.fog_start = fmax(preset.fog_start, 220.0, 220.0);
            atmo.fog_end = fmax(preset.fog_end, atmo.fog_start + 950.0, atmo.fog_start + 950.0);
            atmo.fog_density = if preset.use_fog { 0.36 } else { 0.26 };
        }

        atmo.wetness = fclamp(preset.wetness, 0.0, 1.0, 0.0);
        // Preserve raw retail `Specular_Alpha` (`0..1`) & `Specular_Glossiness` (`0.5..20`) for Beckmann `RL*Specular*`.
        atmo.specular_alpha = fclamp(preset.specular_alpha, 0.0, 1.0, 0.25);
        atmo.specular_glossiness = fclamp(preset.specular_glossiness, 0.5, 20.0, 4.0);
        atmo.terrain_reflectance = fclamp(preset.terrain_reflectance, 0.0, 0.40, 0.06);
        atmo.precipitation_intensity = fclamp(preset.precipitation_intensity, 0.0, 1.0, 0.0);
        atmo
    }
}

/// Stage start line world position and forward direction (from `.lbs`/`.trk` driveline).
#[derive(Debug, Clone, Copy)]
pub struct StageStartPose {
    pub position: Vec3,
    pub forward: Vec3,
}

impl Default for StageStartPose {
    fn default() -> Self {
        Self {
            position: Vec3::ZERO,
            forward: Vec3::Z,
        }
    }
}

/// Exact affine AABB transform (Arvo's method: `c' = M*c`, `h' = |M3|*h`).
#[inline]
#[must_use]
pub(crate) fn transform_aabb(mat: Mat4, min: Vec3, max: Vec3) -> (Vec3, Vec3) {
    let center = (min + max) * 0.5;
    let half = (max - min).abs() * 0.5;
    let wc = mat.transform_point3(center);
    let wx = mat.x_axis.truncate().abs() * half.x
        + mat.y_axis.truncate().abs() * half.y
        + mat.z_axis.truncate().abs() * half.z;
    (wc - wx, wc + wx)
}

/// Single triangle face of a baked car stencil shadow volume mesh (`HedgeHog3D.dll!0x10040df0`).
///
/// Provenance: hedgehog3d_dll:0x1000a7c0, hedgehog3d_dll:0x10040df0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarShadowFace {
    pub vertices: [u32; 3],
    pub normal: [f32; 3],
}

/// CPU-side car stencil shadow volume mesh attached to an exterior `e_*` car geometry node
/// (`CHH_ShadowGeometry`, `HedgeHog3D.dll!0x1000a7c0`, `0x1001fac0`, `0x1001fb30`, `0x1003ff50`).
///
/// Vertices and face normals are pre-baked into the space of `transform_slot` (`0` = static world,
/// `1` = car body, `2..=5` = wheels, `12..=18` = detachable panels). Each frame,
/// `StencilShadowRenderer` extrudes every lit triangle (`dot(normal, L_local) <= 0.0`) along
/// `L_local * 20.0` into a 6-vertex, 7-triangle open-bottom prism (`0x10040df0`).
///
/// Provenance: hedgehog3d_dll:0x1003f690, hedgehog3d_dll:0x10040df0, hedgehog3d_dll:0x10041810
#[derive(Debug, Clone, PartialEq)]
pub struct CarShadowVolumeMesh {
    pub name: String,
    pub transform_slot: u32,
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<CarShadowFace>,
}

/// Complete CPU-side renderable scene (stage + optional car) ready for GPU upload.
#[derive(Debug, Clone)]
pub struct SceneData {
    pub vertices: Vec<GpuVertex>,
    pub indices: Vec<u32>,
    pub draws: Vec<DrawSurface>,
    /// Repeated static stage/BTB meshes rendered via GPU instancing (Model A chunked CPU cull).
    pub instanced_groups: Vec<InstancedDrawGroup>,
    pub textures: Vec<TextureAsset>,
    /// Parallel linear-space upload flags for `textures` (`true` uploads as `Unorm` rather than
    /// `UnormSrgb`, required for BTB normal maps and `.lbs` linear shadow maps; `RR-5`, `RR-8`).
    pub texture_is_linear: Vec<bool>,
    pub atmosphere: Atmosphere,
    pub start_pose: StageStartPose,
    /// Optional game root path used by `Renderer` to load `Textures/particles.dat` & `Textures/WS_Broken.dds`.
    pub game_root: Option<std::path::PathBuf>,
    /// Initial world transform for car meshes (`transform_slot == 1..=5` when dynamic, or static placement).
    pub car_initial_body_matrix: Mat4,
    /// `true` when the loaded car uses dynamic transform slots (`models[1..=5]`).
    pub car_is_dynamic: bool,
    /// Vertical lift applied to car `.sgc` vertices so tyres sit flush at local `y = 0`.
    pub car_ground_offset_y: f32,
    /// Parsed `<car>.ini` camera presets (`[Cam_*]`) and wheel spray points (`[Point_dirtspray_*]`).
    pub car_ini: Option<CarIniData>,
    /// Resolved car light flares (`<car>_settings.ini` + `[Point_light_*]`) shifted into car-local space.
    pub car_light_flares: Vec<CarLightFlareDef>,
    /// Optional per-car texture folder (`Cars/<car>/Textures`) for per-light flare sprites (`A5-O4-5`).
    pub car_light_flare_dir: Option<std::path::PathBuf>,
    /// Wheel hub pivot centers `[LF, RF, LB, RB]` in car-local `.sgc` Y-up space (after ground-flush shift).
    pub car_wheel_pivots: [Vec3; 4],
    /// Brake disc / upright pivot centers `[LF, RF, LB, RB]` in car-local `.sgc` Y-up space (`RR-2`).
    pub car_brakedisc_pivots: [Vec3; 4],
    /// Unsprung knuckle/upright (`e_wheelgrunk_*`) rest pivot origins `[LF, RF, LB, RB]` in car-local space.
    pub car_grunk_pivots: [Vec3; 4],
    /// Articulated 2-point aim suspension linkages (`e_wheel{hang,prop,stag,susp}_*`, `locomotion_dll:0x1001ba50`).
    pub car_articulated_links: Vec<ArticulatedWheelLink>,
    /// Engine bay anchor point (`[Point_engine]`, shifted into car-local `.sgc` Y-up space)
    /// used for radiator steam and engine fire emitters (`RBR!0x005dca90`, `0x005e2eef`).
    pub car_engine_point: Option<Vec3>,
    /// Dynamic 4-node roof whip antenna rest chains in car-local `.sgc` Y-up space
    /// (`HedgeHog3D.dll!0x10018b00`, loaded from `<car>.ini` `[Point_antenna_01..16]` or `.sgc` nodes).
    pub car_antenna_chains: Vec<[Vec3; 4]>,
    /// True when dynamic car wheel vertices were re-centered around local `(0, 0, 0)` (`RR-2`).
    pub car_wheels_centered: bool,
    /// True when dynamic ghost wheel vertices were re-centered around local `(0, 0, 0)` (`RR-2`).
    pub ghost_wheels_centered: bool,
    /// Steering wheel hub `NodeTM` (shifted by `car_ground_offset_y`) in car-local `.sgc` Y-up space.
    pub car_steering_node_matrix: Option<Mat4>,
    /// Interior `i_steeringwheel` hub `NodeTM` (55/108 shipped cars differ from `e_steeringwheel` by `> 1 mm`).
    pub car_interior_steering_node_matrix: Option<Mat4>,
    /// Left windshield wiper spindle `(node_mat, sweep_sign)` (`+1.0`/`-1.0` around local `+Z` to sweep upward).
    pub car_wiper_left_node: Option<(Mat4, f32)>,
    /// Right windshield wiper spindle `(node_mat, sweep_sign)` (`+1.0`/`-1.0` around local `+Z` to sweep upward).
    pub car_wiper_right_node: Option<(Mat4, f32)>,
    /// Interior `i_wiper_l` spindle `(node_mat, sweep_sign)` (123 wiper pairs differ between `e_*` and `i_*`).
    pub car_interior_wiper_left_node: Option<(Mat4, f32)>,
    /// Interior `i_wiper_r` spindle `(node_mat, sweep_sign)`.
    pub car_interior_wiper_right_node: Option<(Mat4, f32)>,
    /// Centroid of each detachable panel (`SgcDetachablePanelKind::ALL`) in car-local `.sgc` Y-up space
    /// (used as tumbling 6-DOF center-of-mass pivot once detached).
    pub car_panel_pivots: [Vec3; 7],
    /// Hinge/mount pivot of each detachable panel (`SgcDetachablePanelKind::ALL`) in car-local `.sgc`
    /// Y-up space, sourced from authored `.sgc` `NodeTM` origins with AABB hinge-edge fallback
    /// (used for retail 2-stage loose/flapping rotation before detachment).
    pub car_panel_hinge_pivots: [Vec3; 7],
    /// Bonnet hinge lift sign (`+1.0` for cowl-hinged bonnets where `hinge.z >= centroid.z`;
    /// `-1.0` for front-hinged/mid-engine bonnets where `hinge.z < centroid.z`, `E2-R2-L2`).
    pub car_bonnet_hinge_sign: f32,
    /// Deformable `.sgc` car meshes retaining CPU base vertices & 64-zone weights for live crumple updates.
    pub deformable_car_meshes: Vec<DeformableCarMesh>,
    /// Retail `(17, 0)` car stencil shadow volume meshes (`CHH_ShadowGeometry`, `HedgeHog3D.dll!0x10040df0`).
    pub car_shadow_volumes: Vec<CarShadowVolumeMesh>,
    /// Live `.sgs` skinned characters animated by `.sga` clips (marshals, spectators, driver).
    pub animated_characters: Vec<AnimatedCharacterInstance>,
    /// Dynamic tearing `.fnc` stage fence chains (`NStickSystem`, `RBR!0x00602240`).
    pub fence_chains: Vec<crate::fence_cloth::FenceClothChainDef>,
    /// Live RSF `Plugins/RBRHUD/gauges/` offscreen RT targets bound onto car cockpit textures.
    pub rbrhud_gauges: Vec<crate::rbrhud::RbrHudGaugeSceneTarget>,
    /// Ghost car wheel hub pivot centers `[LF, RF, LB, RB]` (`CarLoadOptions::as_ghost`).
    pub ghost_wheel_pivots: [Vec3; 4],
    /// World placement transform of the stage's 3D `START_CLOCK` InteractiveObject (`HedgeHog3D.dll!0x100706c0`).
    pub start_clock_matrix: Option<Mat4>,
    /// Car-local `.sgc` dummy node anchors for interior driver/co-driver rigging & mirror camera.
    pub car_crew_anchors: CarCrewAnchors,
    /// Inferred RBR `Scripts.rbz` region folder (`"arctic"`, `"canberra"`, `"hokkaido"`, `"montblanc"`, `"pirelli"`, `"ramada"`).
    pub stage_region: String,
    /// Optional numeric classic stage track ID parsed from `track-<id>_*` (used to skip
    /// frontend/Rally School tracks `{4, 68, 69, 72..=89}` during car-flip spectator preload).
    pub stage_track_id: Option<u32>,
    /// Stage-authored trackside animated character/hazard placements decoded from `.lbs` chunk `(2, 0x0e)`.
    pub stage_animated_placements: Vec<LbsAnimatedPlacement>,
    /// Stage-authored random animated character groups decoded from `.lbs` chunk `(2, 0x0f)` (`RR-13`).
    pub stage_animation_groups: Vec<LbsAnimationGroup>,
    /// Stage-authored `.dls` speed-lead character animation triggers (`RBR!0x00477ff0`, `RR-13`).
    pub stage_animation_triggers: Vec<DlsAnimationTrigger>,
    /// Stage spatial visibility cell AABBs from `.lbs` `(2, 0x0a)` (`HedgeHog3D.dll!0x10056d90`).
    pub stage_visibility_aabbs: Vec<([f32; 3], [f32; 3])>,
    /// Stage global bounding box `(min, max)` from `.lbs` `(2, 0x10)` (`HedgeHog3D.dll!0x100597c0`).
    pub stage_track_bounds: Option<([f32; 3], [f32; 3])>,
    /// Per-car `.sgc` `k_windscreen` physical quad aspect `W / H` (`HedgeHog3D.dll!0x100201b0` +
    /// `RBR!0x005f6930`), driving car-proportional 2D rain/wiper horizontal scaling.
    pub windscreen_quad_aspect: Option<f32>,
    /// Per-car `.sgc` `k_windscreen` UV-to-world scale (`HedgeHog3D.dll!0x100201b0 +0x70`).
    pub windscreen_uv_world_scale: Option<f32>,
    /// Per-car projected 2D windscreen wiper pivots `[left, right]` in top-down normalized UV
    /// (`LocoMotion.dll!0x1001c340` -> `RBR!0x005f8590`), overriding `0x005f8a50` fallback pivots.
    pub windscreen_wiper_pivots: Option<[[f32; 2]; 2]>,
    pub stage_textures_resolved: usize,
    pub stage_textures_total: usize,
    pub car_textures_resolved: usize,
    pub car_textures_total: usize,
}

impl SceneData {
    /// Creates an empty scene with index 0 reserved for a 1×1 white fallback texture.
    #[must_use]
    pub fn new() -> Self {
        Self {
            vertices: Vec::new(),
            indices: Vec::new(),
            draws: Vec::new(),
            instanced_groups: Vec::new(),
            textures: vec![TextureAsset::solid_rgba("<white>", [255, 255, 255, 255])],
            texture_is_linear: vec![false],
            atmosphere: Atmosphere::default(),
            start_pose: StageStartPose::default(),
            game_root: None,
            car_initial_body_matrix: Mat4::IDENTITY,
            car_is_dynamic: false,
            car_ground_offset_y: 0.0,
            car_ini: None,
            car_light_flares: Vec::new(),
            car_light_flare_dir: None,
            car_wheel_pivots: [Vec3::ZERO; 4],
            car_brakedisc_pivots: [Vec3::ZERO; 4],
            car_grunk_pivots: [Vec3::ZERO; 4],
            car_articulated_links: Vec::new(),
            car_engine_point: None,
            car_antenna_chains: Vec::new(),
            car_wheels_centered: false,
            ghost_wheels_centered: false,
            car_steering_node_matrix: None,
            car_interior_steering_node_matrix: None,
            car_wiper_left_node: None,
            car_wiper_right_node: None,
            car_interior_wiper_left_node: None,
            car_interior_wiper_right_node: None,
            car_panel_pivots: [Vec3::ZERO; 7],
            car_panel_hinge_pivots: [Vec3::ZERO; 7],
            car_bonnet_hinge_sign: 1.0,
            deformable_car_meshes: Vec::new(),
            car_shadow_volumes: Vec::new(),
            animated_characters: Vec::new(),
            fence_chains: Vec::new(),
            rbrhud_gauges: Vec::new(),
            ghost_wheel_pivots: [Vec3::ZERO; 4],
            start_clock_matrix: None,
            car_crew_anchors: CarCrewAnchors::default(),
            stage_region: "pirelli".to_string(),
            stage_track_id: None,
            stage_animated_placements: Vec::new(),
            stage_animation_groups: Vec::new(),
            stage_animation_triggers: Vec::new(),
            stage_visibility_aabbs: Vec::new(),
            stage_track_bounds: None,
            windscreen_quad_aspect: None,
            windscreen_uv_world_scale: None,
            windscreen_wiper_pivots: None,
            stage_textures_resolved: 0,
            stage_textures_total: 0,
            car_textures_resolved: 0,
            car_textures_total: 0,
        }
    }

    /// Appends an sRGB texture asset and returns its texture table index.
    pub fn push_texture(&mut self, tex: TextureAsset) -> usize {
        let idx = self.textures.len();
        self.textures.push(tex);
        self.texture_is_linear.push(false);
        idx
    }

    /// Appends a linear (non-sRGB `Unorm`) texture asset (e.g. BTB normal map or `.lbs` shadow
    /// lightmap) and returns its texture table index (`RR-5`, `RR-8`).
    pub fn push_linear_texture(&mut self, tex: TextureAsset) -> usize {
        let idx = self.textures.len();
        self.textures.push(tex);
        self.texture_is_linear.push(true);
        idx
    }

    /// Returns whether texture slot `idx` should be uploaded in linear UNORM space.
    #[must_use]
    pub fn is_texture_linear(&self, idx: usize) -> bool {
        self.texture_is_linear.get(idx).copied().unwrap_or(false)
    }

    /// Releases bulky CPU-side geometry, draw, texture, and animation payloads after GPU upload
    /// succeeds, freeing ~100–350 MB of duplicate RAM on heavy stages while keeping lightweight
    /// scene metadata (`car_ini`, `car_ground_offset_y`, `start_pose`, `game_root`, `atmosphere`).
    pub fn release_uploaded_buffers(&mut self) {
        self.vertices.clear();
        self.vertices.shrink_to_fit();
        self.indices.clear();
        self.indices.shrink_to_fit();
        self.draws.clear();
        self.draws.shrink_to_fit();
        self.instanced_groups.clear();
        self.instanced_groups.shrink_to_fit();
        self.textures.clear();
        self.textures.shrink_to_fit();
        self.texture_is_linear.clear();
        self.texture_is_linear.shrink_to_fit();
        self.deformable_car_meshes.clear();
        self.deformable_car_meshes.shrink_to_fit();
        self.animated_characters.clear();
        self.animated_characters.shrink_to_fit();
        self.fence_chains.clear();
        self.fence_chains.shrink_to_fit();
        self.stage_animated_placements.clear();
        self.stage_animated_placements.shrink_to_fit();
        self.stage_animation_groups.clear();
        self.stage_animation_groups.shrink_to_fit();
        self.stage_animation_triggers.clear();
        self.stage_animation_triggers.shrink_to_fit();
    }

    /// Returns a tight `(bounds_min, bounds_max)` AABB for `draw`, using pre-populated bounds when
    /// valid (`min <= max` and finite) or computing exact bounds from its indexed vertices.
    #[must_use]
    pub fn resolve_draw_bounds(&self, draw: &DrawSurface) -> (Vec3, Vec3) {
        if draw.bounds_min.is_finite()
            && draw.bounds_max.is_finite()
            && draw.bounds_min.x <= draw.bounds_max.x
            && draw.bounds_min.y <= draw.bounds_max.y
            && draw.bounds_min.z <= draw.bounds_max.z
        {
            return (draw.bounds_min, draw.bounds_max);
        }
        let start = draw.first_index as usize;
        let end = start.saturating_add(draw.index_count as usize).min(self.indices.len());
        let voff = draw.vertex_offset as usize;
        let mut mn = Vec3::splat(f32::INFINITY);
        let mut mx = Vec3::splat(f32::NEG_INFINITY);
        for &idx in &self.indices[start..end] {
            if let Some(v) = self.vertices.get(voff.saturating_add(idx as usize)) {
                let p = Vec3::from(v.position);
                if p.is_finite() {
                    mn = mn.min(p);
                    mx = mx.max(p);
                }
            }
        }
        if mn.is_finite() && mx.is_finite() {
            (mn, mx)
        } else {
            (draw.bounds_center - Vec3::ONE, draw.bounds_center + Vec3::ONE)
        }
    }
}

impl Default for SceneData {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::ini::{IniDoc, TrackWeatherPreset, WeatherPresetKind};
    use std::path::PathBuf;

    fn assert_scattering_finite(label: &str, sc: &RetailScatteringConstants) {
        for v in sc
            .sun_dir_c41
            .iter()
            .chain(sc.sun_trans_c55.iter())
            .chain(sc.terr_refl_c56.iter())
            .chain(sc.beta_dr_c59.iter())
            .chain(sc.beta_dm_c60.iter())
            .chain(sc.brm_c61.iter())
            .chain(sc.hg_c63.iter())
            .chain(sc.raw_fog_rgb.iter())
            .chain(
                [
                    sc.extinction,
                    sc.inscattering,
                    sc.skybox_scale,
                    sc.cloud_scale,
                    sc.superbowl_scale,
                    sc.superbowl_fog_start,
                    sc.superbowl_fog_end,
                    sc.raw_fog_start,
                    sc.raw_fog_end,
                    sc.raw_skybox_saturation,
                ]
                .iter(),
            )
        {
            assert!(v.is_finite(), "{label}: non-finite scattering value {v}");
        }
        // Retail `HedgeHog3D.dll!0x1007a752..0x1007a7fe` allows signed/inverted fog ranges
        // (`FogEnd < FogStart`, e.g. Bergheim night `[151O_M_crisp_clear]`), requiring only a
        // non-degenerate span (`|end - start| >= 1e-3`).
        assert!(
            (sc.raw_fog_end - sc.raw_fog_start).abs() >= 1e-3,
            "{label}: degenerate zero-span fog range"
        );
        assert!(
            (sc.superbowl_fog_end - sc.superbowl_fog_start).abs() >= 1e-3,
            "{label}: degenerate zero-span superbowl fog range"
        );
    }

    #[test]
    fn retail_scattering_constants_sweep_all_shipped_track_settings_and_nan_fuzz() {
        // 1. Golden `c63.y = 1 + g` quirk (`HedgeHog3D.dll!0x1007a43a`) & SunOffset shift.
        let mut p = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
        p.greenstein_value = 0.8;
        let sc = RetailScatteringConstants::from_weather_preset(&p);
        assert_scattering_finite("default_clear", &sc);
        assert!((sc.hg_c63[0] - 0.36).abs() < 1e-5);
        assert!((sc.hg_c63[1] - 1.8).abs() < 1e-5, "c63.y must be 1+g (not 1+g^2)");
        assert!((sc.hg_c63[2] - 1.6).abs() < 1e-5);

        let mut p_off = p.clone();
        p_off.sun_offset = 1.0;
        let sc_off = RetailScatteringConstants::from_weather_preset(&p_off);
        assert!(
            sc_off.sun_dir_c41[1] > sc.sun_dir_c41[1] + 0.05,
            "positive SunOffset must raise sun elevation (+20 deg)"
        );

        // 2. NaN / Inf / g=1.0 / Turbidity=0 / Terrain_Reflectance=0 edge cases.
        let mut fuzz = TrackWeatherPreset::default_for(WeatherPresetKind::Overcast, 0.0);
        fuzz.sun_dir = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY];
        fuzz.turbidity = f32::NAN;
        fuzz.greenstein_value = 1.0;
        fuzz.rayleigh_multiplier = f32::INFINITY;
        fuzz.mie_multiplier = f32::NEG_INFINITY;
        fuzz.terrain_reflectance = 0.0;
        fuzz.fog_start = f32::NAN;
        fuzz.fog_end = -1000.0;
        fuzz.superbowl_scale = f32::NAN;
        let sc_fuzz = RetailScatteringConstants::from_weather_preset(&fuzz);
        assert_scattering_finite("nan_fuzz", &sc_fuzz);
        assert!((sc_fuzz.hg_c63[0]).abs() < 1e-6);

        // 3. Exhaustive sweep over every shipped `Maps/**/TrackSettings*.ini` section (672+ sections).
        let maps_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if !maps_dir.is_dir() {
            return;
        }
        let mut files = Vec::new();
        let mut stack = vec![maps_dir];
        while let Some(dir) = stack.pop() {
            if let Ok(rd) = std::fs::read_dir(&dir) {
                for ent in rd.flatten() {
                    let path = ent.path();
                    if path.is_dir() {
                        stack.push(path);
                    } else if let Some(name) = path.file_name().and_then(|s| s.to_str()) {
                        let low = name.to_ascii_lowercase();
                        if low.contains("tracksettings") && low.ends_with(".ini") {
                            files.push(path);
                        }
                    }
                }
            }
        }
        let mut sections_checked = 0usize;
        for f in files {
            let Ok(bytes) = std::fs::read(&f) else {
                continue;
            };
            let doc = IniDoc::parse_bytes(&bytes);
            for preset in rbr_formats::ini::parse_track_settings_ini(&doc) {
                let atmo = Atmosphere::from_weather_preset(&preset);
                assert_scattering_finite(
                    &format!("{}[{}]", f.display(), preset.section_name),
                    &atmo.scattering,
                );
                sections_checked += 1;
            }
        }
        assert!(
            sections_checked >= 500,
            "expected >= 500 shipped TrackSettings sections swept, got {sections_checked}"
        );
    }

    #[test]
    fn audit_c_h2_apply_weather_preset_preserves_scatter_mode_and_btb_sun() {
        let preset = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);

        // Classic `.lbs` stage (`scatter_mode = 1`): must stay `1` after applying weather preset.
        let mut lbs_atmo = Atmosphere {
            scatter_mode: 1,
            night_dusk_factor: 0.4,
            ..Atmosphere::default()
        };
        lbs_atmo.apply_weather_preset(&preset);
        assert_eq!(lbs_atmo.scatter_mode, 1);
        assert!((lbs_atmo.night_dusk_factor - 0.4).abs() < 1e-6);

        // BTB stage (`scatter_mode = 2`): must preserve `scatter_mode = 2`, stage-authored
        // `sun_dir`, AND track-local `FX/scattering.h` fog flag (`D4-R2-1`).
        let btb_sun = Vec3::new(-0.3, 0.8, 0.5).normalize();
        let mut btb_atmo = Atmosphere {
            scatter_mode: 2,
            sun_to_dir: btb_sun,
            use_fog: true,
            scattering: RetailScatteringConstants::for_btb_rx(btb_sun),
            ..Atmosphere::default()
        };
        btb_atmo.apply_weather_preset(&preset);
        assert_eq!(btb_atmo.scatter_mode, 2);
        assert!((btb_atmo.sun_to_dir - btb_sun).length() < 1e-5);
        assert!((Vec3::from(btb_atmo.scattering.sun_dir_c41) - btb_sun).length() < 1e-5);
        assert!(btb_atmo.use_fog && btb_atmo.scattering.raw_use_fog);

        // No-op `<track>/FX/scattering.h` (`Bareyo` / `Bareyo II`) must stay fog-free after weather preset!
        let mut bareyo_rx = RetailScatteringConstants::for_btb_rx(btb_sun);
        bareyo_rx.raw_use_fog = false;
        let mut bareyo_atmo = Atmosphere {
            scatter_mode: 2,
            sun_to_dir: btb_sun,
            use_fog: false,
            scattering: bareyo_rx,
            ..Atmosphere::default()
        };
        bareyo_atmo.apply_weather_preset(&preset);
        assert!(
            !bareyo_atmo.use_fog && !bareyo_atmo.scattering.raw_use_fog,
            "D4-R2-1: apply_weather_preset must preserve track-local no-op FX/scattering.h fog=false"
        );

        // M8: `Atmosphere::from_weather_preset` must align `sun_to_dir` with `SunOffset`-adjusted
        // `scattering.sun_dir_c41` (non-zero `SunOffset = 1.0` shifts elevation by 20°).
        let mut p_off = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
        p_off.sun_offset = 1.0;
        let atmo_off = Atmosphere::from_weather_preset(&p_off);
        let atmo_zero = Atmosphere::from_weather_preset(&preset);
        assert!(
            (atmo_off.sun_to_dir - Vec3::from(atmo_off.scattering.sun_dir_c41)).length() < 1e-5,
            "sun_to_dir must match scattering.sun_dir_c41"
        );
        assert!(
            atmo_off.sun_to_dir.y > atmo_zero.sun_to_dir.y + 0.15,
            "SunOffset=+1.0 must elevate sun_to_dir by ~20 deg (got {} vs {})",
            atmo_off.sun_to_dir.y,
            atmo_zero.sun_to_dir.y
        );

        // L3: Inverted retail fog (`FogStart=20, FogEnd=0`, e.g. `TrackSettings151.ini`) must be
        // preserved with signed `fog_end < fog_start` instead of clamping to a 1 m black wall.
        let mut p_inv = TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0);
        p_inv.use_fog = true;
        p_inv.fog_start = 20.0;
        p_inv.fog_end = 0.0;
        p_inv.superbowl_fog_start = 30.0;
        p_inv.superbowl_fog_end = 15.0;
        let atmo_inv = Atmosphere::from_weather_preset(&p_inv);
        assert_eq!(atmo_inv.scattering.raw_fog_start, 20.0);
        assert_eq!(atmo_inv.scattering.raw_fog_end, 0.0);
        assert_eq!(atmo_inv.scattering.superbowl_fog_start, 30.0);
        assert_eq!(atmo_inv.scattering.superbowl_fog_end, 15.0);
    }
}
