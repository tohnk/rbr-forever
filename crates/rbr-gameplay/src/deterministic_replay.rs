//! Deterministic fixed-timestep `.rpl` input-replay re-simulation and bitwise determinism
//! verification (`RBR!0x0047f420`, `0x0048d130`, `0x00499ff0`, `0x0049a130`, `0x0049af10`).
//!
//! Feeds decoded 9-byte `CSigQuantizedCarControl` packets from an [`RplReplayFile`] directly into
//! [`VehicleSim::step_fixed_once`] at exact `FIXED_DT = 1/300 s` cadence, producing a full 3D
//! [`ReplayRecording`] (poses, wheel steer/spin/jounce, RPM, gear, telemetry) plus a bit-exact
//! IEEE-754 state fingerprint and FNV-1a trajectory hash.

use glam::Vec3;
use rbr_formats::replay::{
    REPLAY_FLAG_RESET_ON_TRACK, REPLAY_FLAG_RESET_TO_START, RPL_FLAG_CALL_FOR_HELP,
    RPL_FLAG_RESPAWN, RPL_FLAG_SHIFT_DOWN, RPL_FLAG_SHIFT_UP, ReplayFrame, ReplayHeader,
    ReplayRecording, RplReplayFile,
};
use rbr_formats::setup::CarSetupDoc;
use rbr_physics::{
    CarInputs, CarPhysicsConfig, FIXED_DT, StageCollision, TyreCompound, VehicleDamageState,
    VehicleSim, VehicleStateFingerprint,
};

use crate::driveline::{DrivelineProjection, DrivelineTrack};

/// Retail maximum linear speed (m/s) permitting Call-for-Help recovery (`RBR!0x004e7767`,
/// `0x0072dcdc = 1.5f`). Above this speed, `0x004e7730` returns `0` with error code `4`.
const RETAIL_CFH_MAX_SPEED_MPS: f32 = 1.5;

/// Configuration controlling deterministic `.rpl` re-simulation.
#[derive(Debug, Clone)]
pub struct DeterministicReplayConfig {
    pub stage_spec: String,
    pub car_path: String,
    pub physics_pack: String,
    /// Target 3D pose capture rate in Hz (exact integer divisor of 300 Hz, default `30.0`).
    pub sample_hz: f32,
    /// When `true`, parses and applies `rpl.embedded_setup_lsp` before simulating frame 0.
    pub apply_embedded_setup: bool,
    /// Optional cap on simulated input frames (`None` simulates the entire `.rpl`).
    pub max_input_frames: Option<usize>,
    /// Optional stage driveline used by `RPL_FLAG_CALL_FOR_HELP` (`0x20`) to recover onto the
    /// nearest continuous spline pose (`RBR!0x004e7730` / `0x004e6dd0` / `0x004e5530`), distinct
    /// from `RPL_FLAG_RESPAWN` (`0x40`).
    pub driveline: Option<DrivelineTrack>,
    /// Road surface wetness in `0.0..=1.0` fed into `VehicleSim::set_weather_conditions`
    /// (`RBR!0x00531c70`, `NGP.dll!0x10089ee0`; default `0.0`).
    pub road_wetness: f32,
    /// Ambient temperature offset in Kelvin relative to ISA sea-level (`288.15 K`, default `0.0`).
    pub ambient_temp_offset_k: f32,
    /// Optional stage condition metadata (`"dry"`/`"damp"`/`"wet"`) stamped into the emitted `.rbrrpl`.
    pub stage_condition: Option<String>,
    /// Optional stage surface wear metadata stamped into the emitted `.rbrrpl`.
    pub stage_wear: Option<rbr_formats::StageWear>,
}

impl DeterministicReplayConfig {
    #[must_use]
    pub fn new(
        stage_spec: impl Into<String>,
        car_path: impl Into<String>,
        physics_pack: impl Into<String>,
    ) -> Self {
        Self {
            stage_spec: stage_spec.into(),
            car_path: car_path.into(),
            physics_pack: physics_pack.into(),
            sample_hz: 30.0,
            apply_embedded_setup: true,
            max_input_frames: None,
            driveline: None,
            road_wetness: 0.0,
            ambient_temp_offset_k: 0.0,
            stage_condition: None,
            stage_wear: None,
        }
    }
}

/// Summary telemetry and cryptographic-style bit-exact fingerprint of one deterministic `.rpl` run.
#[derive(Debug, Clone, PartialEq)]
pub struct DeterministicRunSummary {
    pub input_frames_simulated: usize,
    pub physics_steps_simulated: usize,
    pub input_hz: u32,
    pub substeps_per_input: usize,
    pub duration_s: f32,
    pub distance_traveled_m: f32,
    pub max_speed_kmh: f32,
    /// Number of accepted gear-target transitions produced by dispatched `.rpl` shift / direct-gear
    /// requests across all expanded input ticks (`RBR!0x0049af10` -> `0x00537a80`).
    pub shift_events: usize,
    pub applied_embedded_setup: bool,
    pub final_gearbox_health: f32,
    pub final_fingerprint: VehicleStateFingerprint,
    /// FNV-1a 64-bit hash folded over exact `f32::to_bits()` pose/velocity/RPM/wheel state of every
    /// sampled frame across the entire trajectory.
    pub trajectory_hash_u64: u64,
}

/// Complete output of re-simulating an `.rpl` input stream through [`VehicleSim`].
#[derive(Debug, Clone)]
pub struct DeterministicReplayResult {
    pub recording: ReplayRecording,
    pub summary: DeterministicRunSummary,
}

/// Comparison report produced by [`verify_rpl_bitwise_determinism`].
#[derive(Debug, Clone)]
pub struct BitwiseDeterminismReport {
    pub bitwise_identical: bool,
    pub encoded_bytes_identical: bool,
    pub run_a: DeterministicRunSummary,
    pub run_b: DeterministicRunSummary,
    pub recording: ReplayRecording,
}

/// Deterministically re-simulates an RBR `.rpl` input stream through [`VehicleSim`] at fixed
/// 300 Hz (`FIXED_DT = 1/300 s`), returning a playable 3D [`ReplayRecording`] and exact bit-level
/// verification summary.
///
/// Provenance: rbr_sse_non4gb:0x0047f420, rbr_sse_non4gb:0x0048d130, rbr_sse_non4gb:0x0049a130, rbr_sse_non4gb:0x0049af10
#[must_use]
pub fn simulate_rpl_deterministically(
    rpl: &RplReplayFile,
    stage: &StageCollision,
    car_config: &CarPhysicsConfig,
    tyre: TyreCompound,
    start_pos_phys: Vec3,
    start_fwd_phys: Vec3,
    opts: &DeterministicReplayConfig,
) -> DeterministicReplayResult {
    let mut sim = VehicleSim::new(
        car_config.clone(),
        tyre,
        stage,
        start_pos_phys,
        start_fwd_phys,
    );
    sim.set_weather_conditions(opts.road_wetness, opts.ambient_temp_offset_k);

    if let Some(snap) = &rpl.damage_snapshot
        && !snap.is_pristine()
    {
        sim.set_stage_start_damage(VehicleDamageState::from_rpl_damage_snapshot(snap));
    }

    let mut applied_embedded_setup = false;
    if opts.apply_embedded_setup
        && let Some(lsp_text) = &rpl.embedded_setup_lsp
        && let Ok(lsp_doc) = rbr_formats::lsp::LspDocument::parse_str(lsp_text)
        && let Ok(setup_doc) = CarSetupDoc::from_lsp(&lsp_doc, &rpl.name)
    {
        sim.apply_setup(&setup_doc, None);
        sim.reset(stage);
        applied_embedded_setup = true;
    }

    let input_hz = rpl.input_hz().clamp(1, 10_000);
    // Exact rational `300 / input_hz` tick accumulator so arbitrary input rates (100, 120, 240,
    // 300, 600 Hz, etc.) advance `FIXED_DT = 1/300 s` with zero long-term cadence drift.
    let substeps_per_input = ((300u32 + input_hz / 2) / input_hz).max(1) as usize;
    let effective_sample_hz = opts.sample_hz.clamp(5.0, 300.0);
    let sample_stride_steps = ((300.0 / effective_sample_hz).round() as usize).max(1);
    let max_input_frames = opts.max_input_frames.unwrap_or(5_000_000).min(5_000_000);

    let est_steps = ((u64::from(rpl.expanded_frame_count()).min(max_input_frames as u64) as u128
        * 300)
        / u128::from(input_hz))
    .min(usize::MAX as u128) as usize;
    let est_frames = est_steps / sample_stride_steps + 2;
    let mut frames = Vec::with_capacity(est_frames.min(100_000));
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;

    // Frame 0 initial pose
    let mut last_sampled_fp = push_replay_sample(
        &mut frames,
        &mut hash,
        &sim,
        CarInputs::default(),
        0.0,
        0,
    );

    let mut input_frames_simulated = 0usize;
    let mut physics_steps_simulated = 0usize;
    let mut shift_events = 0usize;
    let mut max_speed_kmh = 0.0f32;
    let mut distance_traveled_m = 0.0f32;
    let mut prev_pos = sim.state.cog_pos_phys;
    let mut tick_acc: u64 = 0;
    let hz_u64 = u64::from(input_hz);
    let mut last_car_in = CarInputs::default();
    let project_start = |dl: &DrivelineTrack| {
        let init_dist = dl.samples().first().map_or(0.0, |s| s.distance_m);
        dl.project_first_pass(start_pos_phys, init_dist)
    };
    let mut dl_proj: Option<DrivelineProjection> = opts
        .driveline
        .as_ref()
        .filter(|dl| !dl.is_empty())
        .map(project_start);

    // Stream-level latches for `RPL_FLAG_CALL_FOR_HELP` (`0x20`) and `RPL_FLAG_RESPAWN` (`0x40`)
    // tracked across the unpacked input stream rather than per RLE packet so splitting an RLE
    // run (e.g. `[4]` vs `[2, 2]` vs `[1, 1, 1, 1]`) produces bit-for-bit identical trajectories.
    // Retail decodes every expanded tick (`RBR!0x0049af10` / `0x0049a130` -> `0x0048d130`) and
    // gates CFH on linear speed <= `1.5 m/s` (`0x004e7730`); note that in retail playback mode 2,
    // `0x004e928c..0x004e9293` branches around those live-mode triggers, so native replay-mode
    // recovery timing beyond `0x004e7730` is separate from this RLE-invariant resimulator.
    let mut cfh_latched = false;
    let mut respawn_latched = false;
    let mut pending_reset_flags: u8 = 0;

    let max_gear = sim.config.drive.gear_ratios.len().saturating_sub(1);

    'packets: for pkt in &rpl.packets {
        let ctrl = pkt.decode_controls();
        let direct_gear_req = ctrl
            .direct_gear_select()
            .map(|g| usize::from(g).min(max_gear));
        for _rep in 0..pkt.repeat_count {
            if input_frames_simulated >= max_input_frames {
                break 'packets;
            }
            // Observe any H-shifter release / move off Reverse on this input sample BEFORE
            // sequential shift requests run so releasing a held Reverse gate on the same sample as
            // a fresh `SHIFT_DOWN` Reverse request charges its own lockout wear instead of being
            // suppressed by the previous sample's held-Reverse latch.
            sim.observe_direct_gear_release(direct_gear_req);
            // Dispatch sequential shift flags on EVERY expanded input tick rather than gating
            // on `rep == 0`, matching retail `CReplayManager` (`RBR!0x0049af10` -> `0x0048d130` ->
            // `0x004e91f0` -> `0x00537f20` -> `0x00537a80`) and guaranteeing strict RLE split
            // invariance (`[2]` == `[1, 1]`). Route `RPL_FLAG_DIRECT_GEAR` through
            // `CarInputs::direct_gear` below so `step_powertrain` preserves the live held-gate
            // Reverse lockout debounce (`last_rejected_gear`) across unbroken holds instead of
            // re-charging gearbox wear every tick. Count `shift_events` only when a requested
            // target gear is actually admitted (`target_gear == req_gear`), so vetoed Reverse
            // requests (which drop target to Neutral) and redundant holds never inflate counts.
            if (ctrl.flags & (RPL_FLAG_SHIFT_UP | RPL_FLAG_SHIFT_DOWN)) != 0 {
                if (ctrl.flags & RPL_FLAG_SHIFT_UP) != 0 {
                    let prev_target = sim.state.target_gear;
                    sim.shift_up();
                    if sim.state.target_gear != prev_target {
                        shift_events += 1;
                    }
                }
                if (ctrl.flags & RPL_FLAG_SHIFT_DOWN) != 0 {
                    let prev_target = sim.state.target_gear;
                    let req_gear = prev_target.saturating_sub(1);
                    sim.shift_down();
                    if prev_target > 0 && sim.state.target_gear == req_gear {
                        shift_events += 1;
                    }
                }
            }

            // `RPL_FLAG_RESPAWN` (`0x40` -> car flag `0x20`): direct car reset virtual
            // (`RBR!0x0048d214..0x0048d218`), distinct from guarded CFH recovery.
            let respawn_flag = (ctrl.flags & RPL_FLAG_RESPAWN) != 0;
            if !respawn_flag {
                respawn_latched = false;
            } else if !respawn_latched {
                respawn_latched = true;
                cfh_latched = false;
                pending_reset_flags = (pending_reset_flags & !REPLAY_FLAG_RESET_ON_TRACK)
                    | REPLAY_FLAG_RESET_TO_START;
                sim.reset_to_pose(stage, start_pos_phys, start_fwd_phys, false);
                prev_pos = sim.state.cog_pos_phys;
                dl_proj = opts
                    .driveline
                    .as_ref()
                    .filter(|dl| !dl.is_empty())
                    .map(project_start);
            }

            // `RPL_FLAG_CALL_FOR_HELP` (`0x20` -> car flag `0x10`): guarded spline recovery
            // (`RBR!0x004e7730` / `0x004e6dd0` / `0x004e5530`). Retail rejects recovery whenever
            // linear speed exceeds `1.5 m/s` (`0x004e7767`, `0x0072dcdc`). Tracking `cfh_latched`
            // across the unpacked flag stream (independent of RLE packet boundaries) preserves
            // delayed recovery once speed drops <= `1.5 m/s` and fires at most once per held run.
            let cfh_flag = (ctrl.flags & RPL_FLAG_CALL_FOR_HELP) != 0;
            if !cfh_flag {
                cfh_latched = false;
            } else if !respawn_flag
                && !cfh_latched
                && sim.state.linear_vel_phys.length() <= RETAIL_CFH_MAX_SPEED_MPS
            {
                cfh_latched = true;
                pending_reset_flags |= REPLAY_FLAG_RESET_ON_TRACK;
                if let Some(dl) = opts.driveline.as_ref().filter(|dl| !dl.is_empty()) {
                    let proj = match dl_proj {
                        Some(prev) => dl.project_continuous(sim.state.cog_pos_phys, prev, 20.0, 30.0),
                        None => dl.project(sim.state.cog_pos_phys, None),
                    };
                    dl_proj = Some(proj);
                    let (rec_pos, rec_fwd) = dl
                        .sample_at_distance(proj.distance_m)
                        .unwrap_or((proj.nearest_point, proj.forward_tangent));
                    sim.reset_to_pose(stage, rec_pos, rec_fwd, false);
                    prev_pos = sim.state.cog_pos_phys;
                } else {
                    let cur_pos = Vec3::new(
                        sim.state.cog_pos_phys.x,
                        sim.state.cog_pos_phys.y,
                        start_pos_phys.z,
                    );
                    let cur_fwd = (sim.state.orientation_phys * Vec3::NEG_Y)
                        .truncate()
                        .extend(0.0)
                        .normalize_or(start_fwd_phys);
                    sim.reset_to_pose(stage, cur_pos, cur_fwd, false);
                    prev_pos = sim.state.cog_pos_phys;
                }
            }

            // Dispatch held `RPL_FLAG_DIRECT_GEAR` requests AND releases at the input cadence via
            // `apply_direct_gear_gate` (`held_gate = true`) before stepping physics so high-rate
            // replays (e.g. 600 Hz zero-substep ticks) never drop a direct-gear pulse or gate
            // release while preserving live held-Reverse lockout debounce across unbroken holds.
            if sim.apply_direct_gear_gate(direct_gear_req) {
                shift_events += 1;
            }

            let car_in = CarInputs {
                throttle: ctrl.throttle,
                brake: ctrl.brake,
                // Retail `.rpl` `byte[3]` polarity (`RBR!0x0048d139` / `0x004e926c`) is `-1 = left,
                // +1 = right`, whereas `CarInputs::steer` is `+1 = left, -1 = right`.
                steer: -ctrl.steer,
                handbrake: ctrl.handbrake,
                clutch: ctrl.clutch,
                auto_shift: false,
                direct_gear: direct_gear_req,
                ..CarInputs::default()
            };
            last_car_in = car_in;

            tick_acc = tick_acc.saturating_add(300);
            while tick_acc >= hz_u64 {
                tick_acc -= hz_u64;
                let pre_target = sim.state.target_gear;
                sim.step_fixed_once(stage, car_in);
                if let Some(req_gear) = direct_gear_req
                    && pre_target != req_gear
                    && sim.state.target_gear == req_gear
                {
                    shift_events += 1;
                }
                physics_steps_simulated += 1;
                let pos = sim.state.cog_pos_phys;
                let step_move = pos.distance(prev_pos);
                distance_traveled_m += step_move;
                prev_pos = pos;
                max_speed_kmh = max_speed_kmh.max(sim.state.speed_kmh);
                if physics_steps_simulated.is_multiple_of(sample_stride_steps) {
                    if let Some(dl) = opts.driveline.as_ref().filter(|dl| !dl.is_empty()) {
                        dl_proj = Some(match dl_proj {
                            Some(prev) => dl.project_continuous(pos, prev, 15.0, 25.0),
                            None => dl.project(pos, None),
                        });
                    }
                    let t_s = physics_steps_simulated as f32 * FIXED_DT;
                    let reset_flags = std::mem::take(&mut pending_reset_flags);
                    last_sampled_fp = push_replay_sample(
                        &mut frames,
                        &mut hash,
                        &sim,
                        car_in,
                        t_s,
                        reset_flags,
                    );
                }
            }

            input_frames_simulated += 1;
        }
    }

    let duration_s = physics_steps_simulated as f32 * FIXED_DT;
    let last_t = frames.last().map_or(0.0, |f| f.time_s);
    let final_fp = sim.state.fingerprint();
    if (duration_s - last_t).abs() > 1e-4
        || final_fp != last_sampled_fp
        || pending_reset_flags != 0
    {
        let reset_flags = std::mem::take(&mut pending_reset_flags);
        push_replay_sample(
            &mut frames,
            &mut hash,
            &sim,
            last_car_in,
            duration_s,
            reset_flags,
        );
    }

    let recording = ReplayRecording {
        header: ReplayHeader {
            stage_spec: opts.stage_spec.clone(),
            car_path: opts.car_path.clone(),
            physics_pack: opts.physics_pack.clone(),
            stage_time_s: duration_s,
            penalties_s: 0.0,
            sample_hz: 300.0 / sample_stride_steps as f32,
            stage_condition: opts.stage_condition.clone(),
            stage_wear: opts.stage_wear,
        },
        frames,
    };

    let summary = DeterministicRunSummary {
        input_frames_simulated,
        physics_steps_simulated,
        input_hz,
        substeps_per_input,
        duration_s,
        distance_traveled_m,
        max_speed_kmh,
        shift_events,
        applied_embedded_setup,
        final_gearbox_health: sim.state.gearbox_health,
        final_fingerprint: sim.state.fingerprint(),
        trajectory_hash_u64: hash,
    };

    DeterministicReplayResult { recording, summary }
}

/// Executes [`simulate_rpl_deterministically`] twice independently from scratch and verifies
/// 100% bit-for-bit identical final physics state, trajectory hash, and encoded replay bytes.
#[must_use]
pub fn verify_rpl_bitwise_determinism(
    rpl: &RplReplayFile,
    stage: &StageCollision,
    car_config: &CarPhysicsConfig,
    tyre: TyreCompound,
    start_pos_phys: Vec3,
    start_fwd_phys: Vec3,
    opts: &DeterministicReplayConfig,
) -> BitwiseDeterminismReport {
    let run_a = simulate_rpl_deterministically(
        rpl,
        stage,
        car_config,
        tyre.clone(),
        start_pos_phys,
        start_fwd_phys,
        opts,
    );
    let run_b = simulate_rpl_deterministically(
        rpl,
        stage,
        car_config,
        tyre,
        start_pos_phys,
        start_fwd_phys,
        opts,
    );

    let bitwise_identical = run_a.summary.final_fingerprint == run_b.summary.final_fingerprint
        && run_a.summary.trajectory_hash_u64 == run_b.summary.trajectory_hash_u64
        && run_a.summary.physics_steps_simulated == run_b.summary.physics_steps_simulated;
    let encoded_bytes_identical = run_a.recording.encode() == run_b.recording.encode();

    BitwiseDeterminismReport {
        bitwise_identical,
        encoded_bytes_identical,
        run_a: run_a.summary,
        run_b: run_b.summary,
        recording: run_a.recording,
    }
}

fn push_replay_sample(
    frames: &mut Vec<ReplayFrame>,
    hash: &mut u64,
    sim: &VehicleSim,
    inputs: CarInputs,
    time_s: f32,
    extra_flags: u8,
) -> VehicleStateFingerprint {
    let st = &sim.state;
    let surface_id = st
        .wheels
        .iter()
        .find(|w| w.grounded)
        .map_or(0, |w| w.surface_id);
    let wheel_grounded = std::array::from_fn(|i| st.wheels[i].grounded);
    let frame = ReplayFrame {
        time_s,
        car_origin_phys: st.car_origin_phys.to_array(),
        orientation_xyzw: st.orientation_phys.to_array(),
        speed_kmh: st.speed_kmh,
        engine_rpm: st.engine_rpm,
        gear_idx: st.gear_idx.min(255) as u8,
        surface_id,
        flags: ReplayFrame::pack_flags(wheel_grounded, true) | extra_flags,
        throttle: inputs.throttle,
        brake: inputs.brake,
        steer: inputs.steer,
        handbrake: inputs.handbrake,
        wheel_steer: std::array::from_fn(|i| st.wheels[i].steer_angle),
        wheel_spin: std::array::from_fn(|i| st.wheels[i].unwrapped_spin_angle),
        wheel_jounce: std::array::from_fn(|i| st.wheels[i].visual_jounce_z),
    };
    let fp = st.fingerprint();
    fold_fingerprint(hash, &fp);
    frames.push(frame);
    fp
}

fn fnv1a_u32(hash: &mut u64, val: u32) {
    for b in val.to_le_bytes() {
        *hash ^= u64::from(b);
        *hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
}

fn fold_fingerprint(hash: &mut u64, fp: &VehicleStateFingerprint) {
    for v in fp.cog_pos_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.car_origin_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.orientation_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.velocity_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.angular_vel_bits {
        fnv1a_u32(hash, v);
    }
    fnv1a_u32(hash, fp.engine_rpm_bits);
    fnv1a_u32(hash, fp.gear_idx);
    for v in fp.wheel_spin_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.wheel_omega_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.wheel_comp_bits {
        fnv1a_u32(hash, v);
    }
    for v in fp.wheel_comp_vel_bits {
        fnv1a_u32(hash, v);
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use rbr_formats::replay::{
        RPL_FLAG_SHIFT_DOWN, RPL_FLAG_SHIFT_UP, RplControlFrame, RplInputRecorder,
    };
    use rbr_formats::vfs::{RbrVfs, read_rbz_entry};
    use rbr_physics::{
        StageSurface, SurfaceDatabase, flat_test_stage_with_surfaces,
    };

    use super::*;

    fn game_root() -> Option<PathBuf> {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        root.is_dir().then_some(root)
    }

    #[test]
    fn recorded_rpl_input_stream_resimulates_bitwise_identically_on_flat_stage() {
        let Some(root) = game_root() else {
            return;
        };
        let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
        let (pack_name, pack_src) = match rbr_physics::resolve_physics_for_car(
            &root,
            None,
            Some("Citroen C3 WRC 2017"),
        ) {
            Ok(pair) => pair,
            Err(_) => {
                let packs = rbr_physics::list_physics_packs(&root);
                let first = packs.first().expect("at least one physics pack");
                (first.name.clone(), first.source.clone())
            }
        };
        let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load surfaces");
        let cfg = CarPhysicsConfig::load(&vfs, &pack_name, &pack_src, StageSurface::Tarmac)
            .expect("load car physics config");
        let stage = flat_test_stage_with_surfaces(37, surfaces.clone());
        let tyre = surfaces.tyre_for_surface(StageSurface::Tarmac);

        // Build a synthetic 5.0 s rally launch + slalom + upshifts + brake + downshift `.rpl`.
        let mut rec = RplInputRecorder::new();
        for step in 0..1500 {
            let t = step as f32 * FIXED_DT;
            let mut ctrl = RplControlFrame {
                throttle: if t < 4.2 { 1.0 } else { 0.0 },
                brake: if t >= 4.2 { 0.75 } else { 0.0 },
                steer: if (1.5..3.2).contains(&t) {
                    ((t - 1.5) * 3.0).sin() * 0.12
                } else {
                    0.0
                },
                handbrake: if t >= 4.6 { 0.6 } else { 0.0 },
                clutch: 0.0,
                ..RplControlFrame::default()
            };
            if step == 0 || step == 540 || step == 960 {
                ctrl.flags = RPL_FLAG_SHIFT_UP;
            } else if step == 1350 {
                ctrl.flags = RPL_FLAG_SHIFT_DOWN;
            }
            rec.push_frame(ctrl, [0.0, -(t * 15.0), 0.5]);
        }

        let rpl = rec.finish("BitwiseFlat", 10, 0, 0, 0, 300, None);
        let encoded = rpl.encode_v8();
        let parsed = RplReplayFile::parse(&encoded).expect("parse v8 rpl");

        let report = verify_rpl_bitwise_determinism(
            &parsed,
            &stage,
            &cfg,
            tyre,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
            &DeterministicReplayConfig::new("flat", "default", &pack_name),
        );
        eprintln!(
            "  [P3P5 flat.rpl ({pack_name})]: {} steps ({:.1}s) | dist={:.1}m | vmax={:.1} km/h | shifts={} | hash=0x{:016x} | bitwise_eq={}",
            report.run_a.physics_steps_simulated,
            report.run_a.duration_s,
            report.run_a.distance_traveled_m,
            report.run_a.max_speed_kmh,
            report.run_a.shift_events,
            report.run_a.trajectory_hash_u64,
            report.bitwise_identical,
        );
        assert!(
            report.bitwise_identical,
            "repeated fixed-timestep runs must be bit-identical"
        );
        assert!(
            report.encoded_bytes_identical,
            "encoded replay bytes must match identically"
        );
        assert_eq!(report.run_a.input_frames_simulated, 1500);
        assert_eq!(report.run_a.physics_steps_simulated, 1500);
        assert_eq!(report.run_a.shift_events, 4);
        assert!(
            report.run_a.distance_traveled_m > 50.0,
            "car should accelerate across stage, moved {:.2}m",
            report.run_a.distance_traveled_m
        );
        assert!(
            report.run_a.max_speed_kmh > 70.0,
            "expected >70 km/h peak speed, got {:.1}",
            report.run_a.max_speed_kmh
        );
    }

    #[test]
    fn real_shipped_demo1_rpl_resimulates_deterministically_on_track_71() {
        let Some(root) = game_root() else {
            return;
        };
        let ghosts_rbz = root.join("ghosts.rbz");
        let rpl_bytes = read_rbz_entry(&ghosts_rbz, "Ghosts/demo1.rpl").expect("read demo1.rpl");
        let rpl = RplReplayFile::parse(&rpl_bytes).expect("parse demo1.rpl");
        assert_eq!(rpl.stage_id, 71);
        assert_eq!(rpl.input_hz(), 100);
        assert!(rpl.embedded_setup_lsp.is_some());

        let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
        let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load surfaces");
        let stage = StageCollision::load_stage(
            &root.join("Maps/track-71_M"),
            "dry",
            "new",
            surfaces.clone(),
        )
        .expect("load track-71_M collision");
        let stage_surface = stage.dominant_surface();
        // `Ghosts/demo1.rpl` is a vanilla RBR 1.02 `s_i2003` recording with an embedded vanilla
        // `CarSetup` (`SteeringRodLength = 0.344550`, vs NGP GDA WRC2003's `0.439700`), so select
        // the matching stock `Subaru Impreza 2003 (stock)` physics pack.
        let (pack_name, pack_src) = match rbr_physics::resolve_physics_for_car(
            &root,
            Some("Cars/SUBARU03/SUBARU03.sgc"),
            Some("Subaru Impreza 2003 (stock)"),
        ) {
                Ok(pair) => pair,
                Err(_) => {
                    let packs = rbr_physics::list_physics_packs(&root);
                    let first = packs.first().expect("at least one physics pack");
                    (first.name.clone(), first.source.clone())
                }
            };
        let cfg = CarPhysicsConfig::load(&vfs, &pack_name, &pack_src, stage_surface)
            .expect("load car physics config");
        let tyre = TyreCompound::default_for(stage_surface);

        // Resolve stage start pose from `Maps/track-71_M.lbs` driveline.
        let lbs_bytes =
            std::fs::read(root.join("Maps/track-71_M.lbs")).expect("read track-71_M.lbs");
        let lbs = rbr_formats::lbs::LbsFile::parse(&lbs_bytes).expect("parse lbs");
        let (start_pos, start_fwd) = if let (Some(p0), Some(p1)) = (
            lbs.driveline.first(),
            lbs.driveline.get(2).or_else(|| lbs.driveline.last()),
        ) {
            let pos = Vec3::from(p0.position);
            let fwd = (Vec3::from(p1.position) - pos).normalize_or(Vec3::NEG_Y);
            (pos, fwd)
        } else {
            (Vec3::ZERO, Vec3::NEG_Y)
        };

        // Simulate first 1500 input frames (15.0 s at 100 Hz = 4500 fixed 300 Hz physics steps)
        // twice from scratch and assert 100% bit-exact determinism!
        let mut opts = DeterministicReplayConfig::new(
            "Maps/track-71_M",
            "Cars/SUBARU03/SUBARU03.sgc",
            &pack_name,
        );
        opts.max_input_frames = Some(1500);

        let report = verify_rpl_bitwise_determinism(
            &rpl,
            &stage,
            &cfg,
            tyre,
            start_pos,
            start_fwd,
            &opts,
        );
        assert!(
            report.bitwise_identical,
            "demo1.rpl re-sim must be bit-identical"
        );
        assert!(
            report.encoded_bytes_identical,
            "demo1.rpl encoded output must be byte-identical"
        );
        assert!(
            report.run_a.applied_embedded_setup,
            "demo1.rpl embedded CarSetup should apply"
        );
        assert_eq!(report.run_a.input_frames_simulated, 1500);
        assert_eq!(report.run_a.physics_steps_simulated, 4500);
        assert!(
            report.run_a.shift_events >= 3,
            "demo1.rpl should trigger shift events in first 15s, got {}",
            report.run_a.shift_events
        );
        assert!(
            report.run_a.distance_traveled_m > 60.0,
            "demo1.rpl car should drive >60m on track-71_M, got {:.1}m",
            report.run_a.distance_traveled_m
        );
        // S6-CTR-1: Retail `demo1.rpl` bends LEFT during `t = 11..13 s` (`byte[3] < 0`), so
        // `CarInputs::steer` and front wheel steer angles must be positive (CCW/left)!
        let left_bend_frames: Vec<_> = report
            .recording
            .frames
            .iter()
            .filter(|f| (11.0..=13.0).contains(&f.time_s))
            .collect();
        assert!(!left_bend_frames.is_empty());
        let mean_steer: f32 =
            left_bend_frames.iter().map(|f| f.steer).sum::<f32>() / left_bend_frames.len() as f32;
        let mean_wheel_steer: f32 = left_bend_frames
            .iter()
            .map(|f| f.wheel_steer[0])
            .sum::<f32>()
            / left_bend_frames.len() as f32;
        assert!(
            mean_steer > 0.02 && mean_wheel_steer > 0.005,
            "demo1.rpl t=11..13s left bend must produce positive (left) CarInputs & wheel_steer (mean_steer={mean_steer:.4}, mean_wheel_steer={mean_wheel_steer:.4})"
        );
        eprintln!(
            "  [P3P5 demo1.rpl]: 1500x3={} steps ({:.1}s) | dist={:.1}m | vmax={:.1} km/h | shifts={} | setup={} | hash={:#018x} | bitwise_eq={}",
            report.run_a.physics_steps_simulated,
            report.run_a.duration_s,
            report.run_a.distance_traveled_m,
            report.run_a.max_speed_kmh,
            report.run_a.shift_events,
            report.run_a.applied_embedded_setup,
            report.run_a.trajectory_hash_u64,
            report.bitwise_identical,
        );
    }

    #[test]
    fn non_divisor_and_high_input_hz_replays_at_exact_300hz_cadence_and_preserves_flags() {
        let cfg_doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = rbr_physics::CarPhysicsConfig::from_documents(
            "RateTest".into(),
            StageSurface::Gravel,
            &cfg_doc,
            &cfg_doc,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage_with_surfaces(0, SurfaceDatabase::default());
        let tyre = TyreCompound::default_for(StageSurface::Gravel);

        for hz in [1u32, 29, 30, 100, 120, 240, 300, 600, 601, 10_000] {
            let mut rec = RplInputRecorder::new();
            for frame_i in 0..hz {
                let mut ctrl = RplControlFrame {
                    throttle: 0.4,
                    ..RplControlFrame::default()
                };
                // Place a one-shot shift flag on frame 0 (which emits 0 physics ticks at >=600 Hz!).
                if frame_i == 0 {
                    ctrl.flags = RPL_FLAG_SHIFT_UP;
                }
                rec.push_frame(ctrl, [0.0; 3]);
            }
            let rpl = RplReplayFile::parse(
                &rec.finish("RateTest", 1, 0, 0, 0, hz, None).encode_v8(),
            )
            .expect("parse v8 rpl");
            assert_eq!(rpl.input_hz(), hz, "round-tripped input_hz mismatch for {hz}");
            let res = simulate_rpl_deterministically(
                &rpl,
                &stage,
                &cfg,
                tyre.clone(),
                Vec3::ZERO,
                Vec3::NEG_Y,
                &DeterministicReplayConfig::new("flat", "car", "pack"),
            );
            assert_eq!(
                res.summary.physics_steps_simulated, 300,
                "1s at {hz} Hz must simulate exactly 300 physics steps"
            );
            assert!(
                (res.summary.duration_s - 1.0).abs() < 1e-4,
                "1s at {hz} Hz must have duration 1.0s, got {}",
                res.summary.duration_s
            );
            assert_eq!(
                res.summary.shift_events, 1,
                "one-shot shift flag on frame 0 at {hz} Hz must not be dropped"
            );
        }

        // Trailing zero-tick respawn at 600 Hz must be captured in both recording bytes and trajectory hash.
        let run_tail = |tail_flags: u8| {
            let mut rec = RplInputRecorder::new();
            for _ in 0..120 {
                rec.push_frame(
                    RplControlFrame {
                        throttle: 1.0,
                        ..RplControlFrame::default()
                    },
                    [0.0; 3],
                );
            }
            rec.push_frame(
                RplControlFrame {
                    flags: tail_flags,
                    ..RplControlFrame::default()
                },
                [0.0; 3],
            );
            let rpl = RplReplayFile::parse(&rec.finish("Tail", 1, 0, 0, 0, 600, None).encode_v8())
                .unwrap();
            let mut opts = DeterministicReplayConfig::new("flat", "car", "pack");
            opts.sample_hz = 300.0;
            simulate_rpl_deterministically(
                &rpl,
                &stage,
                &cfg,
                tyre.clone(),
                Vec3::ZERO,
                Vec3::NEG_Y,
                &opts,
            )
        };
        let no_respawn = run_tail(0);
        let with_respawn = run_tail(RPL_FLAG_RESPAWN);
        assert_eq!(with_respawn.summary.physics_steps_simulated, 60);
        assert_ne!(no_respawn.summary.final_fingerprint, with_respawn.summary.final_fingerprint);
        assert_ne!(
            no_respawn.summary.trajectory_hash_u64,
            with_respawn.summary.trajectory_hash_u64
        );
        assert_ne!(no_respawn.recording.encode(), with_respawn.recording.encode());
    }

    #[test]
    fn simulate_rpl_applies_road_wetness_and_ambient_temp_offset() {
        let cfg_doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "WetParity".into(),
            StageSurface::Tarmac,
            &cfg_doc,
            &cfg_doc,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage_with_surfaces(0, SurfaceDatabase::default());
        let tyre = TyreCompound::default_for(StageSurface::Tarmac);

        let mut rec = RplInputRecorder::new();
        for i in 0..300 {
            let steer = if i >= 120 { 0.45 } else { 0.0 };
            rec.push_frame(
                RplControlFrame {
                    throttle: 1.0,
                    steer,
                    ..RplControlFrame::default()
                },
                [0.0; 3],
            );
        }
        let rpl = RplReplayFile::parse(&rec.finish("WetParity", 1, 0, 0, 0, 300, None).encode_v8())
            .expect("parse v8 rpl");

        let dry_opts = DeterministicReplayConfig::new("flat", "car", "pack");
        let mut wet_opts = DeterministicReplayConfig::new("flat", "car", "pack");
        wet_opts.road_wetness = 0.95;
        wet_opts.ambient_temp_offset_k = -5.0;

        let dry_res = simulate_rpl_deterministically(
            &rpl,
            &stage,
            &cfg,
            tyre.clone(),
            Vec3::ZERO,
            Vec3::NEG_Y,
            &dry_opts,
        );
        let wet_res = simulate_rpl_deterministically(
            &rpl,
            &stage,
            &cfg,
            tyre.clone(),
            Vec3::ZERO,
            Vec3::NEG_Y,
            &wet_opts,
        );
        assert_ne!(
            dry_res.summary.trajectory_hash_u64, wet_res.summary.trajectory_hash_u64,
            "wet road_wetness=0.95 must diverge from dry road_wetness=0.0"
        );
        assert_ne!(
            dry_res.summary.final_fingerprint, wet_res.summary.final_fingerprint,
            "wet simulation final vehicle state must reflect wet grip/cooling"
        );

        // Verify bit-exact parity against a direct VehicleSim configured with set_weather_conditions.
        let mut direct_sim = VehicleSim::new(cfg, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
        direct_sim.set_weather_conditions(0.95, -5.0);
        for pkt in &rpl.packets {
            let ctrl = pkt.decode_controls();
            for _ in 0..pkt.repeat_count {
                let inp = CarInputs {
                    throttle: ctrl.throttle,
                    brake: ctrl.brake,
                    steer: -ctrl.steer,
                    handbrake: ctrl.handbrake,
                    clutch: ctrl.clutch,
                    auto_shift: false,
                    manual_clutch: false,
                    direct_gear: None,
                    ignition_starter: false,
                };
                direct_sim.step_fixed_once(&stage, inp);
            }
        }
        assert_eq!(
            direct_sim.state.fingerprint(),
            wet_res.summary.final_fingerprint,
            "deterministic .rpl resimulation with weather conditions must match direct VehicleSim bit-for-bit"
        );
    }

    #[test]
    fn damaged_rpl_hgmd_snapshot_reduces_performance_and_remains_bitwise_deterministic() {
        let cfg_doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "DamageParity".into(),
            StageSurface::Tarmac,
            &cfg_doc,
            &cfg_doc,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage_with_surfaces(0, SurfaceDatabase::default());
        let tyre = TyreCompound::default_for(StageSurface::Tarmac);

        let mut rec = RplInputRecorder::new();
        for step in 0..900 {
            rec.push_frame(
                RplControlFrame {
                    throttle: 1.0,
                    flags: if step == 0 { RPL_FLAG_SHIFT_UP } else { 0 },
                    ..RplControlFrame::default()
                },
                [0.0; 3],
            );
        }
        let pristine_rpl = rec.finish("PristineDmgTest", 41, 0, 0, 0, 300, None);
        let mut damaged_rpl = pristine_rpl.clone();
        let mut dmg = VehicleDamageState {
            cylinder_damage: [0.90, 0.90, 0.0, 0.0], // 2 dead cylinders (-50% power)
            clutch_health: 0.50,
            ..VehicleDamageState::default()
        };
        dmg.hub_damage[0] = 0.45;
        damaged_rpl.damage_snapshot = Some(dmg.to_rpl_damage_snapshot());

        // Round-trip damaged_rpl through binary v8 encoding before simulating.
        let parsed_damaged =
            RplReplayFile::parse(&damaged_rpl.encode_v8()).expect("parse damaged v8 rpl");

        let opts = DeterministicReplayConfig::new("flat", "car", "pack");
        let pristine_res = simulate_rpl_deterministically(
            &pristine_rpl,
            &stage,
            &cfg,
            tyre.clone(),
            Vec3::ZERO,
            Vec3::NEG_Y,
            &opts,
        );
        let damaged_det = verify_rpl_bitwise_determinism(
            &parsed_damaged,
            &stage,
            &cfg,
            tyre,
            Vec3::ZERO,
            Vec3::NEG_Y,
            &opts,
        );
        assert!(
            damaged_det.bitwise_identical && damaged_det.encoded_bytes_identical,
            "damaged .rpl resimulation must be bitwise deterministic across repeated runs"
        );
        assert!(
            damaged_det.run_a.max_speed_kmh + 5.0 < pristine_res.summary.max_speed_kmh,
            "damaged car (max {:.1} km/h) must be strictly slower than pristine (max {:.1} km/h)",
            damaged_det.run_a.max_speed_kmh,
            pristine_res.summary.max_speed_kmh
        );
        assert_ne!(
            damaged_det.run_a.trajectory_hash_u64,
            pristine_res.summary.trajectory_hash_u64
        );
    }
}
