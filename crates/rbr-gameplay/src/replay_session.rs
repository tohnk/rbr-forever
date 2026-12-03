//! Live replay recording (30 Hz), smooth replay playback, and ghost car pose sampling.

use glam::{Mat4, Quat, Vec3};
use rbr_formats::replay::{
    REPLAY_FLAG_RESET_ON_TRACK, REPLAY_FLAG_RESET_TO_START, ReplayFrame, ReplayHeader,
    ReplayRecording,
};
use rbr_physics::{CarInputs, VehicleState, body_to_render_mat4};

const DEFAULT_SAMPLE_HZ: f32 = 30.0;

/// Captures compact vehicle pose & telemetry frames while a stage run is active.
#[derive(Debug, Clone)]
pub struct ReplayRecorder {
    header: ReplayHeader,
    frames: Vec<ReplayFrame>,
    accum_s: f32,
    sample_interval_s: f32,
    pending_reset_flags: u8,
}

impl ReplayRecorder {
    #[must_use]
    pub fn new(stage_spec: String, car_path: String, physics_pack: String) -> Self {
        Self {
            header: ReplayHeader {
                stage_spec,
                car_path,
                physics_pack,
                stage_time_s: 0.0,
                penalties_s: 0.0,
                sample_hz: DEFAULT_SAMPLE_HZ,
            },
            frames: Vec::with_capacity(1800),
            accum_s: 0.0,
            sample_interval_s: 1.0 / DEFAULT_SAMPLE_HZ,
            pending_reset_flags: 0,
        }
    }

    pub fn reset(&mut self) {
        self.frames.clear();
        self.accum_s = 0.0;
        self.pending_reset_flags = 0;
        self.header.stage_time_s = 0.0;
        self.header.penalties_s = 0.0;
    }

    /// Flags the next recorded frame as an on-track pose recovery (e.g. Call for Help or
    /// spectator recovery) so replay playback snaps cleanly while preserving the active lap/arc.
    pub fn mark_reset_on_track(&mut self) {
        self.pending_reset_flags |= REPLAY_FLAG_RESET_ON_TRACK;
    }

    /// Flags the next recorded frame as a respawn back to stage Start so replay playback snaps
    /// cleanly and re-anchors TV cameras on Start / Lap 1.
    pub fn mark_reset_to_start(&mut self) {
        self.pending_reset_flags =
            (self.pending_reset_flags & !REPLAY_FLAG_RESET_ON_TRACK) | REPLAY_FLAG_RESET_TO_START;
    }

    /// Samples a frame whenever `sample_interval_s` elapses (or immediately for frame 0).
    /// Wheel spin is read directly from `WheelState::unwrapped_spin_angle` (integrated at 300 Hz
    /// physics substep cadence), preserving exact rotation even under heavy braking or wheelspin.
    pub fn record_step(
        &mut self,
        race_time_s: f32,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        dt: f32,
    ) {
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        if self.frames.is_empty() {
            self.accum_s = 0.0;
            self.push_frame(race_time_s, vehicle, inputs);
            return;
        }
        self.accum_s += dt;
        if self.accum_s + 1e-6 < self.sample_interval_s {
            return;
        }
        // Retain fractional remainder so non-divisor render rates (e.g. 50 Hz = 0.02 s) sustain
        // accurate 30 Hz average cadence instead of collapsing to 25 Hz.
        let remainder = self.accum_s - self.sample_interval_s;
        self.accum_s = if remainder <= 0.0 {
            0.0
        } else {
            remainder.rem_euclid(self.sample_interval_s)
        };
        self.push_frame(race_time_s, vehicle, inputs);
    }

    /// Captures a terminal finish-crossing frame, bypassing the steady-state cadence gate so
    /// saved replays and ghosts always include the exact finish crossing timestamp and pose.
    pub fn record_final_step(
        &mut self,
        race_time_s: f32,
        vehicle: &VehicleState,
        inputs: &CarInputs,
    ) {
        if let Some(last) = self.frames.last()
            && (race_time_s - last.time_s).abs() <= 1e-5
            && last.car_origin_phys == vehicle.car_origin_phys.to_array()
        {
            return;
        }
        self.accum_s = 0.0;
        self.push_frame(race_time_s, vehicle, inputs);
    }

    fn push_frame(&mut self, race_time_s: f32, vehicle: &VehicleState, inputs: &CarInputs) {
        let surface_id = vehicle
            .wheels
            .iter()
            .find(|w| w.grounded)
            .map_or(0, |w| w.surface_id);
        let wheel_grounded = std::array::from_fn(|i| vehicle.wheels[i].grounded);
        let reset_flags = self.pending_reset_flags;
        self.pending_reset_flags = 0;
        self.frames.push(ReplayFrame {
            time_s: race_time_s,
            car_origin_phys: vehicle.car_origin_phys.to_array(),
            orientation_xyzw: vehicle.orientation_phys.to_array(),
            speed_kmh: vehicle.speed_kmh,
            engine_rpm: vehicle.engine_rpm,
            gear_idx: vehicle.gear_idx.min(255) as u8,
            surface_id,
            flags: ReplayFrame::pack_flags(wheel_grounded, true) | reset_flags,
            throttle: inputs.throttle,
            brake: inputs.brake,
            steer: inputs.steer,
            handbrake: inputs.handbrake,
            wheel_steer: std::array::from_fn(|i| vehicle.wheels[i].steer_angle),
            wheel_spin: std::array::from_fn(|i| vehicle.wheels[i].unwrapped_spin_angle),
            wheel_jounce: std::array::from_fn(|i| vehicle.wheels[i].visual_jounce_z),
        });
    }

    /// Produces a finalized [`ReplayRecording`] snapshot with the given total stage time & penalties.
    #[must_use]
    pub fn finish(&self, stage_time_s: f32, penalties_s: f32) -> ReplayRecording {
        let mut header = self.header.clone();
        header.stage_time_s = stage_time_s;
        header.penalties_s = penalties_s;
        ReplayRecording {
            header,
            frames: self.frames.clone(),
        }
    }

    #[must_use]
    pub fn frame_count(&self) -> usize {
        self.frames.len()
    }
}

/// Interpolated render pose & telemetry sampled from a [`ReplayRecording`].
#[derive(Debug, Clone, Copy)]
pub struct ReplayPose {
    pub frame: ReplayFrame,
    /// Continuous cumulative unwrapped wheel spin trajectory matching `ReplayRecording::sample_at`
    /// across all recorded intervals.
    pub unwrapped_wheel_spin: [f32; 4],
    /// Monotonic unsigned cumulative wheel angular travel (`∫ |dθ|`, radians) across all recorded
    /// intervals so replay tyre audio preserves full tread travel even across skipped reversals.
    pub cumulative_wheel_travel_rad: [f32; 4],
    pub body_render_mat: Mat4,
    pub render_cog_pos: Vec3,
    pub render_forward: Vec3,
    /// True on the exact step where looping playback wrapped from end back to `0.0`.
    pub wrapped: bool,
}

impl ReplayPose {
    #[must_use]
    pub fn from_frame(frame: ReplayFrame) -> Self {
        let raw_origin = Vec3::from(frame.car_origin_phys);
        let origin_phys = if raw_origin.is_finite() {
            raw_origin
        } else {
            Vec3::ZERO
        };
        let raw_q = Quat::from_array(frame.orientation_xyzw);
        let rot_phys = if raw_q.is_finite() && raw_q.length_squared() > 1e-12 {
            raw_q.normalize()
        } else {
            Quat::IDENTITY
        };
        let body_render_mat = body_to_render_mat4(origin_phys, rot_phys);
        let render_cog_pos = rbr_physics::phys_to_render(origin_phys + rot_phys * Vec3::new(0.0, 0.0, 0.45));
        let render_forward =
            rbr_physics::phys_to_render(rot_phys * Vec3::NEG_Y).normalize_or(Vec3::NEG_Z);
        Self {
            unwrapped_wheel_spin: frame
                .wheel_spin
                .map(|v| if v.is_finite() { v } else { 0.0 }),
            cumulative_wheel_travel_rad: [0.0; 4],
            frame,
            body_render_mat,
            render_cog_pos,
            render_forward,
            wrapped: false,
        }
    }
}

/// Interactive replay/ghost playback cursor.
#[derive(Debug, Clone)]
pub struct ReplayPlayer {
    pub recording: ReplayRecording,
    cumulative_wheel_spins: Vec<[f32; 4]>,
    cumulative_wheel_travel_rad: Vec<[f32; 4]>,
    pub time_s: f32,
    pub speed_scale: f32,
    pub paused: bool,
    pub looping: bool,
}

impl ReplayPlayer {
    #[must_use]
    pub fn new(recording: ReplayRecording, looping: bool) -> Self {
        let cumulative_wheel_spins = recording.cumulative_wheel_spins();
        let cumulative_wheel_travel_rad = recording.cumulative_wheel_travel_rad();
        Self {
            recording,
            cumulative_wheel_spins,
            cumulative_wheel_travel_rad,
            time_s: 0.0,
            speed_scale: 1.0,
            paused: false,
            looping,
        }
    }

    #[must_use]
    pub fn duration_s(&self) -> f32 {
        self.recording.duration_s()
    }

    pub fn advance(&mut self, dt: f32) -> Option<ReplayPose> {
        let mut wrapped = false;
        if !self.paused {
            let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
            let scale = if self.speed_scale.is_finite() {
                self.speed_scale
            } else {
                0.0
            };
            if !self.time_s.is_finite() {
                self.time_s = 0.0;
            }
            self.time_s += dt * scale;
            let dur = self.duration_s();
            if dur > 0.0 && self.time_s > dur {
                if self.looping {
                    self.time_s = 0.0;
                    wrapped = true;
                } else {
                    self.time_s = dur;
                }
            } else if self.time_s < 0.0 {
                if self.looping && dur > 0.0 {
                    self.time_s = dur;
                    wrapped = true;
                } else {
                    self.time_s = 0.0;
                }
            }
        }
        let mut pose = self.sample_at(self.time_s)?;
        pose.wrapped = wrapped;
        Some(pose)
    }

    #[must_use]
    pub fn sample_at(&self, t_s: f32) -> Option<ReplayPose> {
        let frame = self.recording.sample_at(t_s)?;
        let mut pose = ReplayPose::from_frame(frame);
        pose.unwrapped_wheel_spin = self
            .recording
            .sample_cumulative_wheel_spin(&self.cumulative_wheel_spins, t_s);
        pose.cumulative_wheel_travel_rad = self
            .recording
            .sample_cumulative_wheel_spin(&self.cumulative_wheel_travel_rad, t_s);
        Some(pose)
    }
}
