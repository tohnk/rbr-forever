//! Live replay recording (30 Hz), smooth replay playback, and ghost car pose sampling.

use glam::{Mat4, Quat, Vec3};
use rbr_formats::dls::DlsStageMarkers;
use rbr_formats::replay::{
    REPLAY_FLAG_RESET_ON_TRACK, REPLAY_FLAG_RESET_TO_START, ReplayFrame, ReplayHeader,
    ReplayRecording, StageWear,
};
use rbr_physics::{CarInputs, VehicleState, body_to_render_mat4};

use crate::driveline::DrivelineTrack;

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
                stage_condition: None,
                stage_wear: None,
            },
            frames: Vec::with_capacity(1800),
            accum_s: 0.0,
            sample_interval_s: 1.0 / DEFAULT_SAMPLE_HZ,
            pending_reset_flags: 0,
        }
    }

    /// Records the stage surface condition (`"dry"`/`"damp"`/`"wet"`) and wear variant
    /// (`New`/`Normal`/`Worn`) persisted in the `.rbrrpl` `RBRX` trailer. Preserved across [`Self::reset`].
    pub fn set_stage_environment(&mut self, condition: impl Into<String>, wear: StageWear) {
        let cond = condition.into();
        let trimmed = cond.trim();
        self.header.stage_condition = (!trimmed.is_empty()).then(|| trimmed.to_string());
        self.header.stage_wear = Some(wear);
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

    /// Truncates recorded frames strictly newer than `max_time_s` (plus tolerance) and marks the
    /// next sample as a track reset so Quick Rewind / Checkpoint Recall keeps explicit CLI
    /// `--record-replay` timelines strictly time-monotonic.
    pub fn truncate_to_time(&mut self, max_time_s: f32) {
        let limit = if max_time_s.is_finite() {
            max_time_s + 1e-4
        } else {
            0.0
        };
        while let Some(last) = self.frames.last() {
            if last.time_s > limit {
                self.frames.pop();
            } else {
                break;
            }
        }
        self.accum_s = 0.0;
        self.mark_reset_on_track();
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

    /// Samples the interpolated replay pose at playback timestamp `t_s` (`RBR!0x00493650` /
    /// `0x004939f0` / `0x00492460` shortest-arc SLERP).
    ///
    /// Provenance: rbr_sse_non4gb:0x00493650, rbr_sse_non4gb:0x004939f0, rbr_sse_non4gb:0x00492460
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

/// Classification of a detected replay pose discontinuity for Replay Theater timeline ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplayResetKind {
    /// Explicit respawn back to stage Start (`REPLAY_FLAG_RESET_TO_START`, `0x40`).
    StartRespawn,
    /// On-track recovery (`REPLAY_FLAG_RESET_ON_TRACK`, `0x80`) or unflagged `>25 m` teleport.
    OnTrackRecovery,
}

/// Precomputed stage split and pose-reset timeline annotations for the Replay Theater scrub bar.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ReplayTimelineSummary {
    pub duration_s: f32,
    pub split1_frac: Option<f32>,
    pub split2_frac: Option<f32>,
    pub split1_time_s: Option<f32>,
    pub split2_time_s: Option<f32>,
    /// Deduplicated (`>= 0.15 s` apart, capped at 32) `(normalized_time_01, kind)` markers.
    pub reset_markers: Vec<(f32, ReplayResetKind)>,
}

const RESET_MARKER_MIN_GAP_S: f32 = 0.15;
const MAX_RESET_MARKERS: usize = 32;

/// Scans a [`ReplayRecording`] once in `O(N)` to locate Split 1 / Split 2 crossing fractions and
/// pose-reset / recovery discontinuity ticks for the Replay Theater scrub bar.
#[must_use]
pub fn analyze_replay_timeline(
    recording: &ReplayRecording,
    driveline: &DrivelineTrack,
    markers: Option<&DlsStageMarkers>,
) -> ReplayTimelineSummary {
    let frames = &recording.frames;
    let raw_dur = recording.duration_s();
    let duration_s = if raw_dur.is_finite() && raw_dur > 0.0 {
        raw_dur
    } else {
        0.0
    };
    let mut summary = ReplayTimelineSummary {
        duration_s,
        ..ReplayTimelineSummary::default()
    };
    if frames.len() < 2 {
        return summary;
    }

    let can_project_splits =
        driveline.samples().len() >= 2 && duration_s > 1e-4 && markers.is_some();
    let init_dist = driveline.samples().first().map_or(0.0, |s| s.distance_m);
    let start_pos = Vec3::from(frames[0].car_origin_phys);
    let mut prev_pos = start_pos;
    let mut prev_t = if frames[0].time_s.is_finite() {
        frames[0].time_s.max(0.0)
    } else {
        0.0
    };
    let mut prev_proj = if can_project_splits {
        Some(driveline.project_first_pass(start_pos, init_dist))
    } else {
        None
    };
    let mut last_reset_t: Option<f32> = None;

    for curr in &frames[1..] {
        let curr_pos = Vec3::from(curr.car_origin_phys);
        let curr_t = if curr.time_s.is_finite() {
            curr.time_s.max(0.0)
        } else {
            prev_t
        };
        let span = (curr_t - prev_t).max(0.0);
        let jump_m = if prev_pos.is_finite() && curr_pos.is_finite() {
            (curr_pos - prev_pos).length()
        } else {
            0.0
        };

        let reset_kind = if curr.is_reset_to_start() {
            Some(ReplayResetKind::StartRespawn)
        } else if curr.is_reset_on_track() || (jump_m > 25.0 && jump_m > span * 120.0) {
            Some(ReplayResetKind::OnTrackRecovery)
        } else {
            None
        };
        if let Some(kind) = reset_kind
            && summary.reset_markers.len() < MAX_RESET_MARKERS
            && last_reset_t.is_none_or(|prev_rt| (curr_t - prev_rt).abs() >= RESET_MARKER_MIN_GAP_S)
        {
            let frac = if duration_s > 1e-4 {
                (curr_t / duration_s).clamp(0.0, 1.0)
            } else {
                0.0
            };
            summary.reset_markers.push((frac, kind));
            last_reset_t = Some(curr_t);
        }

        if let (Some(p_proj), Some(m)) = (prev_proj, markers) {
            let (next_proj, reanchored) = driveline.step_replay_frame_projection(
                curr, p_proj, prev_pos, start_pos, init_dist,
            );
            if !reanchored {
                let d0 = p_proj.distance_m;
                let d1 = next_proj.distance_m;
                let delta_d = d1 - d0;
                if delta_d > 1e-4 {
                    if let Some(s1_m) = m.split1_m
                        && d0 < s1_m
                        && d1 >= s1_m
                    {
                        let alpha = ((s1_m - d0) / delta_d).clamp(0.0, 1.0);
                        let cross_t = (prev_t + alpha * (curr_t - prev_t)).clamp(0.0, duration_s);
                        summary.split1_time_s = Some(cross_t);
                        summary.split1_frac = Some((cross_t / duration_s).clamp(0.0, 1.0));
                    }
                    if let Some(s2_m) = m.split2_m
                        && d0 < s2_m
                        && d1 >= s2_m
                    {
                        let alpha = ((s2_m - d0) / delta_d).clamp(0.0, 1.0);
                        let cross_t = (prev_t + alpha * (curr_t - prev_t)).clamp(0.0, duration_s);
                        summary.split2_time_s = Some(cross_t);
                        summary.split2_frac = Some((cross_t / duration_s).clamp(0.0, 1.0));
                    }
                }
            }
            prev_proj = Some(next_proj);
        }

        prev_pos = curr_pos;
        prev_t = curr_t;
    }

    summary
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driveline::DrivelineSample;

    fn make_frame(time_s: f32, y_m: f32, flags: u8) -> ReplayFrame {
        ReplayFrame {
            time_s,
            car_origin_phys: [0.0, y_m, 0.0],
            orientation_xyzw: Quat::IDENTITY.to_array(),
            speed_kmh: 72.0,
            engine_rpm: 4500.0,
            gear_idx: 3,
            surface_id: 0,
            flags,
            throttle: 1.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        }
    }

    fn straight_driveline(length_m: f32, step_m: f32) -> DrivelineTrack {
        let mut samples = Vec::new();
        let mut d = 0.0;
        while d <= length_m + 1e-3 {
            samples.push(DrivelineSample {
                position: Vec3::new(0.0, d, 0.0),
                tangent: Vec3::Y,
                distance_m: d,
            });
            d += step_m;
        }
        DrivelineTrack::from_samples(samples)
    }

    #[test]
    fn p6_replay_timeline_summary_splits_and_pose_resets() {
        let driveline = straight_driveline(500.0, 10.0);
        let markers = DlsStageMarkers {
            start_m: 0.0,
            split1_m: Some(100.0),
            split2_m: Some(250.0),
            finish_m: 400.0,
            stop_control_m: Some(450.0),
        };

        // 0..=10s at 20 m/s with:
        // - 0.5 s: unflagged >25 m teleport (10 -> 45 m in 0.1 s)
        // - 1.5 s + 1.55 s: burst of REPLAY_FLAG_RESET_ON_TRACK (second deduplicated < 0.15 s)
        // - 3.0 s: REPLAY_FLAG_RESET_TO_START back to 0 m (pre-reset split1 overwritten later)
        // - linear cruise 0..300 m across t = 3.0..10.0 s (split1 at 100 m, split2 at 250 m).
        let mut frames = vec![
            make_frame(0.0, 0.0, 0),
            make_frame(0.4, 8.0, 0),
            make_frame(0.5, 45.0, 0),  // unflagged teleport (+37 m in 0.1 s > 12 m)
            make_frame(0.75, 68.0, 0), // 23 m in 0.25 s (normal driving)
            make_frame(1.0, 90.0, 0),
            make_frame(1.25, 110.0, 0), // early split1 crossing before start respawn
            make_frame(1.5, 115.0, REPLAY_FLAG_RESET_ON_TRACK),
            make_frame(1.55, 116.0, REPLAY_FLAG_RESET_ON_TRACK), // deduplicated (<0.15 s)
            make_frame(3.0, 0.0, REPLAY_FLAG_RESET_TO_START),
        ];
        // t = 3.5..=10.0 s: y = (t - 3.0) * 50.0 m (50 m/s; wait: 25 m per 0.5 s stays <= 25 m!)
        for step in 1..=14 {
            let t = 3.0 + step as f32 * 0.5;
            let y = step as f32 * 20.0; // 40 m/s, 20 m per 0.5 s step (< 25 m threshold)
            frames.push(make_frame(t, y, 0));
        }
        let rec = ReplayRecording {
            header: ReplayHeader {
                stage_spec: "test".to_string(),
                car_path: "test".to_string(),
                physics_pack: "test".to_string(),
                stage_time_s: 10.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
                stage_condition: None,
                stage_wear: None,
            },
            frames,
        };

        let summary = analyze_replay_timeline(&rec, &driveline, Some(&markers));
        assert!((summary.duration_s - 10.0).abs() < 1e-4);

        // Post-respawn split crossings: y=100 at t=5.5s (frac 0.55), y=250 at t=9.25s (frac 0.925).
        let s1_t = summary.split1_time_s.expect("split1 time");
        let s2_t = summary.split2_time_s.expect("split2 time");
        assert!((s1_t - 5.5).abs() < 0.05, "expected split1 ~5.5s, got {s1_t}");
        assert!((s2_t - 9.25).abs() < 0.05, "expected split2 ~9.25s, got {s2_t}");
        assert!((summary.split1_frac.unwrap() - 0.55).abs() < 0.01);
        assert!((summary.split2_frac.unwrap() - 0.925).abs() < 0.01);

        // Exactly 3 deduplicated reset markers: 0.5s teleport, 1.5s CFH, 3.0s start respawn.
        assert_eq!(summary.reset_markers.len(), 3, "{:?}", summary.reset_markers);
        assert_eq!(summary.reset_markers[0].1, ReplayResetKind::OnTrackRecovery);
        assert!((summary.reset_markers[0].0 - 0.05).abs() < 1e-3);
        assert_eq!(summary.reset_markers[1].1, ReplayResetKind::OnTrackRecovery);
        assert!((summary.reset_markers[1].0 - 0.15).abs() < 1e-3);
        assert_eq!(summary.reset_markers[2].1, ReplayResetKind::StartRespawn);
        assert!((summary.reset_markers[2].0 - 0.30).abs() < 1e-3);

        // Empty driveline still preserves pose-reset markers without splits.
        let empty_dl = DrivelineTrack::from_samples(Vec::new());
        let no_dl = analyze_replay_timeline(&rec, &empty_dl, Some(&markers));
        assert!(no_dl.split1_frac.is_none());
        assert!(no_dl.split2_frac.is_none());
        assert_eq!(no_dl.reset_markers.len(), 3);

        // Empty and single-frame recordings return clean defaults without panicking.
        let empty_rec = ReplayRecording {
            header: rec.header.clone(),
            frames: Vec::new(),
        };
        assert_eq!(
            analyze_replay_timeline(&empty_rec, &driveline, Some(&markers)),
            ReplayTimelineSummary::default()
        );
        let single_rec = ReplayRecording {
            header: rec.header.clone(),
            frames: vec![make_frame(0.0, 0.0, 0)],
        };
        let single_sum = analyze_replay_timeline(&single_rec, &driveline, Some(&markers));
        assert_eq!(single_sum.duration_s, 0.0);
        assert!(single_sum.reset_markers.is_empty());
    }
}
