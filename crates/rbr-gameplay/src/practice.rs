//! Instant Sector Practice, Custom Checkpoints, and deterministic Quick Rewind ring buffer.
//!
//! Any run that triggers Quick Rewind, Checkpoint Recall, or Instant Sector Jump sets
//! `StageSession::practice_tainted = true` monotonically until a clean full restart (`[R]`),
//! guaranteeing that practice sessions can never pollute personal bests, ghosts,
//! championship standings, hotseat turns, or Rally School medals.

use std::collections::VecDeque;

use glam::Vec3;
use rbr_physics::VehicleSnapshot;

use crate::driveline::DrivelineProjection;
use crate::pacenotes::PaceNoteCursorSnapshot;
use crate::school::SchoolTriggerSession;

/// Cadence at which [`PracticeRewindBuffer`] captures snapshots while `StagePhase::Running` (5 Hz).
pub const REWIND_SAMPLE_INTERVAL_S: f32 = 0.20;
/// Total rolling history window retained by [`PracticeRewindBuffer`] (15 seconds).
pub const REWIND_WINDOW_S: f32 = 15.0;
/// Fixed snapshot ring capacity (`15.0 s / 0.20 s = 75` snapshots).
pub const REWIND_CAPACITY: usize = 75;
/// Default Quick Rewind jump-back step (`4.0 s` per `[Z]` press).
pub const REWIND_STEP_S: f32 = 4.0;

/// Instant Sector Practice launch target along a rally stage.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum PracticeSector {
    #[default]
    Start,
    Split1,
    Split2,
}

impl PracticeSector {
    /// Human-readable sector banner title.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Start => "START LINE",
            Self::Split1 => "SPLIT 1",
            Self::Split2 => "SPLIT 2",
        }
    }
}

/// Complete mutable gameplay timing, trigger, and pacenote cursor state captured from
/// [`crate::StageSession`] for deterministic rewind and checkpoint recall.
#[derive(Debug, Clone)]
pub struct StageSessionSnapshot {
    pub race_time_s: f32,
    pub penalties_s: f32,
    /// Exact retail single-`f32` `CHUD+0x140` combined stage clock + penalties accumulator (`DEF-S4-2`).
    pub hud_clock_s: f32,
    /// Exact `f64` stage driving time accumulator for opt-in `FidelityMode::StageBEnhanced` (`STAGE-B-S4-2`).
    pub race_time_f64_s: f64,
    pub false_start: bool,
    pub split1_s: Option<f32>,
    pub split2_s: Option<f32>,
    pub split_trigger_min_index: u8,
    pub resets_count: u32,
    pub impact_count: u32,
    pub tyres_changed: u32,
    pub max_speed_kmh: f32,
    pub projection: DrivelineProjection,
    pub total_steps: u32,
    pub prev_car_pos_phys: Vec3,
    pub last_beep_sent: Option<u8>,
    pub prev_gear_idx: usize,
    pub prev_throttle: f32,
    pub prev_vel_phys: Vec3,
    pub bov_cooldown_s: f32,
    pub backfire_cooldown_s: f32,
    pub overrun_fallback_cooldown_s: f32,
    pub impact_cooldown_s: f32,
    pub suspension_hit_cooldown_s: f32,
    pub impact_speech_cooldown_s: f32,
    pub spoken_damage_mask: u16,
    pub wrong_way_timer_s: f32,
    pub wrong_way_cooldown_s: f32,
    pub offstage_retire_countdown_s: Option<f32>,
    pub rescue_heli_retire_countdown_s: Option<f32>,
    pub terminal_damage_timer_s: f32,
    pub outside_assistance_age_s: f32,
    pub outside_assistance_charged: bool,
    pub rollover_timer_s: f32,
    pub outside_assistance_flip_mode: Option<u8>,
    pub outside_assistance_fade_alpha: f32,
    pub outside_assistance_flip_active: bool,
    pub outside_assistance_reset_target: Option<(Vec3, Vec3)>,
    pub outside_assistance_reset_dispatched: bool,
    pub outside_assistance_flip_started: bool,
    pub control_lock_remaining_s: f32,
    pub rescue_heli_elapsed_s: f32,
    pub rescue_heli_fade_alpha: f32,
    pub stage_b_active_during_run: bool,
    pub experimental_als_active_during_run: bool,
    pub pacenote_cursor: PaceNoteCursorSnapshot,
}

/// Combined deterministic snapshot of vehicle physics, stage session, and optional Rally School
/// trigger state at a point in time.
#[derive(Debug, Clone)]
pub struct PracticeSnapshot {
    pub vehicle: VehicleSnapshot,
    pub session: StageSessionSnapshot,
    pub school: Option<SchoolTriggerSession>,
    pub race_time_s: f32,
    pub distance_m: f32,
}

/// User-dropped custom practice checkpoint (`[` to drop, `]` to recall repeatedly).
#[derive(Debug, Clone)]
pub struct PracticeCheckpoint {
    pub snapshot: PracticeSnapshot,
    pub label: String,
}

/// Fixed-capacity rolling ring buffer for deterministic Quick Rewind (`[Z]`).
#[derive(Debug, Clone, Default)]
pub struct PracticeRewindBuffer {
    ring: VecDeque<PracticeSnapshot>,
    accum_s: f32,
}

impl PracticeRewindBuffer {
    /// Creates an empty rewind buffer with pre-allocated fixed capacity.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ring: VecDeque::with_capacity(REWIND_CAPACITY),
            accum_s: 0.0,
        }
    }

    /// Clears all stored rewind snapshots and resets the sampling accumulator.
    pub fn clear(&mut self) {
        self.ring.clear();
        self.accum_s = 0.0;
    }

    /// Number of retained rewind snapshots (`0..=REWIND_CAPACITY`).
    #[must_use]
    pub fn len(&self) -> usize {
        self.ring.len()
    }

    /// Returns `true` when no rewind snapshots have been captured yet.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.ring.is_empty()
    }

    /// Immediately pushes a snapshot (e.g. on first `Running` tick, after Sector Jump, or after
    /// Checkpoint Recall) and resets the cadence accumulator.
    pub fn push_immediate(&mut self, snap: PracticeSnapshot) {
        if self.ring.len() >= REWIND_CAPACITY {
            self.ring.pop_front();
        }
        self.ring.push_back(snap);
        self.accum_s = 0.0;
    }

    /// Advances the sampling accumulator by `dt` seconds and invokes `capture` whenever a new
    /// snapshot is due (immediately when empty, otherwise every [`REWIND_SAMPLE_INTERVAL_S`]).
    pub fn maybe_capture<F>(&mut self, dt: f32, capture: F) -> bool
    where
        F: FnOnce() -> PracticeSnapshot,
    {
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        if self.ring.is_empty() {
            self.push_immediate(capture());
            return true;
        }
        self.accum_s += dt;
        if self.accum_s + 1e-6 < REWIND_SAMPLE_INTERVAL_S {
            return false;
        }
        let rem = self.accum_s - REWIND_SAMPLE_INTERVAL_S;
        self.accum_s = if rem <= 0.0 {
            0.0
        } else {
            rem.rem_euclid(REWIND_SAMPLE_INTERVAL_S)
        };
        if self.ring.len() >= REWIND_CAPACITY {
            self.ring.pop_front();
        }
        self.ring.push_back(capture());
        true
    }

    /// Rewinds by `step_s` seconds relative to `current_race_time_s`, truncating snapshots strictly
    /// newer than the restored target while preserving `[0..=idx]` so repeated `[Z]` presses chain
    /// cleanly backward (`-4s -> -8s -> -12s -> -15s`).
    ///
    /// Returns `None` if the buffer is empty or if no earlier snapshot exists to jump back to.
    pub fn rewind_by(
        &mut self,
        current_race_time_s: f32,
        step_s: f32,
    ) -> Option<PracticeSnapshot> {
        if self.ring.is_empty() {
            return None;
        }
        let now = if current_race_time_s.is_finite() {
            current_race_time_s
        } else {
            0.0
        };
        let step = if step_s.is_finite() && step_s > 0.0 {
            step_s
        } else {
            REWIND_STEP_S
        };
        let target_t = (now - step).max(0.0);

        // Find the newest snapshot at or before `target_t`; otherwise fall back to oldest entry
        // if it represents an earlier moment than `now` (or when multiple entries exist).
        let idx = if let Some(found) = self
            .ring
            .iter()
            .rposition(|s| s.race_time_s <= target_t + 1e-4)
        {
            // When chaining rewinds at the very oldest entry (`found == 0`), avoid returning the
            // exact same timestamp twice if we are already sitting on `ring[0]`.
            if found == 0
                && self.ring.len() == 1
                && (now - self.ring[0].race_time_s).abs() <= 1e-3
            {
                return None;
            }
            found
        } else {
            let oldest = &self.ring[0];
            if self.ring.len() == 1 && (now - oldest.race_time_s).abs() <= 1e-3 {
                return None;
            }
            0
        };

        let chosen = self.ring[idx].clone();
        self.ring.truncate(idx + 1);
        self.accum_s = 0.0;
        Some(chosen)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::lsp::LspDocument;
    use rbr_physics::{CarPhysicsConfig, StageSurface, TyreCompound, VehicleSim, flat_test_stage};

    fn dummy_snapshot(race_time_s: f32) -> PracticeSnapshot {
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
        let cfg = CarPhysicsConfig::from_documents(
            "PracticeTest".into(),
            StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .expect("minimal CarPhysicsConfig");
        let stage = flat_test_stage(0);
        let sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        PracticeSnapshot {
            vehicle: sim.capture_snapshot(),
            session: StageSessionSnapshot {
                race_time_s,
                penalties_s: 0.0,
                hud_clock_s: race_time_s,
                race_time_f64_s: f64::from(race_time_s),
                false_start: false,
                split1_s: None,
                split2_s: None,
                split_trigger_min_index: 0,
                resets_count: 0,
                impact_count: 0,
                tyres_changed: 0,
                max_speed_kmh: 0.0,
                projection: DrivelineProjection::default(),
                total_steps: 0,
                prev_car_pos_phys: Vec3::ZERO,
                last_beep_sent: None,
                prev_gear_idx: 2,
                prev_throttle: 0.0,
                prev_vel_phys: Vec3::ZERO,
                bov_cooldown_s: 0.0,
                backfire_cooldown_s: 0.0,
                overrun_fallback_cooldown_s: 0.0,
                impact_cooldown_s: 0.0,
                suspension_hit_cooldown_s: 0.0,
                impact_speech_cooldown_s: 0.0,
                spoken_damage_mask: 0,
                wrong_way_timer_s: 0.0,
                wrong_way_cooldown_s: 0.0,
                offstage_retire_countdown_s: None,
                rescue_heli_retire_countdown_s: None,
                terminal_damage_timer_s: 0.0,
                outside_assistance_age_s: crate::stage_loop::OUTSIDE_ASSISTANCE_INACTIVE_AGE_S,
                outside_assistance_charged: true,
                rollover_timer_s: 0.0,
                outside_assistance_flip_mode: None,
                outside_assistance_fade_alpha: 0.0,
                outside_assistance_flip_active: false,
                outside_assistance_reset_target: None,
                outside_assistance_reset_dispatched: true,
                outside_assistance_flip_started: false,
                control_lock_remaining_s: 0.0,
                rescue_heli_elapsed_s: 0.0,
                rescue_heli_fade_alpha: 0.0,
                stage_b_active_during_run: false,
                experimental_als_active_during_run: false,
                pacenote_cursor: PaceNoteCursorSnapshot::default(),
            },
            school: None,
            race_time_s,
            distance_m: race_time_s * 20.0,
        }
    }

    #[test]
    fn rewind_ring_buffer_capacity_chaining_and_truncation() {
        let mut buf = PracticeRewindBuffer::new();
        assert!(buf.rewind_by(1.0, REWIND_STEP_S).is_none());

        // Feed 20.0 s of driving at 5 Hz (101 steps at 0.20 s) -> capped at REWIND_CAPACITY (75).
        let mut t = 0.0f32;
        for step in 0..101 {
            let captured = buf.maybe_capture(if step == 0 { 0.0 } else { 0.20 }, || {
                dummy_snapshot(t)
            });
            assert!(captured);
            t += 0.20;
        }
        assert_eq!(buf.len(), REWIND_CAPACITY);
        let newest_t = 20.0f32;

        // Chained -4.0 s rewinds step monotonically back through the 15 s window.
        let r1 = buf.rewind_by(newest_t, REWIND_STEP_S).expect("rewind 1");
        assert!((r1.race_time_s - 16.0).abs() <= 0.21, "r1={}", r1.race_time_s);

        let r2 = buf.rewind_by(r1.race_time_s, REWIND_STEP_S).expect("rewind 2");
        assert!((r2.race_time_s - 12.0).abs() <= 0.21, "r2={}", r2.race_time_s);

        let r3 = buf.rewind_by(r2.race_time_s, REWIND_STEP_S).expect("rewind 3");
        assert!((r3.race_time_s - 8.0).abs() <= 0.21, "r3={}", r3.race_time_s);

        let r4 = buf.rewind_by(r3.race_time_s, REWIND_STEP_S).expect("rewind 4");
        assert!(r4.race_time_s < r3.race_time_s);
        assert_eq!(buf.len(), 1);

        // Once already sitting on the single oldest snapshot, another rewind is a clean no-op.
        assert!(buf.rewind_by(r4.race_time_s, REWIND_STEP_S).is_none());
    }
}
