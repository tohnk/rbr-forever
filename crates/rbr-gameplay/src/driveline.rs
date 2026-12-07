//! Driveline centerline polyline projection & Call-for-Help recovery sampler (physics RH Z-up).

use std::fs;
use std::path::Path;

use glam::Vec3;
use rbr_formats::btb::{BtbStage, is_btb_stage_dir};
use rbr_formats::lbs::LbsFile;
use rbr_formats::trk::TrkFile;

/// One sample point along the stage driveline in physics RH Z-up coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrivelineSample {
    pub position: Vec3,
    pub tangent: Vec3,
    pub distance_m: f32,
}

/// Closest-point projection of a vehicle position onto the stage driveline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrivelineProjection {
    /// Cumulative driveline distance (m) matching `.dls` trigger & pacenote distances.
    pub distance_m: f32,
    /// Closest point on the centerline (physics RH Z-up).
    pub nearest_point: Vec3,
    /// Unit forward tangent along the driveline at `nearest_point` (physics RH Z-up).
    pub forward_tangent: Vec3,
    /// Horizontal distance from the driveline centerline (m, always >= 0).
    pub lateral_offset_m: f32,
    /// Segment start index inside [`DrivelineTrack::samples`].
    pub segment_index: usize,
    /// Normalized interpolation parameter `0.0..=1.0` along `segment_index`.
    pub segment_t: f32,
}

impl DrivelineProjection {
    /// Continuous driveline spline parameter (`segment_index + segment_t`), matching RBR
    /// `carInfo+0x13c` (`RBR!0x00579590`, NGP `stage_.progress_` at `NGP!0x100ccf70`).
    #[must_use]
    pub fn spline_param(&self) -> f32 {
        self.segment_index as f32 + self.segment_t
    }
}

impl Default for DrivelineProjection {
    fn default() -> Self {
        Self {
            distance_m: 0.0,
            nearest_point: Vec3::ZERO,
            forward_tangent: Vec3::NEG_Y,
            lateral_offset_m: 0.0,
            segment_index: 0,
            segment_t: 0.0,
        }
    }
}

/// Incremental recorded-frame cursor for continuous replay driveline projection.
///
/// Commits state ONLY at consumed recorded frames (`frames[0..next_frame_idx]`) and derives each
/// displayed pose ephemerally from that committed recorded-frame projection using one shared rule
/// for both live playback and seek. Because intermediate render ticks never mutate recorded-frame
/// state, live playback at any cadence (`10/20/30/60/120 Hz`, variable `dt`) is bit-for-bit
/// identical to direct seek at the same timestamp.
#[derive(Debug, Clone, Copy, Default)]
pub struct ReplayDrivelineCursor {
    /// Number of recorded frames folded so far (`0..=frames.len()`).
    pub next_frame_idx: usize,
    /// Committed driveline projection at `frames[next_frame_idx - 1]` (`None` before frame 0).
    pub recorded_proj: Option<DrivelineProjection>,
    /// Physics position of `frames[next_frame_idx - 1]`.
    pub recorded_pos: Option<Vec3>,
    /// Upcoming discontinuity frame index (`frames[next_frame_idx]`) if the previous display
    /// sample forward-snapped (`t >= 0.5`) onto it, preventing duplicate TV camera resets when
    /// `current_time_s` crosses that frame on the next tick.
    pub snapped_ahead_idx: Option<usize>,
}

/// Ordered stage driveline spline loaded from `.lbs` (primary) or `.trk` (fallback).
///
/// Preserves raw retail cubic Hermite tangents (`RBR!0x0050a650`, `ngp_dll:0x10016ae0`) alongside
/// unit forward tangents for callers inspecting `samples()`.
#[derive(Debug, Clone)]
pub struct DrivelineTrack {
    samples: Vec<DrivelineSample>,
    /// Raw retail Hermite tangents (`m_i`, in meters per unit segment parameter) preserved from
    /// `.lbs`/`.trk` or explicit Hermite inputs; empty when inputs carry unit tangents only.
    raw_hermite_tangents: Vec<Vec3>,
}

impl DrivelineTrack {
    /// Loads the driveline from a BTB/RX stage directory (`driveline.ini`), `<stage_base>.lbs`
    /// (primary classic), or `<stage_base>.trk` (fallback).
    #[must_use]
    pub fn load_for_stage(stage_base: &Path) -> Self {
        if is_btb_stage_dir(stage_base)
            && let Ok(btb) = BtbStage::load_metadata(stage_base)
            && !btb.driveline.is_empty()
        {
            let pts: Vec<DrivelineSample> = btb
                .driveline
                .iter()
                .map(|p| DrivelineSample {
                    position: Vec3::from(p.position),
                    tangent: Vec3::from(p.tangent),
                    distance_m: p.distance,
                })
                .collect();
            return Self::from_samples(pts);
        }

        if let Ok(bytes) = fs::read(stage_base.with_extension("lbs"))
            && let Ok(lbs) = LbsFile::parse(&bytes)
            && !lbs.driveline.is_empty()
        {
            let pts: Vec<DrivelineSample> = lbs
                .driveline
                .iter()
                .map(|p| DrivelineSample {
                    position: Vec3::from(p.position),
                    tangent: Vec3::from(p.tangent),
                    distance_m: p.distance,
                })
                .collect();
            return Self::from_samples(pts);
        }

        if let Ok(bytes) = fs::read(stage_base.with_extension("trk"))
            && let Ok(trk) = TrkFile::parse(&bytes)
            && !trk.driveline.is_empty()
        {
            let pts: Vec<DrivelineSample> = trk
                .driveline
                .iter()
                .map(|p| DrivelineSample {
                    position: Vec3::from(p.position),
                    tangent: Vec3::from(p.tangent),
                    distance_m: p.distance,
                })
                .collect();
            return Self::from_samples(pts);
        }

        Self {
            samples: Vec::new(),
            raw_hermite_tangents: Vec::new(),
        }
    }

    /// Builds a driveline from explicit samples, filling missing tangents or non-monotonic distances.
    #[must_use]
    pub fn from_samples(mut samples: Vec<DrivelineSample>) -> Self {
        if samples.len() >= 2 {
            // Check whether stored distances are finite, monotonically non-decreasing, and non-zero.
            let stored_valid = samples.iter().all(|s| s.distance_m.is_finite())
                && samples
                    .windows(2)
                    .all(|w| w[1].distance_m >= w[0].distance_m)
                && samples.last().is_some_and(|s| s.distance_m > 1.0);

            if !stored_valid {
                let mut acc = 0.0f32;
                samples[0].distance_m = 0.0;
                for i in 1..samples.len() {
                    acc += (samples[i].position - samples[i - 1].position).length();
                    samples[i].distance_m = acc;
                }
            }

            // Capture raw tangents before normalizing `samples[i].tangent`. Retail `.lbs`/`.trk`
            // drivelines store unnormalized cubic Hermite tangents `m_i` scaled to segment length,
            // whereas BTB `driveline.ini` and synthetic unit-tangent inputs carry `|t| ≈ 1.0`.
            let has_raw_hermite = samples.iter().any(|s| {
                s.tangent.is_finite()
                    && s.tangent.length() > 1e-3
                    && (s.tangent.length() - 1.0).abs() > 0.05
            });
            let raw_hermite_tangents = if has_raw_hermite {
                samples
                    .iter()
                    .enumerate()
                    .map(|(i, s)| {
                        if s.tangent.is_finite() && s.tangent.length_squared() >= 1e-4 {
                            s.tangent
                        } else if i + 1 < samples.len() {
                            samples[i + 1].position - s.position
                        } else {
                            s.position - samples[i - 1].position
                        }
                    })
                    .collect()
            } else {
                Vec::new()
            };

            // Ensure every sample has a valid normalized forward tangent.
            for i in 0..samples.len() {
                if !samples[i].tangent.is_finite() || samples[i].tangent.length_squared() < 1e-4 {
                    let dir = if i + 1 < samples.len() {
                        samples[i + 1].position - samples[i].position
                    } else {
                        samples[i].position - samples[i - 1].position
                    };
                    samples[i].tangent = dir.normalize_or(Vec3::NEG_Y);
                } else {
                    samples[i].tangent = samples[i].tangent.normalize();
                }
            }
            return Self {
                samples,
                raw_hermite_tangents,
            };
        }
        Self {
            samples,
            raw_hermite_tangents: Vec::new(),
        }
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    #[must_use]
    pub fn samples(&self) -> &[DrivelineSample] {
        &self.samples
    }

    /// Total driveline length in meters (`last.distance_m`, or `0.0` if empty).
    #[must_use]
    pub fn total_length_m(&self) -> f32 {
        self.samples.last().map_or(0.0, |s| s.distance_m)
    }

    /// Projects `pos_phys` onto the driveline.
    ///
    /// - When `hint_seg` is `Some(hint)`, searches a strictly distance-clamped local band around
    ///   segment `hint` (`[samples[hint].distance_m - 15 m, samples[hint+1].distance_m + 20 m]`),
    ///   clamping each boundary segment's parameter `t` so long segments can never admit distant
    ///   legs or crossings (e.g. `Maps/track-88_M`, `Maps/track-89_M`, `Maps/151-Bergheim`).
    /// - When `hint_seg` is `None`, performs an explicit global scan over the full driveline
    ///   (intended for initial anchoring without a distance hint, or explicit re-anchoring).
    #[must_use]
    pub fn project(&self, pos_phys: Vec3, hint_seg: Option<usize>) -> DrivelineProjection {
        if self.samples.is_empty() {
            return DrivelineProjection::default();
        }
        if !pos_phys.is_finite() {
            let idx = hint_seg.map_or(0, |h| h.min(self.samples.len() - 1));
            let s = self.samples[idx];
            return DrivelineProjection {
                distance_m: s.distance_m,
                nearest_point: s.position,
                forward_tangent: s.tangent.normalize_or(Vec3::NEG_Y),
                lateral_offset_m: 0.0,
                segment_index: idx.min(self.samples.len().saturating_sub(2)),
                segment_t: 0.0,
            };
        }
        if self.samples.len() == 1 {
            let s = self.samples[0];
            let dx = pos_phys.x - s.position.x;
            let dy = pos_phys.y - s.position.y;
            return DrivelineProjection {
                distance_m: s.distance_m,
                nearest_point: s.position,
                forward_tangent: s.tangent.normalize_or(Vec3::NEG_Y),
                lateral_offset_m: (dx * dx + dy * dy).sqrt(),
                segment_index: 0,
                segment_t: 0.0,
            };
        }

        let seg_count = self.samples.len() - 1;
        if let Some(hint) = hint_seg {
            let h = hint.min(seg_count - 1);
            let min_d = self.samples[h].distance_m - 15.0;
            let max_d = self.samples[h + 1].distance_m + 20.0;
            return self.project_distance_window(pos_phys, min_d, max_d);
        }
        self.project_range_clamped(pos_phys, 0, seg_count, f32::NEG_INFINITY, f32::INFINITY)
    }

    /// Projects `pos_phys` continuously from a prior [`DrivelineProjection`], strictly clamping
    /// candidate arc-length progress to `[prev.distance_m - max_back_m, prev.distance_m + max_fwd_m]`
    /// (including partial sub-segment clamping on long driveline segments).
    #[must_use]
    pub fn project_continuous(
        &self,
        pos_phys: Vec3,
        prev: DrivelineProjection,
        max_back_m: f32,
        max_fwd_m: f32,
    ) -> DrivelineProjection {
        if self.samples.len() < 2 {
            return self.project(pos_phys, Some(prev.segment_index));
        }
        if !pos_phys.is_finite() {
            return prev;
        }
        let anchor_d = if prev.distance_m.is_finite() {
            prev.distance_m
        } else {
            self.samples[prev.segment_index.min(self.samples.len() - 1)].distance_m
        };
        let back = if max_back_m.is_finite() {
            max_back_m.max(0.0)
        } else {
            15.0
        };
        let fwd = if max_fwd_m.is_finite() {
            max_fwd_m.max(0.0)
        } else {
            25.0
        };
        self.project_distance_window(pos_phys, anchor_d - back, anchor_d + fwd)
    }

    /// Projects `pos_phys` preferring segments within `±window_m` driveline arc length of
    /// `target_dist_m` (used at stage start/reset so looping/multi-lap spawns always anchor on
    /// Lap 1 / Start rather than a nearby Finish or later lap). Falls back to global projection
    /// only when `pos_phys` is more than `45 m` laterally away from the local window.
    #[must_use]
    pub fn project_near_distance(
        &self,
        pos_phys: Vec3,
        target_dist_m: f32,
        window_m: f32,
    ) -> DrivelineProjection {
        if self.samples.len() < 2 || !target_dist_m.is_finite() {
            return self.project(pos_phys, None);
        }
        if !pos_phys.is_finite() {
            let seg = self
                .samples
                .partition_point(|s| s.distance_m < target_dist_m)
                .saturating_sub(1)
                .min(self.samples.len() - 2);
            return self.project(pos_phys, Some(seg));
        }
        let w = window_m.max(20.0);
        let local = self.project_distance_window(pos_phys, target_dist_m - w, target_dist_m + w);
        if local.lateral_offset_m <= 45.0 {
            local
        } else {
            let seg_count = self.samples.len() - 1;
            self.project_range_clamped(pos_phys, 0, seg_count, f32::NEG_INFINITY, f32::INFINITY)
        }
    }

    /// Projects `pos_phys` onto the **earliest** driveline pass at or after `min_dist_m` that
    /// approaches within `20 m` of `pos_phys`, descending to that pass's exact local minimum and
    /// stopping once the road diverges by more than `25 m` from that minimum.
    ///
    /// Unlike a fixed `±80 m` window around `0.0 m`, this handles both stages whose authored
    /// start line lies further down a lead-in (e.g. `track-10_O` at `86.967 m`) and
    /// self-intersecting / looping stages (`track-88_M`, `track-89_M`, `Bergheim`) where a later
    /// pass returns within metres of Start.
    #[must_use]
    pub fn project_first_pass(&self, pos_phys: Vec3, min_dist_m: f32) -> DrivelineProjection {
        if self.samples.len() < 2 || !pos_phys.is_finite() {
            return self.project(pos_phys, None);
        }
        let seg_count = self.samples.len() - 1;
        let start_seg = if min_dist_m.is_finite() {
            self.samples
                .partition_point(|s| s.distance_m < min_dist_m)
                .saturating_sub(1)
                .min(seg_count - 1)
        } else {
            0
        };

        let mut best_sq = f32::MAX;
        let mut best_seg = 0usize;
        let mut entered_pass = false;

        for i in start_seg..seg_count {
            let a = &self.samples[i];
            let b = &self.samples[i + 1];
            let ab = b.position - a.position;
            let len_sq = ab.length_squared();
            let t = if len_sq > 1e-8 {
                ((pos_phys - a.position).dot(ab) / len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let pt = a.position + ab * t;
            let d_sq = (pos_phys - pt).length_squared();
            if d_sq < best_sq {
                best_sq = d_sq;
                best_seg = i;
            }
            let d = d_sq.sqrt();
            if !entered_pass {
                if d <= 20.0 {
                    entered_pass = true;
                }
            } else if d > best_sq.sqrt() + 25.0 {
                break;
            }
        }

        if !entered_pass {
            return self.project_range_clamped(
                pos_phys,
                0,
                seg_count,
                f32::NEG_INFINITY,
                f32::INFINITY,
            );
        }

        self.project_range_clamped(
            pos_phys,
            best_seg,
            best_seg + 1,
            f32::NEG_INFINITY,
            f32::INFINITY,
        )
    }

    /// Walks a sequence of positions chronologically from `initial_dist_m` to recover the
    /// lap-continuous [`DrivelineProjection`] at the final position (used after replay seek/wrap).
    #[must_use]
    pub fn project_trajectory_continuous(
        &self,
        positions: impl IntoIterator<Item = Vec3>,
        initial_dist_m: f32,
    ) -> Option<DrivelineProjection> {
        if self.samples.len() < 2 {
            return None;
        }
        let mut iter = positions.into_iter();
        let mut prev_pos = iter.next()?;
        let start_pos = prev_pos;
        let mut proj = self.project_first_pass(prev_pos, initial_dist_m);
        for pos in iter {
            let move_m = if pos.is_finite() && prev_pos.is_finite() {
                (pos - prev_pos).length()
            } else {
                0.0
            };
            // Re-anchor on recorded pose teleports/respawns while preserving the active lap for
            // on-track CFH recoveries (e.g. Bergheim Lap 2 recovery back to `1216.674 m`).
            if move_m > 25.0 {
                proj = self.reanchor_after_unflagged_jump(pos, proj, start_pos, initial_dist_m);
            } else {
                let max_back = (move_m * 2.5 + 8.0).clamp(8.0, 25.0);
                let max_fwd = (move_m * 2.5 + 12.0).clamp(12.0, 35.0);
                proj = self.project_continuous(pos, proj, max_back, max_fwd);
            }
            prev_pos = pos;
        }
        Some(proj)
    }

    /// Advances a continuous replay driveline projection across one recorded frame transition
    /// (`prev_pos -> frame.car_origin_phys`), honoring explicit pose-reset markers
    /// ([`rbr_formats::replay::REPLAY_FLAG_RESET_TO_START`] `0x40` and
    /// [`rbr_formats::replay::REPLAY_FLAG_RESET_ON_TRACK`] `0x80`) as well as legacy unflagged
    /// `> 25 m` jumps.
    ///
    /// Shared by both seek-prefix reconstruction ([`Self::project_replay_frames_continuous`]) and
    /// live viewer playback so any playback framerate (e.g. 10 Hz crossing multiple 30 Hz recorded
    /// frames) produces the exact same transition as direct seek.
    ///
    /// Returns `(next_proj, reanchored)`.
    #[must_use]
    pub fn step_replay_frame_projection(
        &self,
        frame: &rbr_formats::replay::ReplayFrame,
        prev_proj: DrivelineProjection,
        prev_pos: Vec3,
        start_pos: Vec3,
        initial_dist_m: f32,
    ) -> (DrivelineProjection, bool) {
        let pos = Vec3::from(frame.car_origin_phys);
        let move_m = if pos.is_finite() && prev_pos.is_finite() {
            (pos - prev_pos).length()
        } else {
            0.0
        };
        if frame.is_reset_to_start() {
            (self.project_first_pass(pos, initial_dist_m), true)
        } else if frame.is_reset_on_track() {
            (self.project_on_track_recovery(pos, prev_proj), true)
        } else if move_m > 25.0 {
            (
                self.reanchor_after_unflagged_jump(pos, prev_proj, start_pos, initial_dist_m),
                true,
            )
        } else {
            let max_back = (move_m * 2.5 + 8.0).clamp(8.0, 25.0);
            let max_fwd = (move_m * 2.5 + 12.0).clamp(12.0, 35.0);
            (
                self.project_continuous(pos, prev_proj, max_back, max_fwd),
                false,
            )
        }
    }

    /// Walks recorded [`rbr_formats::replay::ReplayFrame`]s up to `max_time_s` chronologically,
    /// honoring explicit [`rbr_formats::replay::REPLAY_FLAG_RESET_TO_START`] (`0x40`) and
    /// [`rbr_formats::replay::REPLAY_FLAG_RESET_ON_TRACK`] (`0x80`) markers (including short
    /// `< 25 m` start respawns) while preserving the active lap/arc on CFH recoveries and
    /// self-intersecting stages.
    ///
    /// Returns `(projection, last_frame_pos_phys)`.
    #[must_use]
    pub fn project_replay_frames_continuous(
        &self,
        frames: &[rbr_formats::replay::ReplayFrame],
        max_time_s: f32,
        initial_dist_m: f32,
    ) -> Option<(DrivelineProjection, Vec3)> {
        if self.samples.len() < 2 {
            return None;
        }
        let mut iter = frames.iter().take_while(|f| f.time_s <= max_time_s);
        let first = iter.next()?;
        let start_pos = Vec3::from(first.car_origin_phys);
        let mut prev_pos = start_pos;
        let mut proj = self.project_first_pass(start_pos, initial_dist_m);
        for f in iter {
            let (next_proj, _) =
                self.step_replay_frame_projection(f, proj, prev_pos, start_pos, initial_dist_m);
            proj = next_proj;
            prev_pos = Vec3::from(f.car_origin_phys);
        }
        Some((proj, prev_pos))
    }

    /// Advances `cursor` to `current_time_s` over `frames` and derives the displayed driveline
    /// projection for `(car_pos_phys, pose_flags)` using one unified recorded-frame fold and one
    /// shared pure display-derivation rule for both live playback and seek.
    ///
    /// Returns `(displayed_proj, reanchored)` where `reanchored` signals the caller to snap
    /// [`crate::TracksideTvCameraController::reset`].
    #[must_use]
    pub fn advance_replay_cursor(
        &self,
        frames: &[rbr_formats::replay::ReplayFrame],
        current_time_s: f32,
        car_pos_phys: Vec3,
        pose_flags: u8,
        cursor: &mut ReplayDrivelineCursor,
        discontinuity: bool,
    ) -> (DrivelineProjection, bool) {
        let init_dist = self.samples.first().map_or(0.0, |s| s.distance_m);
        let start_pos = frames
            .first()
            .map_or(Vec3::NAN, |f| Vec3::from(f.car_origin_phys));

        // 1. Fold recorded frames `frames[0..hi]` monotonically (incrementally during forward live
        //    playback; from 0 on seek/wrap/first frame).
        let hi = frames.partition_point(|f| f.time_s <= current_time_s);
        let must_reset = discontinuity
            || cursor.recorded_proj.is_none()
            || hi < cursor.next_frame_idx
            || cursor.next_frame_idx > frames.len();
        if must_reset {
            *cursor = ReplayDrivelineCursor::default();
        }

        let mut reanchored = must_reset;
        if hi > cursor.next_frame_idx {
            let mut idx = cursor.next_frame_idx;
            if idx == 0 {
                let first_pos = Vec3::from(frames[0].car_origin_phys);
                cursor.recorded_proj = Some(self.project_first_pass(first_pos, init_dist));
                cursor.recorded_pos = Some(first_pos);
                idx = 1;
            }
            let mut proj = cursor.recorded_proj.expect("initialized at idx == 0");
            let mut prev_pos = cursor.recorded_pos.expect("initialized at idx == 0");
            for (offset, f) in frames[idx..hi].iter().enumerate() {
                let frame_idx = idx + offset;
                let (next_proj, frame_reanchored) =
                    self.step_replay_frame_projection(f, proj, prev_pos, start_pos, init_dist);
                proj = next_proj;
                if frame_reanchored && cursor.snapped_ahead_idx != Some(frame_idx) {
                    reanchored = true;
                }
                prev_pos = Vec3::from(f.car_origin_phys);
            }
            cursor.recorded_proj = Some(proj);
            cursor.recorded_pos = Some(prev_pos);
            cursor.next_frame_idx = hi;
            if cursor.snapped_ahead_idx.is_some_and(|s| s < hi) {
                cursor.snapped_ahead_idx = None;
            }
        }

        // 2. Pure display derivation from committed `(recorded_proj, recorded_pos)` — identical
        //    across live playback and direct seek, never written back into `cursor.recorded_proj`.
        let pose_reset_start =
            (pose_flags & rbr_formats::replay::REPLAY_FLAG_RESET_TO_START) != 0;
        let pose_reset_track =
            (pose_flags & rbr_formats::replay::REPLAY_FLAG_RESET_ON_TRACK) != 0;

        let Some(rec_proj) = cursor.recorded_proj else {
            return (self.project_first_pass(car_pos_phys, init_dist), true);
        };
        let rec_pos = cursor.recorded_pos.unwrap_or(car_pos_phys);
        let display_move = if rec_pos.is_finite() && car_pos_phys.is_finite() {
            (car_pos_phys - rec_pos).length()
        } else {
            0.0
        };

        let snapped_ahead = hi < frames.len()
            && (pose_reset_start || pose_reset_track || display_move > 25.0)
            && {
                let next_pos = Vec3::from(frames[hi].car_origin_phys);
                next_pos.is_finite()
                    && car_pos_phys.is_finite()
                    && (car_pos_phys - next_pos).length() < 1e-3
            };

        let (displayed, display_reanchored) = if pose_reset_start {
            (self.project_first_pass(car_pos_phys, init_dist), true)
        } else if pose_reset_track {
            (self.project_on_track_recovery(car_pos_phys, rec_proj), true)
        } else if display_move > 25.0 {
            (
                self.reanchor_after_unflagged_jump(car_pos_phys, rec_proj, start_pos, init_dist),
                true,
            )
        } else if display_move <= 1e-4 {
            (rec_proj, false)
        } else {
            let max_back = (display_move * 2.5 + 8.0).clamp(8.0, 25.0);
            let max_fwd = (display_move * 2.5 + 12.0).clamp(12.0, 35.0);
            (
                self.project_continuous(car_pos_phys, rec_proj, max_back, max_fwd),
                false,
            )
        };

        if snapped_ahead {
            if cursor.snapped_ahead_idx != Some(hi) {
                reanchored = true;
                cursor.snapped_ahead_idx = Some(hi);
            }
        } else if display_reanchored && !must_reset {
            let same_reset_frame = hi > 0
                && cursor.next_frame_idx == hi
                && display_move <= 25.0
                && (frames[hi - 1].is_reset_to_start() || frames[hi - 1].is_reset_on_track());
            if !same_reset_frame {
                reanchored = true;
            }
        }

        (displayed, reanchored)
    }

    /// Projects an on-track recovery pose (`pos_phys`, e.g. Call for Help or spectator reset)
    /// onto the genuine driveline pass closest in arc length to `prev`.
    ///
    /// Unlike a fixed-width clamped window (`project_continuous(pos, prev, W, W)`), which can
    /// accept an artificial boundary endpoint `prev ± W` whenever the true recovery point sits
    /// just outside `±W` (e.g. Bergheim `767.442 -> 693.593 m`, where `707.442 m` has `13.463 m`
    /// horizontal error `< 15 m` while the true centerline at `693.593 m` has `0.000 m`), this
    /// scans all genuine centerline passes within `2.0 m` (weighted 3D distance) of the global
    /// optimum, collapses each contiguous pass to its true local minimum, and chooses the pass
    /// closest in arc length to `prev.distance_m`.
    #[must_use]
    pub fn project_on_track_recovery(
        &self,
        pos_phys: Vec3,
        prev: DrivelineProjection,
    ) -> DrivelineProjection {
        let global = self.project(pos_phys, None);
        if self.samples.len() < 2
            || !pos_phys.is_finite()
            || !prev.distance_m.is_finite()
            || global.lateral_offset_m > 15.0
        {
            return global;
        }
        let gd = pos_phys - global.nearest_point;
        let global_w = (gd.x * gd.x + gd.y * gd.y + 0.35 * gd.z * gd.z).sqrt();
        // Match only genuine overlapping passes of the same physical road location (e.g. Bergheim
        // Lap 1 vs Lap 2) while rejecting distinct parallel hairpin legs and window endpoints.
        let enter_w = global_w + 2.0;
        let exit_w = global_w + 6.0;

        let seg_count = self.samples.len() - 1;
        let mut best_overall: Option<DrivelineProjection> = None;
        let mut best_arc_delta = f32::INFINITY;

        let mut in_pass = false;
        let mut pass_best_w_sq = f32::INFINITY;
        let mut pass_best_seg = 0usize;

        let mut flush_pass = |seg: usize| {
            let cand = self.project_range_clamped(
                pos_phys,
                seg,
                seg + 1,
                f32::NEG_INFINITY,
                f32::INFINITY,
            );
            let arc_delta = (cand.distance_m - prev.distance_m).abs();
            if arc_delta < best_arc_delta {
                best_arc_delta = arc_delta;
                best_overall = Some(cand);
            }
        };

        for i in 0..seg_count {
            let a = self.samples[i];
            let b = self.samples[i + 1];
            let ab = b.position - a.position;
            let ab_len_sq = ab.length_squared();
            let t = if ab_len_sq > 1e-6 {
                ((pos_phys - a.position).dot(ab) / ab_len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let pt = a.position + ab * t;
            let diff = pos_phys - pt;
            let w_sq = diff.x * diff.x + diff.y * diff.y + 0.35 * diff.z * diff.z;
            let w = w_sq.sqrt();
            if !in_pass {
                if w <= enter_w {
                    in_pass = true;
                    pass_best_w_sq = w_sq;
                    pass_best_seg = i;
                }
            } else if w > exit_w {
                flush_pass(pass_best_seg);
                in_pass = false;
                pass_best_w_sq = f32::INFINITY;
            } else if w_sq < pass_best_w_sq {
                pass_best_w_sq = w_sq;
                pass_best_seg = i;
            }
        }
        if in_pass {
            flush_pass(pass_best_seg);
        }

        best_overall.unwrap_or(global)
    }

    /// Re-anchors an unflagged `> 25 m` pose jump:
    /// 1. Exact landing on stage Start (`< 1.5 m` from frame-0 spawn) -> anchor on Start / Lap 1
    ///    (`project_first_pass`).
    /// 2. Otherwise project via [`Self::project_on_track_recovery`] onto the genuine centerline
    ///    pass closest in arc length to `prev` (never accepting a clamped window endpoint, so
    ///    Bergheim `767.442 -> 693.593 m`, Bergheim Lap 2 `1216.674 m`, and `track-88_M`
    ///    `303.929 -> 257.322 m` all land on their exact recovery centerline).
    /// 3. If the recovered pass jumped `> 200 m` away from `prev` and landed within `15 m` of
    ///    `start_pos` (approximate near-Start respawn), anchor on Start / Lap 1.
    #[must_use]
    pub fn reanchor_after_unflagged_jump(
        &self,
        pos_phys: Vec3,
        prev: DrivelineProjection,
        start_pos: Vec3,
        initial_dist_m: f32,
    ) -> DrivelineProjection {
        let dist_to_start = if start_pos.is_finite() && pos_phys.is_finite() {
            (pos_phys - start_pos).length()
        } else {
            f32::INFINITY
        };
        if dist_to_start < 1.5 {
            return self.project_first_pass(pos_phys, initial_dist_m);
        }
        let rec = self.project_on_track_recovery(pos_phys, prev);
        if (rec.distance_m - prev.distance_m).abs() > 200.0 && dist_to_start <= 15.0 {
            return self.project_first_pass(pos_phys, initial_dist_m);
        }
        rec
    }

    /// Walks a sequence of positions chronologically from `initial_dist_m` to recover the
    /// lap-continuous `segment_index` hint at the final position.
    #[must_use]
    pub fn project_trajectory_hint(
        &self,
        positions: impl IntoIterator<Item = Vec3>,
        initial_dist_m: f32,
    ) -> Option<usize> {
        self.project_trajectory_continuous(positions, initial_dist_m)
            .map(|p| p.segment_index)
    }

    fn project_distance_window(
        &self,
        pos_phys: Vec3,
        min_dist_m: f32,
        max_dist_m: f32,
    ) -> DrivelineProjection {
        let seg_count = self.samples.len() - 1;
        let first_d = self.samples[0].distance_m;
        let last_d = self.samples[seg_count].distance_m;
        let min_d = min_dist_m.clamp(first_d, last_d);
        let max_d = max_dist_m.clamp(min_d, last_d);

        let start = self
            .samples
            .partition_point(|s| s.distance_m < min_d)
            .saturating_sub(1)
            .min(seg_count - 1);
        let end = self
            .samples
            .partition_point(|s| s.distance_m <= max_d)
            .clamp(start + 1, seg_count);
        self.project_range_clamped(pos_phys, start, end, min_d, max_d)
    }

    fn project_range_clamped(
        &self,
        pos_phys: Vec3,
        start: usize,
        end: usize,
        min_dist_m: f32,
        max_dist_m: f32,
    ) -> DrivelineProjection {
        let mut best_dist_sq = f32::INFINITY;
        let mut best = DrivelineProjection::default();

        for i in start..end {
            let a = self.samples[i];
            let b = self.samples[i + 1];
            let seg_span = b.distance_m - a.distance_m;
            let (t_min, t_max) = if seg_span > 1e-5 && (min_dist_m.is_finite() || max_dist_m.is_finite()) {
                let lo = ((min_dist_m - a.distance_m) / seg_span).clamp(0.0, 1.0);
                let hi = ((max_dist_m - a.distance_m) / seg_span).clamp(lo, 1.0);
                (lo, hi)
            } else {
                (0.0, 1.0)
            };

            let ab = b.position - a.position;
            let ab_len_sq = ab.length_squared();
            let mut t = if ab_len_sq > 1e-6 {
                ((pos_phys - a.position).dot(ab) / ab_len_sq).clamp(t_min, t_max)
            } else {
                t_min
            };
            // Refine onto the exact retail cubic Hermite segment (`RBR!0x0050a650` /
            // `ngp_dll:0x10016ae0`) via 2 Gauss-Newton steps (exact no-op on straight segments).
            let (mut pt, mut seg_dir) = self.eval_hermite_segment(i, t);
            for _ in 0..2 {
                let deriv = self.eval_hermite_deriv(i, t);
                let d_sq = deriv.length_squared();
                if d_sq > 1e-6 {
                    let step = (pos_phys - pt).dot(deriv) / d_sq;
                    let next_t = (t + step).clamp(t_min, t_max);
                    if (next_t - t).abs() < 1e-5 {
                        break;
                    }
                    t = next_t;
                    let eval = self.eval_hermite_segment(i, t);
                    pt = eval.0;
                    seg_dir = eval.1;
                }
            }
            let diff = pos_phys - pt;
            // Weight XY strongly while still respecting Z for overpasses/hairpin switchbacks.
            let dist_sq = diff.x * diff.x + diff.y * diff.y + 0.35 * diff.z * diff.z;
            if dist_sq < best_dist_sq {
                best_dist_sq = dist_sq;
                let horiz_off = (diff.x * diff.x + diff.y * diff.y).sqrt();
                best = DrivelineProjection {
                    distance_m: a.distance_m + seg_span * t,
                    nearest_point: pt,
                    forward_tangent: seg_dir,
                    lateral_offset_m: horiz_off,
                    segment_index: i,
                    segment_t: t,
                };
            }
        }

        best
    }

    /// Evaluates segment `idx` at parameter `u ∈ [0, 1]` using the exact retail cubic Hermite
    /// basis (`RBR!0x0050a650`, `ngp_dll:0x10016ae0`):
    /// `a = 2p0 - 2p1 + m0 + m1`, `b = -3p0 + 3p1 - 2m0 - m1`, `c = m0`, `d = p0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0050a650, ngp_dll:0x10016ae0
    #[inline]
    fn hermite_coeffs(&self, idx: usize) -> (Vec3, Vec3, Vec3, Vec3) {
        let p0 = self.samples[idx].position;
        let p1 = self.samples[idx + 1].position;
        let (m0, m1) = if self.raw_hermite_tangents.len() == self.samples.len() {
            (
                self.raw_hermite_tangents[idx],
                self.raw_hermite_tangents[idx + 1],
            )
        } else {
            let chord_len = (p1 - p0).length();
            (
                self.samples[idx].tangent * chord_len,
                self.samples[idx + 1].tangent * chord_len,
            )
        };
        let a = 2.0 * p0 - 2.0 * p1 + m0 + m1;
        let b = -3.0 * p0 + 3.0 * p1 - 2.0 * m0 - m1;
        (a, b, m0, p0)
    }

    #[inline]
    fn eval_hermite_deriv(&self, idx: usize, u: f32) -> Vec3 {
        let (a, b, c, _) = self.hermite_coeffs(idx);
        (3.0 * a * u + 2.0 * b) * u + c
    }

    #[inline]
    fn eval_hermite_segment(&self, idx: usize, u: f32) -> (Vec3, Vec3) {
        let (a, b, c, d) = self.hermite_coeffs(idx);
        let pos = ((a * u + b) * u + c) * u + d;
        let deriv = (3.0 * a * u + 2.0 * b) * u + c;
        let chord_dir = (self.samples[idx + 1].position - d)
            .normalize_or(self.samples[idx].tangent.normalize_or(Vec3::NEG_Y));
        let fwd = deriv.normalize_or(chord_dir);
        (pos, fwd)
    }

    /// Interpolates `(position_phys, forward_tangent_phys)` at an exact driveline distance (m)
    /// via retail cubic Hermite spline evaluation (`RBR!0x0050a650`, `ngp_dll:0x10016ae0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0050a650, ngp_dll:0x10016ae0
    #[must_use]
    pub fn sample_at_distance(&self, dist_m: f32) -> Option<(Vec3, Vec3)> {
        if self.samples.is_empty() {
            return None;
        }
        if self.samples.len() == 1 || dist_m <= self.samples[0].distance_m {
            let s = self.samples[0];
            return Some((s.position, s.tangent.normalize_or(Vec3::NEG_Y)));
        }
        let last = *self.samples.last()?;
        if dist_m >= last.distance_m {
            return Some((last.position, last.tangent.normalize_or(Vec3::NEG_Y)));
        }

        let idx = self
            .samples
            .partition_point(|s| s.distance_m < dist_m)
            .saturating_sub(1);
        let next_idx = (idx + 1).min(self.samples.len() - 1);
        if next_idx == idx {
            let s = self.samples[idx];
            return Some((s.position, s.tangent.normalize_or(Vec3::NEG_Y)));
        }
        let a = self.samples[idx];
        let b = self.samples[next_idx];
        let span = (b.distance_m - a.distance_m).max(1e-5);
        let t = ((dist_m - a.distance_m) / span).clamp(0.0, 1.0);
        Some(self.eval_hermite_segment(idx, t))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage1b1_l5_driveline_evaluates_retail_cubic_hermite_spline() {
        // Retail `RBR!0x0050a650` / `ngp_dll:0x10016ae0` evaluate driveline segments via cubic
        // Hermite (`a = 2p0 - 2p1 + m0 + m1`, `b = -3p0 + 3p1 - 2m0 - m1`, `c = m0`, `d = p0`).
        // A 90-degree curve segment with `p0=(0,0,0)`, `p1=(10,-10,0)` and perpendicular tangents
        // `m0=(0,-14.142136,0)`, `m1=(14.142136,0,0)` bows outward at `u=0.5` to `(3.232,-6.768,0)`,
        // strictly off the linear chord midpoint `(5,-5,0)`.
        let l = (10.0_f32 * 10.0 + 10.0 * 10.0).sqrt();
        let dl = DrivelineTrack::from_samples(vec![
            DrivelineSample {
                position: Vec3::new(0.0, 0.0, 0.0),
                tangent: Vec3::new(0.0, -l, 0.0),
                distance_m: 0.0,
            },
            DrivelineSample {
                position: Vec3::new(10.0, -10.0, 0.0),
                tangent: Vec3::new(l, 0.0, 0.0),
                distance_m: 15.708,
            },
        ]);
        let (mid_pos, _mid_fwd) = dl.sample_at_distance(15.708 * 0.5).expect("midpoint");
        let expected_mid = Vec3::new(5.0 - 0.125 * l, -5.0 - 0.125 * l, 0.0);
        assert!(
            (mid_pos - expected_mid).length() < 1e-2,
            "L5: driveline midpoint must follow retail cubic Hermite {expected_mid:?}, got {mid_pos:?}"
        );
    }
}
