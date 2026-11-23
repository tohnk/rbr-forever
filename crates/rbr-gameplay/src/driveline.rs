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
}

impl Default for DrivelineProjection {
    fn default() -> Self {
        Self {
            distance_m: 0.0,
            nearest_point: Vec3::ZERO,
            forward_tangent: Vec3::NEG_Y,
            lateral_offset_m: 0.0,
            segment_index: 0,
        }
    }
}

/// Ordered stage driveline polyline loaded from `.lbs` (primary) or `.trk` (fallback).
#[derive(Debug, Clone)]
pub struct DrivelineTrack {
    samples: Vec<DrivelineSample>,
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
        }
    }

    /// Builds a driveline from explicit samples, filling missing tangents or non-monotonic distances.
    #[must_use]
    pub fn from_samples(mut samples: Vec<DrivelineSample>) -> Self {
        if samples.len() >= 2 {
            // Check whether stored distances are monotonically increasing and non-zero.
            let stored_valid = samples
                .windows(2)
                .all(|w| w[0].distance_m.is_finite() && w[1].distance_m >= w[0].distance_m)
                && samples.last().is_some_and(|s| s.distance_m > 1.0);

            if !stored_valid {
                let mut acc = 0.0f32;
                samples[0].distance_m = 0.0;
                for i in 1..samples.len() {
                    acc += (samples[i].position - samples[i - 1].position).length();
                    samples[i].distance_m = acc;
                }
            }

            // Ensure every sample has a valid normalized forward tangent.
            for i in 0..samples.len() {
                if samples[i].tangent.length_squared() < 1e-4 {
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
        }
        Self { samples }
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

    /// Projects `pos_phys` onto the driveline, searching near `hint_seg` first for O(1) steady-state
    /// cost and falling back to a full scan when off-track or teleported.
    #[must_use]
    pub fn project(&self, pos_phys: Vec3, hint_seg: Option<usize>) -> DrivelineProjection {
        if self.samples.is_empty() {
            return DrivelineProjection::default();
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
            };
        }

        let seg_count = self.samples.len() - 1;
        if let Some(hint) = hint_seg {
            let start = hint.saturating_sub(24);
            let end = (hint + 48).min(seg_count);
            let local = self.project_range(pos_phys, start, end);
            if local.lateral_offset_m < 45.0 {
                return local;
            }
        }
        self.project_range(pos_phys, 0, seg_count)
    }

    fn project_range(&self, pos_phys: Vec3, start: usize, end: usize) -> DrivelineProjection {
        let mut best_dist_sq = f32::INFINITY;
        let mut best = DrivelineProjection::default();

        for i in start..end {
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
            // Weight XY strongly while still respecting Z for overpasses/hairpin switchbacks.
            let dist_sq = diff.x * diff.x + diff.y * diff.y + 0.35 * diff.z * diff.z;
            if dist_sq < best_dist_sq {
                best_dist_sq = dist_sq;
                let horiz_off = (diff.x * diff.x + diff.y * diff.y).sqrt();
                let seg_dir = if ab_len_sq > 1e-6 {
                    ab.normalize()
                } else {
                    a.tangent.lerp(b.tangent, t).normalize_or(Vec3::NEG_Y)
                };
                best = DrivelineProjection {
                    distance_m: a.distance_m + (b.distance_m - a.distance_m) * t,
                    nearest_point: pt,
                    forward_tangent: seg_dir,
                    lateral_offset_m: horiz_off,
                    segment_index: i,
                };
            }
        }

        best
    }

    /// Interpolates `(position_phys, forward_tangent_phys)` at an exact driveline distance (m).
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
        let a = self.samples[idx];
        let b = self.samples[(idx + 1).min(self.samples.len() - 1)];
        let span = (b.distance_m - a.distance_m).max(1e-5);
        let t = ((dist_m - a.distance_m) / span).clamp(0.0, 1.0);
        let pos = a.position.lerp(b.position, t);
        let fwd = (b.position - a.position)
            .normalize_or(a.tangent.lerp(b.tangent, t).normalize_or(Vec3::NEG_Y));
        Some((pos, fwd))
    }
}
