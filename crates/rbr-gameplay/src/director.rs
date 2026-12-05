//! Clean-room Replay Director spline/keyframe camera engine and atomic INI persistence.
//!
//! Provides deterministic, stateless evaluation of user-authored replay camera cuts:
//! - Centripetal Catmull-Rom (`α = 0.5`) 3D position splines (with exact static tripod hold fast-path)
//! - `TrackCar` (zero-lag car tracking), `Free` (Shoemake Squad quaternion interpolation), and
//!   smoothstep SLERP mixed transitions with roll-aware `up_render`
//! - Fritsch-Carlson monotonic cubic Hermite (PCHIP) interpolation for `fov_deg`, `roll_deg`,
//!   `focus_dist_m` (`0.0` = live car auto-focus), and `dof_strength`
//! - Atomic collision-resistant persistence under `<saves_dir>/director/<stage_slug>_<hash16>.ini`.

use std::fs;
use std::path::{Path, PathBuf};

use glam::{Mat3, Quat, Vec3};
use rbr_formats::ini::{IniDoc, encode_ini_quoted, write_atomic_bytes};
use rbr_formats::replay::ReplayRecording;
use rbr_formats::vfs::ContentFingerprint;

/// Maximum number of keyframes retained in a single [`ReplayDirectorTrack`].
pub const MAX_DIRECTOR_KEYFRAMES: usize = 512;
/// Minimum allowed horizontal camera FOV in degrees.
pub const DIRECTOR_FOV_MIN_DEG: f32 = 15.0;
/// Maximum allowed horizontal camera FOV in degrees.
pub const DIRECTOR_FOV_MAX_DEG: f32 = 115.0;
/// Default horizontal camera FOV in degrees.
pub const DIRECTOR_FOV_DEFAULT_DEG: f32 = 58.0;
/// Maximum absolute camera Dutch-angle roll in degrees.
pub const DIRECTOR_ROLL_MAX_DEG: f32 = 85.0;
/// Minimum manual DOF focus distance in meters (`0.0` denotes live auto-focus on car).
pub const DIRECTOR_FOCUS_MIN_M: f32 = 0.5;
/// Maximum manual DOF focus distance in meters.
pub const DIRECTOR_FOCUS_MAX_M: f32 = 500.0;
/// Default merge window in seconds when upserting a keyframe near an existing timestamp.
pub const DIRECTOR_MERGE_EPS_S: f32 = 0.05;
/// Default selection/deletion proximity tolerance in seconds.
pub const DIRECTOR_SELECT_TOL_S: f32 = 0.15;

/// Target orientation mode for a Replay Director keyframe.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DirectorTargetMode {
    /// Free look direction interpolated smoothly across `Free` keyframes via Squad quaternions.
    Free,
    /// Zero-lag look-at lock onto the car's live render position.
    #[default]
    TrackCar,
}

impl DirectorTargetMode {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Free => "free",
            Self::TrackCar => "track_car",
        }
    }

    #[must_use]
    pub fn parse(raw: &str) -> Self {
        let t = raw.trim();
        if t.eq_ignore_ascii_case("free") {
            Self::Free
        } else {
            Self::TrackCar
        }
    }

    #[must_use]
    pub const fn toggle(self) -> Self {
        match self {
            Self::Free => Self::TrackCar,
            Self::TrackCar => Self::Free,
        }
    }
}

/// Single camera keyframe on a [`ReplayDirectorTrack`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DirectorKeyframe {
    /// Replay timestamp in seconds (`>= 0.0`).
    pub time_s: f32,
    /// Camera eye position in LH Y-up render space.
    pub pos_render: Vec3,
    /// Unit forward look direction in LH Y-up render space (used when `Free` or car target absent).
    pub look_dir: Vec3,
    /// Horizontal field of view in degrees (`15.0..=115.0`).
    pub fov_deg: f32,
    /// Camera Dutch-angle roll in degrees (`-85.0..=85.0`).
    pub roll_deg: f32,
    /// Orientation mode (`TrackCar` vs `Free`).
    pub target_mode: DirectorTargetMode,
    /// Manual focus distance in meters (`0.0` = auto-focus on live car distance; else `0.5..=500.0`).
    pub focus_dist_m: f32,
    /// Optional Depth-of-Field aperture blur strength (`0.0` = OFF .. `1.0` = strong cinematic bokeh).
    pub dof_strength: f32,
}

impl DirectorKeyframe {
    /// Sanitizes all numeric fields (`NaN`/`Inf` -> safe finite defaults, normalized `look_dir`,
    /// clamped ranges).
    #[must_use]
    pub fn sanitized(mut self) -> Self {
        self.time_s = if self.time_s.is_finite() && self.time_s >= 0.0 {
            self.time_s
        } else {
            0.0
        };
        self.pos_render = if self.pos_render.is_finite() {
            // Bound world coordinates to `±1e6 m` (33x larger than any RBR stage) so adversarial
            // INI values like `1e25` cannot overflow `length_squared()` to `Inf -> NaN`.
            self.pos_render.clamp(Vec3::splat(-1.0e6), Vec3::splat(1.0e6))
        } else {
            Vec3::new(0.0, 2.0, 0.0)
        };
        self.look_dir = if self.look_dir.is_finite() && self.look_dir.length_squared() > 1e-10 {
            self.look_dir.normalize()
        } else {
            Vec3::Z
        };
        self.fov_deg = if self.fov_deg.is_finite() {
            self.fov_deg.clamp(DIRECTOR_FOV_MIN_DEG, DIRECTOR_FOV_MAX_DEG)
        } else {
            DIRECTOR_FOV_DEFAULT_DEG
        };
        self.roll_deg = if self.roll_deg.is_finite() {
            self.roll_deg
                .clamp(-DIRECTOR_ROLL_MAX_DEG, DIRECTOR_ROLL_MAX_DEG)
        } else {
            0.0
        };
        self.focus_dist_m = if self.focus_dist_m.is_finite() && self.focus_dist_m > 1e-4 {
            self.focus_dist_m
                .clamp(DIRECTOR_FOCUS_MIN_M, DIRECTOR_FOCUS_MAX_M)
        } else {
            0.0
        };
        self.dof_strength = if self.dof_strength.is_finite() {
            self.dof_strength.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self
    }
}

/// Evaluated camera pose and Depth-of-Field state sampled from a [`ReplayDirectorTrack`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DirectorCameraSample {
    pub eye_render: Vec3,
    pub look_dir: Vec3,
    pub up_render: Vec3,
    pub fov_deg: f32,
    pub roll_deg: f32,
    /// Resolved finite focus distance in meters (`0.5..=500.0`, auto-focus already resolved if car present).
    pub focus_dist_m: f32,
    /// Authored focus setting (`0.0` = auto-focus on live car distance, else manual `0.5..=500.0` m)
    /// so the interactive Director HUD/editor stays synced when scrubbing or jumping keyframes.
    pub authored_focus_dist_m: f32,
    /// Evaluated Depth-of-Field strength (`0.0..=1.0`).
    pub dof_strength: f32,
    /// Dominant target mode at this timestamp (from left bounding keyframe).
    pub target_mode: DirectorTargetMode,
}

/// Ordered sequence of Replay Director camera keyframes bound to a specific replay recording.
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayDirectorTrack {
    pub stage_spec: String,
    pub replay_key: String,
    pub keyframes: Vec<DirectorKeyframe>,
}

impl Default for ReplayDirectorTrack {
    fn default() -> Self {
        Self::new("", "")
    }
}

impl ReplayDirectorTrack {
    /// Creates an empty director track for `stage_spec` and `replay_key`.
    #[must_use]
    pub fn new(stage_spec: impl Into<String>, replay_key: impl Into<String>) -> Self {
        Self {
            stage_spec: normalize_stage_key(&stage_spec.into()),
            replay_key: replay_key.into(),
            keyframes: Vec::new(),
        }
    }

    /// Computes a deterministic 64-bit hex fingerprint key identifying a specific replay recording
    /// across `--replay`, Replays tab, `ghosts.rbz`, and post-stage Watch Replay.
    #[must_use]
    pub fn replay_key_for_recording(rec: &ReplayRecording) -> String {
        let mut buf = Vec::with_capacity(256);
        let stage_norm = normalize_stage_key(&rec.header.stage_spec);
        let car_norm = normalize_stage_key(&rec.header.car_path);
        buf.extend_from_slice(stage_norm.as_bytes());
        buf.push(0);
        buf.extend_from_slice(car_norm.as_bytes());
        buf.push(0);
        buf.extend_from_slice(&(rec.frames.len() as u64).to_le_bytes());
        let dur_ms = (rec.duration_s().max(0.0) * 1000.0).round() as u64;
        buf.extend_from_slice(&dur_ms.to_le_bytes());
        if !rec.frames.is_empty() {
            for idx in [0, rec.frames.len() / 2, rec.frames.len() - 1] {
                let f = &rec.frames[idx];
                for c in f.car_origin_phys {
                    let q = if c.is_finite() {
                        (c * 100.0).round() as i64
                    } else {
                        0
                    };
                    buf.extend_from_slice(&q.to_le_bytes());
                }
            }
        }
        let fp = ContentFingerprint::of_bytes(&buf);
        format!("{:016x}", fp.hash_a)
    }

    /// Computes the collision-resistant persistence path
    /// `<saves_dir>/director/<stage_slug>_<replay_key>.ini`.
    #[must_use]
    pub fn file_path(saves_dir: &Path, stage_spec: &str, replay_key: &str) -> PathBuf {
        let normalized = normalize_stage_key(stage_spec);
        let slug: String = normalized
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() {
                    c.to_ascii_lowercase()
                } else {
                    '_'
                }
            })
            .take(48)
            .collect();
        let slug = if slug.is_empty() {
            "stage".to_string()
        } else {
            slug
        };
        let key_clean: String = replay_key
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-')
            .take(32)
            .collect();
        let key_part = if key_clean.is_empty() {
            format!("{:016x}", ContentFingerprint::of_bytes(normalized.as_bytes()).hash_a)
        } else {
            key_clean
        };
        saves_dir
            .join("director")
            .join(format!("{slug}_{key_part}.ini"))
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.keyframes.is_empty()
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.keyframes.len()
    }

    pub fn clear(&mut self) {
        self.keyframes.clear();
    }

    /// Inserts or updates a keyframe (merging if an existing keyframe lies within `merge_eps_s`),
    /// enforcing strict monotonic timestamps and [`MAX_DIRECTOR_KEYFRAMES`].
    /// Returns the index of the inserted/updated keyframe, or `None` if at capacity without merge.
    pub fn upsert_keyframe(
        &mut self,
        kf: DirectorKeyframe,
        merge_eps_s: f32,
    ) -> Option<usize> {
        let kf = kf.sanitized();
        let eps = if merge_eps_s.is_finite() && merge_eps_s >= 0.0 {
            merge_eps_s
        } else {
            DIRECTOR_MERGE_EPS_S
        };
        if let Some((idx, _)) = self
            .keyframes
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                (a.time_s - kf.time_s)
                    .abs()
                    .total_cmp(&(b.time_s - kf.time_s).abs())
            })
            .filter(|(_, existing)| (existing.time_s - kf.time_s).abs() <= eps)
        {
            self.keyframes[idx] = kf;
            self.normalize_keyframes();
            return self.active_keyframe_index(kf.time_s, eps.max(1e-3));
        }

        if self.keyframes.len() >= MAX_DIRECTOR_KEYFRAMES {
            return None;
        }
        self.keyframes.push(kf);
        self.normalize_keyframes();
        self.active_keyframe_index(kf.time_s, 1e-3)
    }

    /// Removes the nearest keyframe within `tol_s` of `time_s`, returning it if removed.
    pub fn delete_near(&mut self, time_s: f32, tol_s: f32) -> Option<DirectorKeyframe> {
        let idx = self.active_keyframe_index(time_s, tol_s)?;
        Some(self.keyframes.remove(idx))
    }

    /// Returns the index of the nearest keyframe within `tol_s` of `time_s`.
    #[must_use]
    pub fn active_keyframe_index(&self, time_s: f32, tol_s: f32) -> Option<usize> {
        if !time_s.is_finite() || self.keyframes.is_empty() {
            return None;
        }
        let tol = if tol_s.is_finite() && tol_s >= 0.0 {
            tol_s
        } else {
            DIRECTOR_SELECT_TOL_S
        };
        self.keyframes
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                (a.time_s - time_s)
                    .abs()
                    .total_cmp(&(b.time_s - time_s).abs())
            })
            .filter(|(_, k)| (k.time_s - time_s).abs() <= tol)
            .map(|(idx, _)| idx)
    }

    /// Returns the timestamp of the nearest keyframe strictly earlier than `time_s - eps_s`.
    #[must_use]
    pub fn prev_keyframe_time(&self, time_s: f32, eps_s: f32) -> Option<f32> {
        if !time_s.is_finite() || self.keyframes.is_empty() {
            return None;
        }
        let cutoff = time_s - eps_s.max(0.0);
        let idx = self.keyframes.partition_point(|k| k.time_s < cutoff);
        (idx > 0).then(|| self.keyframes[idx - 1].time_s)
    }

    /// Returns the timestamp of the nearest keyframe strictly later than `time_s + eps_s`.
    #[must_use]
    pub fn next_keyframe_time(&self, time_s: f32, eps_s: f32) -> Option<f32> {
        if !time_s.is_finite() || self.keyframes.is_empty() {
            return None;
        }
        let cutoff = time_s + eps_s.max(0.0);
        let idx = self.keyframes.partition_point(|k| k.time_s <= cutoff);
        self.keyframes.get(idx).map(|k| k.time_s)
    }

    /// Evaluates the director track deterministically and statelessly at `time_s`.
    ///
    /// Returns `None` when the track has `0` keyframes.
    #[must_use]
    pub fn evaluate(
        &self,
        time_s: f32,
        car_target_render: Option<Vec3>,
    ) -> Option<DirectorCameraSample> {
        let n = self.keyframes.len();
        if n == 0 {
            return None;
        }
        let t = if time_s.is_finite() { time_s } else { 0.0 };
        let car_target = car_target_render.filter(|v| v.is_finite());

        // Single keyframe or clamped outside [t_0, t_{N-1}]: exact endpoint pose.
        if n == 1 || t <= self.keyframes[0].time_s {
            return Some(evaluate_exact_keyframe(self.keyframes[0], car_target));
        }
        if t >= self.keyframes[n - 1].time_s {
            return Some(evaluate_exact_keyframe(self.keyframes[n - 1], car_target));
        }

        // Segment [i, i + 1] with t_i <= t < t_{i+1}.
        let right_idx = self.keyframes.partition_point(|k| k.time_s <= t);
        let i = right_idx.saturating_sub(1).min(n - 2);
        let k1 = self.keyframes[i];
        let k2 = self.keyframes[i + 1];
        let span = (k2.time_s - k1.time_s).max(1e-6);
        let u = ((t - k1.time_s) / span).clamp(0.0, 1.0);

        // 1. Position: Centripetal Catmull-Rom (`α = 0.5`) with phantom linear reflection at ends.
        let p1 = k1.pos_render;
        let p2 = k2.pos_render;
        let p0 = if i > 0 {
            self.keyframes[i - 1].pos_render
        } else {
            2.0 * p1 - p2
        };
        let p3 = if i + 2 < n {
            self.keyframes[i + 2].pos_render
        } else {
            2.0 * p2 - p1
        };
        let eye_render = eval_centripetal_catmull_rom(p0, p1, p2, p3, u);

        // 2. Orientation: TrackCar / Free (Squad) / Smoothstep SLERP mixed transition.
        let look_dir = match (k1.target_mode, k2.target_mode) {
            (DirectorTargetMode::TrackCar, DirectorTargetMode::TrackCar) => car_target
                .and_then(|c| {
                    let d = c - eye_render;
                    (d.length_squared() > 1e-8).then(|| d.normalize())
                })
                .unwrap_or_else(|| slerp_dir(k1.look_dir, k2.look_dir, u)),
            (DirectorTargetMode::Free, DirectorTargetMode::Free) => {
                let d0 = if i > 0 {
                    self.keyframes[i - 1].look_dir
                } else {
                    k1.look_dir
                };
                let d3 = if i + 2 < n {
                    self.keyframes[i + 2].look_dir
                } else {
                    k2.look_dir
                };
                eval_squad_look_dir(d0, k1.look_dir, k2.look_dir, d3, u)
            }
            (DirectorTargetMode::Free, DirectorTargetMode::TrackCar) => {
                let s = u * u * (3.0 - 2.0 * u);
                let target_dir = car_target
                    .and_then(|c| {
                        let d = c - eye_render;
                        (d.length_squared() > 1e-8).then(|| d.normalize())
                    })
                    .unwrap_or(k2.look_dir);
                slerp_dir(k1.look_dir, target_dir, s)
            }
            (DirectorTargetMode::TrackCar, DirectorTargetMode::Free) => {
                let s = u * u * (3.0 - 2.0 * u);
                let start_dir = car_target
                    .and_then(|c| {
                        let d = c - eye_render;
                        (d.length_squared() > 1e-8).then(|| d.normalize())
                    })
                    .unwrap_or(k1.look_dir);
                slerp_dir(start_dir, k2.look_dir, s)
            }
        };

        // 3. Monotonic Fritsch-Carlson PCHIP scalars (`fov_deg`, `roll_deg`, `focus_dist_m`, `dof_strength`).
        let auto_focus_m = car_target
            .map_or(15.0, |c| (c - eye_render).length())
            .clamp(DIRECTOR_FOCUS_MIN_M, DIRECTOR_FOCUS_MAX_M);
        let fov_deg = eval_pchip_scalar(&self.keyframes, i, t, |k| k.fov_deg)
            .clamp(DIRECTOR_FOV_MIN_DEG, DIRECTOR_FOV_MAX_DEG);
        let roll_deg = eval_pchip_scalar(&self.keyframes, i, t, |k| k.roll_deg)
            .clamp(-DIRECTOR_ROLL_MAX_DEG, DIRECTOR_ROLL_MAX_DEG);
        let focus_dist_m = eval_pchip_scalar(&self.keyframes, i, t, |k| {
            if k.focus_dist_m > 1e-4 {
                k.focus_dist_m
            } else {
                auto_focus_m
            }
        })
        .clamp(DIRECTOR_FOCUS_MIN_M, DIRECTOR_FOCUS_MAX_M);
        let authored_focus_dist_m = if k1.focus_dist_m <= 1e-4 && k2.focus_dist_m <= 1e-4 {
            0.0
        } else if u < 1e-4 {
            k1.focus_dist_m
        } else {
            focus_dist_m
        };
        let dof_strength =
            eval_pchip_scalar(&self.keyframes, i, t, |k| k.dof_strength).clamp(0.0, 1.0);

        let up_render = rolled_up_vector(look_dir, roll_deg);

        Some(DirectorCameraSample {
            eye_render,
            look_dir,
            up_render,
            fov_deg,
            roll_deg,
            focus_dist_m,
            authored_focus_dist_m,
            dof_strength,
            target_mode: k1.target_mode,
        })
    }

    /// Serializes this track to clean human-readable INI text.
    #[must_use]
    pub fn to_ini_string(&self) -> String {
        let mut out = String::with_capacity(128 + self.keyframes.len() * 160);
        out.push_str("[META]\n");
        out.push_str("version=1\n");
        out.push_str(&format!(
            "stage_spec={}\n",
            encode_ini_quoted(&normalize_stage_key(&self.stage_spec))
        ));
        out.push_str(&format!(
            "replay_key={}\n",
            encode_ini_quoted(self.replay_key.trim())
        ));
        out.push_str(&format!("count={}\n", self.keyframes.len()));
        for (idx, kf) in self.keyframes.iter().enumerate() {
            let k = kf.sanitized();
            out.push_str(&format!(
                "\n[KF{idx}]\ntime_s={:.6}\npos={:.6},{:.6},{:.6}\nlook={:.6},{:.6},{:.6}\nfov_deg={:.4}\nroll_deg={:.4}\ntarget_mode={}\nfocus_dist_m={:.4}\ndof_strength={:.4}\n",
                k.time_s,
                k.pos_render.x,
                k.pos_render.y,
                k.pos_render.z,
                k.look_dir.x,
                k.look_dir.y,
                k.look_dir.z,
                k.fov_deg,
                k.roll_deg,
                k.target_mode.as_str(),
                k.focus_dist_m,
                k.dof_strength,
            ));
        }
        out
    }

    /// Parses a director track INI payload with full sanitization, timestamp sorting/deduplication,
    /// and [`MAX_DIRECTOR_KEYFRAMES`] capping.
    #[must_use]
    pub fn from_ini_bytes(bytes: &[u8]) -> Self {
        let doc = IniDoc::parse_utf8_or_latin1(bytes);
        let stage_spec = doc
            .section("META")
            .and_then(|s| s.get_unescaped("stage_spec"))
            .map(|s| normalize_stage_key(&s))
            .unwrap_or_default();
        let replay_key = doc
            .section("META")
            .and_then(|s| s.get_unescaped("replay_key"))
            .map(|s| s.trim().to_string())
            .unwrap_or_default();

        // Sort `[KF<N>]` sections numerically by `<N>` rather than lexicographically so
        // latest-wins duplicate-timestamp deduplication stays order-preserving past KF9.
        let mut kf_sections: Vec<(usize, _)> = doc
            .sections()
            .filter_map(|sec| {
                let lower = sec.name.to_ascii_lowercase();
                let rest = lower.strip_prefix("kf")?;
                if rest.is_empty() || !rest.chars().all(|c| c.is_ascii_digit()) {
                    return None;
                }
                let idx = rest.parse::<usize>().ok()?;
                Some((idx, sec))
            })
            .collect();
        kf_sections.sort_by_key(|(idx, _)| *idx);

        let mut keyframes = Vec::new();
        for (_, sec) in kf_sections {
            let Some(time_s) = sec.get_f32("time_s").filter(|v| v.is_finite() && *v >= 0.0) else {
                continue;
            };
            let pos_render = sec
                .get_unquoted("pos")
                .and_then(parse_vec3_csv)
                .unwrap_or(Vec3::new(0.0, 2.0, 0.0));
            let look_dir = sec
                .get_unquoted("look")
                .and_then(parse_vec3_csv)
                .unwrap_or(Vec3::Z);
            let fov_deg = sec.get_f32("fov_deg").unwrap_or(DIRECTOR_FOV_DEFAULT_DEG);
            let roll_deg = sec.get_f32("roll_deg").unwrap_or(0.0);
            let target_mode = sec
                .get_unquoted("target_mode")
                .map_or(DirectorTargetMode::TrackCar, DirectorTargetMode::parse);
            let focus_dist_m = sec.get_f32("focus_dist_m").unwrap_or(0.0);
            let dof_strength = sec.get_f32("dof_strength").unwrap_or(0.0);

            keyframes.push(
                DirectorKeyframe {
                    time_s,
                    pos_render,
                    look_dir,
                    fov_deg,
                    roll_deg,
                    target_mode,
                    focus_dist_m,
                    dof_strength,
                }
                .sanitized(),
            );
        }

        let mut track = Self {
            stage_spec,
            replay_key,
            keyframes,
        };
        track.normalize_keyframes();
        track
    }

    /// Atomically persists this track under `<saves_dir>/director/<slug>_<replay_key>.ini`
    /// (`0` lingering temporary files).
    pub fn save_atomic(&self, saves_dir: &Path) -> std::io::Result<PathBuf> {
        let path = Self::file_path(saves_dir, &self.stage_spec, &self.replay_key);
        let text = self.to_ini_string();
        write_atomic_bytes(&path, text.as_bytes())?;
        Ok(path)
    }

    /// Loads a previously saved director track from `<saves_dir>/director/<slug>_<replay_key>.ini`,
    /// returning `Ok(None)` if no file exists yet.
    pub fn load_for_replay(
        saves_dir: &Path,
        stage_spec: &str,
        replay_key: &str,
    ) -> std::io::Result<Option<Self>> {
        let path = Self::file_path(saves_dir, stage_spec, replay_key);
        if !path.is_file() {
            return Ok(None);
        }
        let bytes = fs::read(&path)?;
        let mut track = Self::from_ini_bytes(&bytes);
        if track.stage_spec.is_empty() {
            track.stage_spec = normalize_stage_key(stage_spec);
        }
        if track.replay_key.is_empty() {
            track.replay_key = replay_key.to_string();
        }
        Ok(Some(track))
    }

    fn normalize_keyframes(&mut self) {
        for kf in &mut self.keyframes {
            *kf = kf.sanitized();
        }
        self.keyframes.sort_by(|a, b| a.time_s.total_cmp(&b.time_s));
        // Deduplicate near-identical timestamps (keep latest entry at equal timestamp).
        let mut dedup: Vec<DirectorKeyframe> = Vec::with_capacity(self.keyframes.len());
        for kf in self.keyframes.drain(..) {
            if let Some(last) = dedup.last_mut()
                && (kf.time_s - last.time_s).abs() < 1e-4
            {
                *last = kf;
            } else {
                dedup.push(kf);
            }
        }
        if dedup.len() > MAX_DIRECTOR_KEYFRAMES {
            dedup.truncate(MAX_DIRECTOR_KEYFRAMES);
        }
        self.keyframes = dedup;
    }
}

/// Computes the LH Y-up camera `up` vector rotated by `roll_deg` around `look_dir`
/// (sign matching `Camera::look_at_with_up`: positive roll tilts horizon counter-clockwise).
#[must_use]
pub fn rolled_up_vector(look_dir: Vec3, roll_deg: f32) -> Vec3 {
    let fwd = if look_dir.is_finite() && look_dir.length_squared() > 1e-10 {
        look_dir.normalize()
    } else {
        Vec3::Z
    };
    let mut base_right = Vec3::Y.cross(fwd);
    if base_right.length_squared() < 1e-6 {
        base_right = Vec3::X.cross(fwd);
    }
    base_right = base_right.normalize_or(Vec3::X);
    let base_up = fwd.cross(base_right).normalize_or(Vec3::Y);
    let roll = if roll_deg.is_finite() {
        roll_deg
            .clamp(-DIRECTOR_ROLL_MAX_DEG, DIRECTOR_ROLL_MAX_DEG)
            .to_radians()
    } else {
        0.0
    };
    (base_up * roll.cos() + base_right * roll.sin()).normalize_or(Vec3::Y)
}

fn evaluate_exact_keyframe(
    kf: DirectorKeyframe,
    car_target: Option<Vec3>,
) -> DirectorCameraSample {
    let eye_render = kf.pos_render;
    let look_dir = match kf.target_mode {
        DirectorTargetMode::TrackCar => car_target
            .and_then(|c| {
                let d = c - eye_render;
                (d.length_squared() > 1e-8).then(|| d.normalize())
            })
            .unwrap_or(kf.look_dir),
        DirectorTargetMode::Free => kf.look_dir,
    };
    let focus_dist_m = if kf.focus_dist_m > 1e-4 {
        kf.focus_dist_m
            .clamp(DIRECTOR_FOCUS_MIN_M, DIRECTOR_FOCUS_MAX_M)
    } else {
        car_target
            .map_or(15.0, |c| (c - eye_render).length())
            .clamp(DIRECTOR_FOCUS_MIN_M, DIRECTOR_FOCUS_MAX_M)
    };
    DirectorCameraSample {
        eye_render,
        look_dir,
        up_render: rolled_up_vector(look_dir, kf.roll_deg),
        fov_deg: kf.fov_deg,
        roll_deg: kf.roll_deg,
        focus_dist_m,
        authored_focus_dist_m: kf.focus_dist_m,
        dof_strength: kf.dof_strength,
        target_mode: kf.target_mode,
    }
}

/// Origin-shifted Barry-Goldman Centripetal Catmull-Rom (`α = 0.5`) with exact zero-drift tripod
/// fast-path and exact coincident-endpoint limits (`p0 == p1` or `p2 == p3`) to eliminate `f32`
/// catastrophic cancellation at large world coordinates (`~5000 m`).
fn eval_centripetal_catmull_rom(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, u: f32) -> Vec3 {
    let q0 = p0 - p1;
    let q2 = p2 - p1;
    let q3 = p3 - p1;
    let d12_sq = q2.length_squared();
    if !d12_sq.is_finite() || d12_sq < 1e-10 {
        let lin = p1.lerp(p2, u);
        return if lin.is_finite() { lin } else { p1 };
    }
    let d01_sq = q0.length_squared();
    let d23_sq = (q3 - q2).length_squared();
    let dt01 = if d01_sq.is_finite() && d01_sq > 1e-10 {
        d01_sq.sqrt().sqrt()
    } else {
        0.0
    };
    let dt12 = d12_sq.sqrt().sqrt().max(1e-4);
    let dt23 = if d23_sq.is_finite() && d23_sq > 1e-10 {
        d23_sq.sqrt().sqrt()
    } else {
        0.0
    };

    let t0 = 0.0f32;
    let t1 = dt01;
    let t2 = t1 + dt12;
    let t3 = t2 + dt23;
    let t = t1 + u * (t2 - t1);

    // Exact Barry-Goldman limit when `p0 == p1` (`a1 = q1 = 0`) or `p2 == p3` (`a3 = q2`),
    // avoiding `1e-4` knot clamping that otherwise blows up `f32` roundoff by `~15,800x`.
    let a1 = if dt01 > 0.0 {
        q0 * ((t1 - t) / dt01)
    } else {
        Vec3::ZERO
    };
    let a2 = q2 * u;
    let a3 = if dt23 > 0.0 {
        q2 * ((t3 - t) / dt23) + q3 * ((t - t2) / dt23)
    } else {
        q2
    };

    let b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
    let b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));
    let offset = b1 * ((t2 - t) / dt12) + b2 * ((t - t1) / dt12);
    let out = p1 + offset;
    if out.is_finite() {
        out
    } else {
        let lin = p1.lerp(p2, u);
        if lin.is_finite() { lin } else { p1 }
    }
}

fn look_dir_to_quat(dir: Vec3) -> Quat {
    let fwd = dir.normalize_or(Vec3::Z);
    let mut right = Vec3::Y.cross(fwd);
    if right.length_squared() < 1e-6 {
        right = Vec3::X.cross(fwd);
    }
    right = right.normalize_or(Vec3::X);
    let up = fwd.cross(right).normalize_or(Vec3::Y);
    Quat::from_mat3(&Mat3::from_cols(right, up, fwd)).normalize()
}

fn quat_log_pure(q: Quat) -> Vec3 {
    let qn = q.normalize();
    let v = Vec3::new(qn.x, qn.y, qn.z);
    let sin_half = v.length();
    if sin_half < 1e-6 {
        Vec3::ZERO
    } else {
        let half_angle = sin_half.atan2(qn.w.clamp(-1.0, 1.0));
        v * (half_angle / sin_half)
    }
}

fn quat_exp_pure(v: Vec3) -> Quat {
    let theta = v.length();
    if theta < 1e-6 {
        Quat::IDENTITY
    } else {
        let s = theta.sin() / theta;
        Quat::from_xyzw(v.x * s, v.y * s, v.z * s, theta.cos()).normalize()
    }
}

fn squad_inner_quad(q_prev: Quat, q_cur: Quat, q_next: Quat) -> Quat {
    let inv = q_cur.conjugate();
    let mut r_next = inv * q_next;
    if r_next.w < 0.0 {
        r_next = -r_next;
    }
    let mut r_prev = inv * q_prev;
    if r_prev.w < 0.0 {
        r_prev = -r_prev;
    }
    let avg = -0.25 * (quat_log_pure(r_next) + quat_log_pure(r_prev));
    (q_cur * quat_exp_pure(avg)).normalize()
}

/// C1-continuous Shoemake Squad orientation interpolation across 4 look directions.
fn eval_squad_look_dir(d0: Vec3, d1: Vec3, d2: Vec3, d3: Vec3, u: f32) -> Vec3 {
    let q0 = look_dir_to_quat(d0);
    let mut q1 = look_dir_to_quat(d1);
    if q0.dot(q1) < 0.0 {
        q1 = -q1;
    }
    let mut q2 = look_dir_to_quat(d2);
    if q1.dot(q2) < 0.0 {
        q2 = -q2;
    }
    let mut q3 = look_dir_to_quat(d3);
    if q2.dot(q3) < 0.0 {
        q3 = -q3;
    }

    let s1 = squad_inner_quad(q0, q1, q2);
    let s2 = squad_inner_quad(q1, q2, q3);
    let slerp_q = q1.slerp(q2, u);
    let mut s2_aligned = s2;
    if s1.dot(s2_aligned) < 0.0 {
        s2_aligned = -s2_aligned;
    }
    let mut slerp_s = s1.slerp(s2_aligned, u);
    if slerp_q.dot(slerp_s) < 0.0 {
        slerp_s = -slerp_s;
    }
    let q = slerp_q.slerp(slerp_s, 2.0 * u * (1.0 - u));
    (q * Vec3::Z).normalize_or(d1.normalize_or(Vec3::Z))
}

fn slerp_dir(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    let qa = look_dir_to_quat(a);
    let mut qb = look_dir_to_quat(b);
    if qa.dot(qb) < 0.0 {
        qb = -qb;
    }
    let q = qa.slerp(qb, t.clamp(0.0, 1.0));
    (q * Vec3::Z).normalize_or(a.normalize_or(Vec3::Z))
}

/// Evaluates a Fritsch-Carlson monotonic cubic Hermite (PCHIP) spline at time `t` on segment `[i, i+1]`.
/// Strictly shape-preserving: zero overshoot/undershoot on monotonic or plateau data.
fn eval_pchip_scalar(
    kfs: &[DirectorKeyframe],
    i: usize,
    t: f32,
    val_fn: impl Fn(&DirectorKeyframe) -> f32,
) -> f32 {
    let n = kfs.len();
    let y1 = val_fn(&kfs[i]);
    let y2 = val_fn(&kfs[i + 1]);
    let h = (kfs[i + 1].time_s - kfs[i].time_s).max(1e-6);
    if n == 2 {
        let u = ((t - kfs[i].time_s) / h).clamp(0.0, 1.0);
        return y1 + (y2 - y1) * u;
    }

    let slope = |k: usize| -> (f32, f32) {
        let hk = (kfs[k + 1].time_s - kfs[k].time_s).max(1e-6);
        let dk = (val_fn(&kfs[k + 1]) - val_fn(&kfs[k])) / hk;
        (hk, dk)
    };

    let tangent_at = |k: usize| -> f32 {
        if k == 0 {
            let (h0, d0) = slope(0);
            let (h1, d1) = slope(1);
            let mut m = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
            if m.signum() != d0.signum() || d0 == 0.0 {
                m = 0.0;
            } else if d0.signum() != d1.signum() && m.abs() > 3.0 * d0.abs() {
                m = 3.0 * d0;
            }
            m
        } else if k + 1 == n {
            let (hm1, dm1) = slope(n - 2);
            let (hm2, dm2) = slope(n - 3);
            let mut m = ((2.0 * hm1 + hm2) * dm1 - hm1 * dm2) / (hm1 + hm2);
            if m.signum() != dm1.signum() || dm1 == 0.0 {
                m = 0.0;
            } else if dm1.signum() != dm2.signum() && m.abs() > 3.0 * dm1.abs() {
                m = 3.0 * dm1;
            }
            m
        } else {
            let (h_prev, d_prev) = slope(k - 1);
            let (h_next, d_next) = slope(k);
            if d_prev * d_next <= 0.0 {
                0.0
            } else {
                let w1 = 2.0 * h_next + h_prev;
                let w2 = h_next + 2.0 * h_prev;
                (w1 + w2) / (w1 / d_prev + w2 / d_next)
            }
        }
    };

    let m1 = tangent_at(i);
    let m2 = tangent_at(i + 1);
    let u = ((t - kfs[i].time_s) / h).clamp(0.0, 1.0);
    let u2 = u * u;
    let u3 = u2 * u;
    let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    let h10 = u3 - 2.0 * u2 + u;
    let h01 = -2.0 * u3 + 3.0 * u2;
    let h11 = u3 - u2;
    h00 * y1 + h10 * h * m1 + h01 * y2 + h11 * h * m2
}

fn normalize_stage_key(stage_spec: &str) -> String {
    stage_spec
        .trim()
        .replace('\\', "/")
        .trim_matches('/')
        .to_string()
}

fn parse_vec3_csv(raw: &str) -> Option<Vec3> {
    let mut parts = raw.split(',');
    let x = parts.next()?.trim().parse::<f32>().ok()?;
    let y = parts.next()?.trim().parse::<f32>().ok()?;
    let z = parts.next()?.trim().parse::<f32>().ok()?;
    let v = Vec3::new(x, y, z);
    v.is_finite().then_some(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::replay::{ReplayFrame, ReplayHeader};

    #[allow(clippy::too_many_arguments)]
    fn kf(
        time_s: f32,
        pos: Vec3,
        look: Vec3,
        fov: f32,
        roll: f32,
        mode: DirectorTargetMode,
        focus: f32,
        dof: f32,
    ) -> DirectorKeyframe {
        DirectorKeyframe {
            time_s,
            pos_render: pos,
            look_dir: look,
            fov_deg: fov,
            roll_deg: roll,
            target_mode: mode,
            focus_dist_m: focus,
            dof_strength: dof,
        }
    }

    #[test]
    fn director_catmull_rom_c1_smoothness_and_zero_overshoot() {
        let mut track = ReplayDirectorTrack::new("Maps/track-41_O", "deadbeef");
        // Sharp corner + non-uniform spacing + static tripod hold [3.0..5.0] + moving tail.
        let pts = [
            kf(0.0, Vec3::new(0.0, 2.0, 0.0), Vec3::Z, 50.0, 0.0, DirectorTargetMode::Free, 10.0, 0.0),
            kf(1.0, Vec3::new(0.0, 2.5, 12.0), Vec3::new(1.0, 0.0, 1.0), 60.0, 10.0, DirectorTargetMode::Free, 20.0, 0.5),
            kf(3.0, Vec3::new(14.0, 4.0, 12.0), Vec3::X, 60.0, 10.0, DirectorTargetMode::Free, 20.0, 0.5),
            kf(5.0, Vec3::new(14.0, 4.0, 12.0), Vec3::X, 60.0, 10.0, DirectorTargetMode::Free, 20.0, 0.5),
            kf(6.5, Vec3::new(22.0, 3.0, 20.0), Vec3::Z, 75.0, -15.0, DirectorTargetMode::Free, 35.0, 1.0),
        ];
        for p in pts {
            assert!(track.upsert_keyframe(p, DIRECTOR_MERGE_EPS_S).is_some());
        }

        // Exact knot interpolation.
        for p in pts {
            let s = track.evaluate(p.time_s, None).unwrap();
            assert!((s.eye_render - p.pos_render).length() < 1e-4, "knot pos mismatch at t={}", p.time_s);
            assert!((s.fov_deg - p.fov_deg).abs() < 1e-3);
            assert!((s.dof_strength - p.dof_strength).abs() < 1e-4);
        }

        // Static tripod hold [3.0..5.0] has exact zero positional drift & zero PCHIP bounce.
        for step in 0..=20 {
            let t = 3.0 + 2.0 * (step as f32 / 20.0);
            let s = track.evaluate(t, None).unwrap();
            assert!((s.eye_render - Vec3::new(14.0, 4.0, 12.0)).length() < 1e-5);
            assert!((s.fov_deg - 60.0).abs() < 1e-4);
            assert!((s.dof_strength - 0.5).abs() < 1e-4);
        }

        // Geometric unit-tangent continuity across interior moving knot t = 1.0.
        let eps = 1e-3f32;
        let p_mid = track.evaluate(1.0, None).unwrap().eye_render;
        let v_left = (p_mid - track.evaluate(1.0 - eps, None).unwrap().eye_render).normalize();
        let v_right = (track.evaluate(1.0 + eps, None).unwrap().eye_render - p_mid).normalize();
        assert!(
            v_left.dot(v_right) > 0.999,
            "tangent discontinuity across knot t=1.0: dot={}",
            v_left.dot(v_right)
        );

        // Monotonic PCHIP never overshoots or undershoots dof_strength / fov_deg across entire span.
        for i in 0..=130 {
            let t = i as f32 * 0.05;
            let s = track.evaluate(t, None).unwrap();
            assert!(s.dof_strength >= 0.0 && s.dof_strength <= 1.0);
            assert!(s.fov_deg >= 50.0 - 1e-4 && s.fov_deg <= 75.0 + 1e-4);
            if t <= 5.0 {
                assert!(s.dof_strength <= 0.5 + 1e-4, "dof overshot plateau at t={t}: {}", s.dof_strength);
            }
        }
    }

    #[test]
    fn director_endpoint_clamping_and_scrub_reverse_determinism() {
        let mut track = ReplayDirectorTrack::new("Maps/track-41_O", "abc");
        assert!(track.evaluate(1.0, None).is_none());

        let k0 = kf(2.0, Vec3::new(1.0, 2.0, 3.0), Vec3::Z, 55.0, 5.0, DirectorTargetMode::TrackCar, 0.0, 0.4);
        track.upsert_keyframe(k0, 0.05);
        let car = Vec3::new(1.0, 2.0, 15.0);
        assert_eq!(track.evaluate(0.0, Some(car)), track.evaluate(2.0, Some(car)));
        assert_eq!(track.evaluate(99.0, Some(car)), track.evaluate(2.0, Some(car)));

        track.upsert_keyframe(
            kf(6.0, Vec3::new(8.0, 3.0, 18.0), Vec3::NEG_X, 68.0, -12.0, DirectorTargetMode::Free, 25.0, 0.8),
            0.05,
        );
        // Clamp before t_0 and after t_last.
        assert_eq!(track.evaluate(-5.0, Some(car)), track.evaluate(2.0, Some(car)));
        assert_eq!(track.evaluate(42.0, Some(car)), track.evaluate(6.0, Some(car)));

        // Forward -> reverse -> random seek produces bit-identical DirectorCameraSample.
        let times = [2.0, 2.75, 3.5, 4.25, 5.1, 6.0];
        let fwd: Vec<_> = times.iter().map(|&t| track.evaluate(t, Some(car)).unwrap()).collect();
        let rev: Vec<_> = times.iter().rev().map(|&t| track.evaluate(t, Some(car)).unwrap()).collect();
        for (a, b) in fwd.iter().zip(rev.iter().rev()) {
            assert_eq!(a, b, "evaluation must be stateless and direction-independent");
        }
    }

    #[test]
    fn director_track_car_free_and_mixed_transition() {
        let car = Vec3::new(10.0, 1.0, 20.0);

        // 1. TrackCar -> TrackCar locks exact line-of-sight and auto-focuses car distance.
        let mut trk = ReplayDirectorTrack::new("Maps/track-41_O", "k1");
        trk.upsert_keyframe(kf(0.0, Vec3::new(0.0, 3.0, 0.0), Vec3::Z, 60.0, 0.0, DirectorTargetMode::TrackCar, 0.0, 0.6), 0.05);
        trk.upsert_keyframe(kf(4.0, Vec3::new(20.0, 3.0, 0.0), Vec3::Z, 60.0, 0.0, DirectorTargetMode::TrackCar, 0.0, 0.6), 0.05);
        let mid = trk.evaluate(2.0, Some(car)).unwrap();
        let expected_dir = (car - mid.eye_render).normalize();
        assert!(mid.look_dir.dot(expected_dir) > 0.99999);
        assert!((mid.focus_dist_m - (car - mid.eye_render).length()).abs() < 1e-3);

        // 2. Free -> Free across >90° yaw turn with ±45° roll (no gimbal flip).
        let mut free_trk = ReplayDirectorTrack::new("Maps/track-41_O", "k2");
        free_trk.upsert_keyframe(kf(0.0, Vec3::ZERO, Vec3::Z, 60.0, -45.0, DirectorTargetMode::Free, 10.0, 0.0), 0.05);
        free_trk.upsert_keyframe(kf(2.0, Vec3::new(0.0, 0.0, 5.0), Vec3::new(1.0, 0.0, -0.5).normalize(), 60.0, 45.0, DirectorTargetMode::Free, 10.0, 0.0), 0.05);
        let s0 = free_trk.evaluate(0.0, None).unwrap();
        let sm = free_trk.evaluate(1.0, None).unwrap();
        let s1 = free_trk.evaluate(2.0, None).unwrap();
        assert!((s0.up_render.dot(Vec3::Y) - 45.0f32.to_radians().cos()).abs() < 1e-3);
        assert!(sm.look_dir.is_finite() && (sm.look_dir.length() - 1.0).abs() < 1e-4);
        assert!((s1.up_render.dot(Vec3::Y) - 45.0f32.to_radians().cos()).abs() < 1e-3);

        // 3. Mixed Free -> TrackCar has exact endpoints and smooth midpoint blend.
        let mut mix = ReplayDirectorTrack::new("Maps/track-41_O", "k3");
        mix.upsert_keyframe(kf(0.0, Vec3::ZERO, Vec3::NEG_X, 60.0, 0.0, DirectorTargetMode::Free, 10.0, 0.0), 0.05);
        mix.upsert_keyframe(kf(2.0, Vec3::new(0.0, 2.0, 5.0), Vec3::Z, 60.0, 0.0, DirectorTargetMode::TrackCar, 0.0, 0.5), 0.05);
        let m0 = mix.evaluate(0.0, Some(car)).unwrap();
        let mm = mix.evaluate(1.0, Some(car)).unwrap();
        let m1 = mix.evaluate(2.0, Some(car)).unwrap();
        assert!(m0.look_dir.dot(Vec3::NEG_X) > 0.9999);
        assert!(m1.look_dir.dot((car - m1.eye_render).normalize()) > 0.9999);
        assert!(mm.look_dir.dot(Vec3::NEG_X) < 0.95 && mm.look_dir.dot((car - mm.eye_render).normalize()) < 0.95);
    }

    #[test]
    fn director_adversarial_sanitization_and_atomic_persistence() {
        let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/test_director_persist");
        let _ = fs::remove_dir_all(&out_dir);

        // Two distinct replays on the same stage must produce collision-free distinct file paths.
        let make_rec = |x0: f32| ReplayRecording {
            header: ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "XSARA".to_string(),
                stage_time_s: 5.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
                stage_condition: None,
                stage_wear: None,
            },
            frames: vec![ReplayFrame {
                time_s: 0.0,
                car_origin_phys: [x0, 0.0, 0.0],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 0.0,
                engine_rpm: 1000.0,
                gear_idx: 2,
                surface_id: 0,
                flags: 0,
                throttle: 0.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            }],
        };
        let key_a = ReplayDirectorTrack::replay_key_for_recording(&make_rec(10.0));
        let key_b = ReplayDirectorTrack::replay_key_for_recording(&make_rec(50.0));
        assert_ne!(key_a, key_b);
        assert_ne!(
            ReplayDirectorTrack::file_path(&out_dir, "Maps/track-41_O", &key_a),
            ReplayDirectorTrack::file_path(&out_dir, "Maps/track-41_O", &key_b),
        );

        // Adversarial INI with NaN/Inf, unsorted/duplicate timestamps, extreme ranges, and >512 entries.
        let mut dirty_ini = String::from("[META]\nstage_spec=Maps/track-41_O\nreplay_key=dirty\n");
        dirty_ini.push_str(
            "[KF0]\ntime_s=NaN\npos=1,2,3\n\
             [KF1]\ntime_s=-5.0\npos=1,2,3\n\
             [KF2]\ntime_s=4.0\npos=NaN,Inf,0\nlook=0,0,0\nfov_deg=999\nroll_deg=-500\nfocus_dist_m=-10\ndof_strength=4.2\n\
             [KF3]\ntime_s=1.0\npos=2,3,4\nlook=0,0,1\nfov_deg=5\nroll_deg=200\ntarget_mode=free\nfocus_dist_m=9999\ndof_strength=-2\n\
             [KF4]\ntime_s=1.0\npos=5,6,7\nlook=1,0,0\nfov_deg=62\nroll_deg=15\ntarget_mode=track_car\nfocus_dist_m=12\ndof_strength=0.45\n",
        );
        for k in 5..540 {
            dirty_ini.push_str(&format!(
                "[KF{k}]\ntime_s={:.2}\npos={k},2,3\nlook=0,0,1\n",
                10.0 + k as f32 * 0.1
            ));
        }
        let parsed = ReplayDirectorTrack::from_ini_bytes(dirty_ini.as_bytes());
        assert_eq!(parsed.len(), MAX_DIRECTOR_KEYFRAMES);
        assert!((parsed.keyframes[0].time_s - 1.0).abs() < 1e-5);
        assert_eq!(parsed.keyframes[0].pos_render, Vec3::new(5.0, 6.0, 7.0)); // latest duplicate wins
        assert!((parsed.keyframes[1].time_s - 4.0).abs() < 1e-5);
        assert!(parsed.keyframes[1].pos_render.is_finite());
        assert!((parsed.keyframes[1].fov_deg - DIRECTOR_FOV_MAX_DEG).abs() < 1e-4);
        assert!((parsed.keyframes[1].roll_deg + DIRECTOR_ROLL_MAX_DEG).abs() < 1e-4);
        assert_eq!(parsed.keyframes[1].focus_dist_m, 0.0);
        assert!((parsed.keyframes[1].dof_strength - 1.0).abs() < 1e-4);

        // Atomic save + zero lingering .tmp files + lossless reload round-trip.
        let mut clean = ReplayDirectorTrack::new("Maps/track-41_O", key_a.clone());
        clean.upsert_keyframe(kf(0.5, Vec3::new(1.0, 2.0, 3.0), Vec3::Z, 58.0, -7.5, DirectorTargetMode::TrackCar, 0.0, 0.35), 0.05);
        clean.upsert_keyframe(kf(3.25, Vec3::new(9.0, 4.0, 12.0), Vec3::NEG_X, 72.0, 14.0, DirectorTargetMode::Free, 18.5, 0.75), 0.05);
        let saved_path = clean.save_atomic(&out_dir).expect("atomic save");
        assert!(saved_path.is_file());
        let director_dir = out_dir.join("director");
        for entry in fs::read_dir(&director_dir).unwrap().flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            assert!(!name.contains(".tmp"), "lingering temp file found: {name}");
        }
        let reloaded = ReplayDirectorTrack::load_for_replay(&out_dir, "Maps/track-41_O", &key_a)
            .expect("reload")
            .expect("some track");
        assert_eq!(reloaded.len(), 2);
        assert!((reloaded.keyframes[0].time_s - 0.5).abs() < 1e-4);
        assert!((reloaded.keyframes[1].focus_dist_m - 18.5).abs() < 1e-3);
        assert_eq!(reloaded.keyframes[1].target_mode, DirectorTargetMode::Free);

        let _ = fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn audit_b_v1_v6_tripod_exit_precision_at_5000m_huge_coord_clamp_and_authored_focus() {
        // V-1a: Entering/exiting a static tripod hold (`p0 == p1`, `p1 != p2`) at ~5000 m stage
        // coordinates must be smooth to sub-millimeter precision (eliminating the ±2.25 m f32
        // catastrophic cancellation jitter).
        let p_hold = Vec3::new(5000.0, 120.0, 5000.0);
        let p_end = Vec3::new(5010.0, 120.0, 5000.0);
        let p_after = Vec3::new(5020.0, 120.0, 5000.0);
        let mut prev_x = p_hold.x;
        for step in 1..=20 {
            let u = step as f32 / 20.0;
            let pt = eval_centripetal_catmull_rom(p_hold, p_hold, p_end, p_after, u);
            assert!(pt.is_finite());
            assert!(
                pt.x >= prev_x - 1e-4 && pt.x <= p_end.x + 1e-4,
                "V-1: tripod exit must be monotonic without jitter (u={u}, x={}, prev={prev_x})",
                pt.x
            );
            assert!((pt.y - 120.0).abs() < 1e-3 && (pt.z - 5000.0).abs() < 1e-3);
            prev_x = pt.x;
        }
        // Reverse: arriving into a static tripod hold (`p2 == p3`, `p1 != p2`).
        let mut prev_x2 = p_hold.x;
        for step in 1..=20 {
            let u = step as f32 / 20.0;
            let pt = eval_centripetal_catmull_rom(
                Vec3::new(4990.0, 120.0, 5000.0),
                p_hold,
                p_end,
                p_end,
                u,
            );
            assert!(pt.is_finite());
            assert!(pt.x >= prev_x2 - 1e-4 && pt.x <= p_end.x + 1e-4);
            assert!((pt.y - 120.0).abs() < 1e-3 && (pt.z - 5000.0).abs() < 1e-3);
            prev_x2 = pt.x;
        }

        // V-1b: Adversarial huge finite INI coords (`1e25`) clamp cleanly and never produce NaN.
        let huge_ini = "[META]\nstage_spec=test\nreplay_key=huge\n\
            [KF0]\ntime_s=0.0\npos=1e25,0,0\nlook=0,0,1\n\
            [KF1]\ntime_s=2.0\npos=-1e25,0,0\nlook=0,0,1\n";
        let track = ReplayDirectorTrack::from_ini_bytes(huge_ini.as_bytes());
        let sample = track.evaluate(1.0, Some(Vec3::ZERO)).expect("sample");
        assert!(sample.eye_render.is_finite() && sample.look_dir.is_finite());

        // V-6: `authored_focus_dist_m` preserves `0.0` (auto-focus) vs manual `45.0 m` distinctly
        // from resolved `focus_dist_m`.
        let mut tr = ReplayDirectorTrack::new("stage", "k");
        tr.upsert_keyframe(
            kf(1.0, Vec3::ZERO, Vec3::Z, 60.0, 0.0, DirectorTargetMode::TrackCar, 0.0, 0.5),
            0.05,
        );
        tr.upsert_keyframe(
            kf(3.0, Vec3::new(0.0, 2.0, 10.0), Vec3::Z, 60.0, 0.0, DirectorTargetMode::Free, 45.0, 0.5),
            0.05,
        );
        let s_auto = tr.evaluate(1.0, Some(Vec3::new(0.0, 0.0, 20.0))).unwrap();
        assert_eq!(s_auto.authored_focus_dist_m, 0.0);
        assert!((s_auto.focus_dist_m - 20.0).abs() < 1e-3);
        let s_man = tr.evaluate(3.0, Some(Vec3::new(0.0, 0.0, 20.0))).unwrap();
        assert!((s_man.authored_focus_dist_m - 45.0).abs() < 1e-3);
        assert!((s_man.focus_dist_m - 45.0).abs() < 1e-3);

        // V-11: Quoted stage_spec/replay_key with `;` round-trip losslessly, and numeric KF section
        // sorting ensures `[KF10]` beats `[KF3]` on duplicate timestamp instead of lexicographical order.
        let mut tr_meta = ReplayDirectorTrack::new("Maps/stage;demo", "key;semi");
        tr_meta.upsert_keyframe(
            kf(1.0, Vec3::new(1.0, 2.0, 3.0), Vec3::Z, 60.0, 0.0, DirectorTargetMode::Free, 0.0, 0.0),
            0.05,
        );
        let rt_meta = ReplayDirectorTrack::from_ini_bytes(tr_meta.to_ini_string().as_bytes());
        assert_eq!(rt_meta.stage_spec, "Maps/stage;demo");
        assert_eq!(rt_meta.replay_key, "key;semi");

        let dup_ini = "[META]\nstage_spec=\"s\"\nreplay_key=\"k\"\n\
            [KF3]\ntime_s=2.0\npos=3,0,0\nlook=0,0,1\n\
            [KF10]\ntime_s=2.0\npos=10,0,0\nlook=0,0,1\n";
        let parsed_dup = ReplayDirectorTrack::from_ini_bytes(dup_ini.as_bytes());
        assert_eq!(parsed_dup.len(), 1);
        assert_eq!(
            parsed_dup.keyframes[0].pos_render,
            Vec3::new(10.0, 0.0, 0.0),
            "V-11: [KF10] must numerically follow [KF3] in latest-wins duplicate dedup"
        );
    }
}
