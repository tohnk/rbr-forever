//! Lock-friendly real-time stereo PCM mixer combining engine FMOD/ENG synth, per-wheel surface
//! rolling/skid/rumble/water loops, stereo trackside wall reflections, procedural rain, stereo
//! music, sequential co-driver `.ogg` voice clips, and separated Stage/UI one-shot SFX.

use std::collections::VecDeque;
use std::sync::Arc;

use rbr_formats::ini::{AudioAmpSounds, AudioIniConfig, IngameSoundDef, IngameSoundDefs};
use rbr_physics::SurfaceType;

use crate::decoder::{AudioClip, StereoAudioClip, blackman_sinc_weight};
use crate::dsp::{ProceduralRainSynth, RetailInteriorLp, normalize_sample_rate};
use crate::engine_synth::EngineSynth;
use crate::fmod_synth::FmodOneShotBank;

pub const MAX_ONE_SHOTS: usize = 24;
pub const MAX_GRAVEL_VOICES: usize = 8;
pub const MAX_AMBIENT_POINT_VOICES: usize = 4;
pub const MAX_CODRIVER_QUEUE: usize = 32;
pub const MAX_CODRIVER_PREVIEW_QUEUE: usize = 16;
pub const MAX_RETIRED_CLIPS: usize = 256;

/// Exact 256-entry retail `RBR!0x00735c80` (`24 B`/entry) gravel ping base-pitch code (`d0`):
/// `0 -> 0.25`, `1 -> 0.40`, `2 -> 0.60` (`RBR!0x004d60f7`, `0x004d73d4..0x004d742e`, `A3a-O4-5`).
const RETAIL_SURFACE_AUDIO_D0_CODE: [u8; 256] = [
    2, 2, 2, 2, 2, 1, 1, 1, 1, 2, 2, 2, 1, 1, 1, 1, 2, 2, 2, 2, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 2, 2, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 2, 2, 2, 0, 0, 0, 0,
    0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 0, 1, 1, 1, 0, 2, 2, 2, 0, 0, 0, 0,
    0, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

/// Exact 256-entry retail `RBR!0x00735c80` surface audio class (`d1`):
/// `0 = gravel/loose`, `1 = tarmac` (`41` IDs; silences `CAR::RUMBLE`), `2 = snow` (`8` IDs;
/// treated identically to `0` by `CAR::RUMBLE` at `RBR!0x004d676b`, `A3a-O4-3`).
const RETAIL_SURFACE_AUDIO_D1: [u8; 256] = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1,
    1, 0, 0, 0, 1, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

/// Exact 256-entry retail `RBR!0x00735c80` tyre rolling/skid pitch factor (`d3 / 4096` in sixteenths,
/// so `d3 / 65536.0 == entry as f32 * 0.0625`; `RBR!0x004d6453..0x004d6486`, `A3a-O4-2`).
const RETAIL_SURFACE_AUDIO_D3_SIXTEENTHS: [u8; 256] = [
    16, 18, 18, 18, 16, 17, 17, 17, 16, 19, 19, 19, 16, 18, 18, 18, 16, 20, 20, 20, 16, 19, 19, 19, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 8, 8, 8, 16, 16, 16, 16, 16, 4, 4, 4, 16, 16, 16, 16, 16, 2, 2, 2, 0, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 2, 2, 2, 16, 16, 16, 16, 16, 16, 16, 16, 16, 8, 8, 8, 16, 16, 16, 16, 16, 4, 4, 4, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
];

/// Returns retail `RBR!0x00735c80[surface_id].d0` gravel ping base pitch (`0.25`, `0.40`, or `0.60`).
#[inline]
#[must_use]
pub const fn retail_surface_gravel_base_pitch(surface_id: u8) -> f32 {
    match RETAIL_SURFACE_AUDIO_D0_CODE[surface_id as usize] {
        0 => 0.25,
        1 => 0.40,
        _ => 0.60,
    }
}

/// Returns retail `RBR!0x00735c80[surface_id].d3 / 65536.0` tyre rolling/skid base pitch factor
/// (`RBR!0x004d6453..0x004d6486`, `R1-A3a-6`). ID `116` (`d3 == 0`) yields `0.0` (freezing the
/// retail resampler step at `0.0` via `RBR!0x004db040..0x004db053` / `0x004da4ea`).
#[inline]
#[must_use]
pub fn retail_surface_tyre_pitch_factor(surface_id: u8) -> f32 {
    let sixteenths = RETAIL_SURFACE_AUDIO_D3_SIXTEENTHS[surface_id as usize];
    if sixteenths == 0 {
        0.0
    } else {
        f32::from(sixteenths) * 0.0625
    }
}

/// Exact 256-entry retail `RBR!0x00735c80` dual-surface secondary blend weight `d4 / 8192`
/// (`27` dual-material surface IDs have `d4 != 0`, ALL with `d2 == 0` Gravel; `w2 = entry * 0.125`,
/// `w1 = 1.0 - w2`; `RBR!0x004d648b..0x004d6513`, `A3a-O5-5`).
const RETAIL_SURFACE_AUDIO_D4_EIGHTHS: [u8; 256] = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 0, 0, 0, 0, 0, 4, 4, 4, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 3, 3, 3, 0, 0, 0, 0, 0, 3, 3, 3, 0, 3, 3, 3, 0, 4, 4, 4, 0, 5, 5, 5, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 7, 4, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 4, 1, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

/// Returns `(mat1_idx, w1, mat2_idx, w2)` for `CTireSnd` dual-surface crossfade
/// (`RBR!0x004d648b..0x004d6513`, `0x00735c80`, `A3a-O5-5`).
/// Retail `0x00735c80` maps `d1/d2` as `0=Gravel, 1=Tarmac, 2=Snow`, whereas `SurfaceAudioClass`
/// uses `0=Tarmac, 1=Gravel, 2=Snow`.
#[inline]
#[must_use]
pub fn retail_surface_dual_blend(surface_id: u8, fallback: SurfaceAudioClass) -> (usize, f32, usize, f32) {
    if surface_id == 0 {
        let idx = fallback.idx();
        return (idx, 1.0, idx, 0.0);
    }
    let d1_idx = match RETAIL_SURFACE_AUDIO_D1[surface_id as usize] {
        1 => SurfaceAudioClass::Tarmac.idx(),
        2 => SurfaceAudioClass::Snow.idx(),
        _ => SurfaceAudioClass::Gravel.idx(),
    };
    let eighths = RETAIL_SURFACE_AUDIO_D4_EIGHTHS[surface_id as usize];
    if eighths == 0 {
        (d1_idx, 1.0, d1_idx, 0.0)
    } else {
        let w2 = f32::from(eighths) * 0.125;
        // All 27 dual-material entries in `RBR!0x00735c80` have `d2 == 0` (Gravel).
        (d1_idx, 1.0 - w2, SurfaceAudioClass::Gravel.idx(), w2)
    }
}

/// Retail fallback `GearList[gear].Pinion` teeth (`0` Neutral, `14` Reverse, `13..26` forward 1..6;
/// `out/rbr_game/physics.rbz` `Physics/*/r_gravel.lsp`, `A3a-O5-2`).
#[inline]
#[must_use]
pub const fn default_retail_gear_pinion(gear_idx: i32) -> u32 {
    match gear_idx {
        0 => 14,
        1 => 0,
        2 => 13,
        3 => 16,
        4 => 19,
        5 => 22,
        6 => 24,
        _ => 26,
    }
}

/// Returns true iff `surface_id` is Tarmac (`d1 == 1`) per `RBR!0x00735c80` (`A3a-O4-3`),
/// falling back to `fallback` when `surface_id == 0` (synthetic tests without authored IDs).
#[inline]
#[must_use]
pub const fn retail_surface_is_tarmac(surface_id: u8, fallback: SurfaceAudioClass) -> bool {
    if surface_id == 0 {
        matches!(fallback, SurfaceAudioClass::Tarmac)
    } else {
        RETAIL_SURFACE_AUDIO_D1[surface_id as usize] == 1
    }
}

/// Priority tier for sequential stage co-driver speech (`codriver_queue`), matching
/// `RBR!0x004dd4d0` (`SpInsert`): higher-priority items (`Damage`, `Incident`) insert ahead of
/// queued `PaceNote` phrases while preserving FIFO order within each priority tier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
#[repr(u8)]
pub enum SpeechPriority {
    /// Standard corner pacenotes (`PaceNoteAudio`).
    #[default]
    PaceNote = 0,
    /// Mechanical damage warnings (`Audio/Speech/Broken/<Loc>/*.ogg`): inserts ahead of queued
    /// `PaceNote` phrases (`RBR!0x004dd4d0`).
    Damage = 1,
    /// Safety / rally incident callouts (`snd_chopper.wav`, `sendheli.ogg`, `w_way*.ogg`).
    Incident = 2,
}

/// 3D distance rolloff envelope selector for stage one-shot voices (`Audio/Ingame.ini`
/// `[SOUNDDEF::*]` + retail `RBR!0x004d5c7f` siren `1..30 m`). Zero RT allocations (`Copy`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DistanceBus {
    /// No 3D distance attenuation (UI SFX, countdown chimes, split/finish chimes, crowd cheer).
    #[default]
    None = 0,
    /// `[SOUNDDEF::EXHAUSTPOP]` (`20..50 m`) — legacy bangs/pops when FMOD backfire absent.
    ExhaustPop = 1,
    /// `[SOUNDDEF::TRANSMISSION]` (`5..20 m`) — legacy dogring/gear change clicks.
    Transmission = 2,
    /// `[SOUNDDEF::BLOWOFFVALVE]` (`10..50 m`) — legacy BOV when FMOD blowoff absent.
    BlowOffValve = 3,
    /// `[SOUNDDEF::RANGED]` (`3..100 m`) — graded chassis impact & suspension thump.
    ImpactRanged = 4,
    /// `[SOUNDDEF::HARDHIT]` (`3..50 m`) — hard wall impact fallback.
    ImpactHard = 5,
    /// `[SOUNDDEF::SOFTMETAL]` (`10..30 m`) — bodywork panel detach.
    ImpactSoftMetal = 6,
    /// `[SOUNDDEF::BRANCH]` (`10..30 m`) — wood fence / branch impact.
    ImpactBranch = 7,
    /// `[SOUNDDEF::MEDIUMHIT]` (`10..30 m`) — soft bank/bush impact.
    ImpactSoft = 8,
    /// `[SOUNDDEF::TIRE]` (`10..40 m`) — water splash.
    Tire = 9,
    /// Retail `RBR!0x004d5c7f` spectator airhorn/siren (`1..30 m`).
    Siren = 10,
    /// `[SOUNDDEF::GLASS]` (`10..30 m`, `RBR!0x004b2d10`).
    ImpactGlass = 11,
    /// `[SOUNDDEF::SHATTER]` (`10..50 m`, `RBR!0x004b2df0`).
    ImpactShatter = 12,
    /// Retail `RBR!0x004ad1c0` + NGP `0x004ad28a` (`1..20 m`) one-shot `fire.wav`.
    EngineFire = 13,
    /// Retail `RBR!0x004ad2b0` + NGP `0x004ad37e` (`1..5 m`) looping `cooler.wav`.
    CoolerSteam = 14,
    /// Retail `RBR!0x004b2c50..0x004b2cb5` (`3..5 m`) `[IMPACT::VARIOUS]` birdstrike `birdhit.wav` (`A3a-O3-6`).
    Birdstrike = 15,
}

#[derive(Debug, Clone, Copy)]
struct DistanceEnvelope {
    min_distance: f32,
    max_distance: f32,
    outside_volume: f32,
    /// Authored `Audio/Ingame.ini` `[SOUNDDEF::*].Volume` gain (`RBR!0x004b2d10`/`0x004b2df0`, `A3-O1-3`).
    volume: f32,
}

impl DistanceEnvelope {
    const fn new(min_distance: f32, max_distance: f32, outside_volume: f32) -> Self {
        Self {
            min_distance,
            max_distance,
            outside_volume,
            volume: 1.0,
        }
    }

    fn from_def(def: &IngameSoundDef) -> Self {
        let min_d = sanitize_f32(def.min_distance, 10.0).max(0.1);
        let max_d = sanitize_f32(def.max_distance, 50.0).max(min_d + 0.1);
        Self {
            min_distance: min_d,
            max_distance: max_d,
            outside_volume: sanitize_f32(def.outside_volume, 0.0).clamp(0.0, 1.0),
            volume: sanitize_f32(def.volume, 1.0).clamp(0.0, 2.0),
        }
    }

    #[inline]
    fn eval(self, dist_m: f32, interior_view: bool) -> f32 {
        if self.volume <= 1e-6 {
            return 0.0;
        }
        if interior_view {
            return self.volume;
        }
        let d = sanitize_f32(dist_m, 0.0).max(0.0);
        let atten = if d <= self.min_distance {
            1.0
        } else if d >= self.max_distance {
            self.outside_volume
        } else {
            // Smooth DirectSound3D-style inverse-distance rolloff normalized to `[outside_volume, 1.0]`.
            let inv = self.min_distance / d;
            let inv_max = self.min_distance / self.max_distance;
            let t = ((inv - inv_max) / (1.0 - inv_max).max(1e-6)).clamp(0.0, 1.0);
            self.outside_volume + (1.0 - self.outside_volume) * t
        };
        atten * self.volume
    }
}

/// Fixed-layout `Copy` mirror of `Audio/Ingame.ini` `[SOUNDDEF::*]` + retail heli/siren envelopes
/// for O(1), zero-allocation RT 3D distance attenuation (`RBR!0x004d4a70`, `0x004d5ac2`, `0x004d5c7f`).
#[derive(Debug, Clone, Copy)]
struct IngameDistanceEnvelopes {
    exhaust: DistanceEnvelope,
    exhaust_pop: DistanceEnvelope,
    transmission: DistanceEnvelope,
    tire: DistanceEnvelope,
    turbo: DistanceEnvelope,
    blow_off_valve: DistanceEnvelope,
    gravel: DistanceEnvelope,
    impact_ranged: DistanceEnvelope,
    impact_hard: DistanceEnvelope,
    impact_soft_metal: DistanceEnvelope,
    impact_branch: DistanceEnvelope,
    impact_soft: DistanceEnvelope,
    siren: DistanceEnvelope,
    impact_glass: DistanceEnvelope,
    impact_shatter: DistanceEnvelope,
    engine_fire: DistanceEnvelope,
    cooler_steam: DistanceEnvelope,
    birdstrike: DistanceEnvelope,
    driveshaft_broken: DistanceEnvelope,
}

impl Default for IngameDistanceEnvelopes {
    fn default() -> Self {
        Self {
            exhaust: DistanceEnvelope::new(40.0, 100.0, 0.0),
            exhaust_pop: DistanceEnvelope::new(20.0, 50.0, 0.0),
            transmission: DistanceEnvelope::new(5.0, 20.0, 0.0),
            tire: DistanceEnvelope::new(10.0, 40.0, 0.0),
            turbo: DistanceEnvelope::new(10.0, 50.0, 0.0),
            // Retail `RBR!0x004d3cb0..0x004d3d67` (`A3a-O7-3`): `BlowOffValve` hardcodes
            // `MinDistance = 2.0 m` (`0x40000000`), `MaxDistance = 40.0 m` (`0x42200000`).
            blow_off_valve: DistanceEnvelope::new(2.0, 40.0, 0.0),
            // Retail `CGravelSnd::Update` (`RBR!0x004d7330` @ `0x004d7529..0x004d753c`) hardcodes
            // `MinDistance = 1.0 m` (`0x3f800000`) and `MaxDistance = 10.0 m` (`0x41200000`).
            gravel: DistanceEnvelope::new(1.0, 10.0, 0.0),
            impact_ranged: DistanceEnvelope::new(3.0, 100.0, 0.0),
            impact_hard: DistanceEnvelope::new(3.0, 50.0, 0.0),
            impact_soft_metal: DistanceEnvelope::new(10.0, 30.0, 0.0),
            impact_branch: DistanceEnvelope::new(10.0, 30.0, 0.0),
            impact_soft: DistanceEnvelope::new(10.0, 30.0, 0.0),
            siren: DistanceEnvelope::new(1.0, 30.0, 0.0),
            impact_glass: DistanceEnvelope::new(10.0, 30.0, 0.0),
            impact_shatter: DistanceEnvelope::new(10.0, 50.0, 0.0),
            engine_fire: DistanceEnvelope::new(1.0, 20.0, 0.0),
            cooler_steam: DistanceEnvelope::new(1.0, 5.0, 0.0),
            // Retail `RBR!0x004b2ca2..0x004b2cb5`: `MinDistance = 3.0 m`, `MaxDistance = 5.0 m`.
            birdstrike: DistanceEnvelope::new(3.0, 5.0, 0.0),
            // Retail `CSoundVoice` ctor (`RBR!0x004dcc59..0x004dcc72`): `MinDistance = 1.0 m`, `MaxDistance = 10.0 m`.
            driveshaft_broken: DistanceEnvelope::new(1.0, 10.0, 0.0),
        }
    }
}

impl IngameDistanceEnvelopes {
    fn from_ini(defs: &IngameSoundDefs) -> Self {
        let mut out = Self::default();
        if let Some(d) = defs.get("EXHAUST") {
            out.exhaust = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("EXHAUSTPOP") {
            out.exhaust_pop = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("TRANSMISSION") {
            out.transmission = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("TIRE") {
            out.tire = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("TURBO") {
            out.turbo = DistanceEnvelope::from_def(d);
        }
        // Retail `RBR!0x004d3cb0..0x004d3d67` (`A3a-O7-3`): `BlowOffValve` hardcodes
        // `MinDistance = 2.0 m` & `MaxDistance = 40.0 m` while preserving `Ingame.ini` `Volume`/`OutsideVolume`.
        if let Some(d) = defs.get("BLOWOFFVALVE") {
            out.blow_off_valve = DistanceEnvelope {
                min_distance: 2.0,
                max_distance: 40.0,
                outside_volume: sanitize_f32(d.outside_volume, 0.0).clamp(0.0, 1.0),
                volume: sanitize_f32(d.volume, 1.0).clamp(0.0, 2.0),
            };
        }
        // Retail `CGravelSnd::Update` (`RBR!0x004d7330` @ `0x004d7529..0x004d753c`) hardcodes
        // `MinDistance = 1.0 m` & `MaxDistance = 10.0 m`, ignoring `SOUNDDEF::GRAVEL`'s `3.0 m`.
        if let Some(d) = defs.get("GRAVEL") {
            out.gravel = DistanceEnvelope {
                min_distance: 1.0,
                max_distance: 10.0,
                outside_volume: sanitize_f32(d.outside_volume, 0.0).clamp(0.0, 1.0),
                volume: sanitize_f32(d.volume, 1.0).clamp(0.0, 2.0),
            };
        }
        if let Some(d) = defs.get("RANGED") {
            out.impact_ranged = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("HARDHIT") {
            out.impact_hard = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("SOFTMETAL") {
            out.impact_soft_metal = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("BRANCH") {
            out.impact_branch = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("MEDIUMHIT") {
            out.impact_soft = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("GLASS") {
            out.impact_glass = DistanceEnvelope::from_def(d);
        }
        if let Some(d) = defs.get("SHATTER") {
            out.impact_shatter = DistanceEnvelope::from_def(d);
        }
        out
    }

    #[inline]
    fn eval_bus(&self, bus: DistanceBus, dist_m: f32, interior_view: bool) -> f32 {
        match bus {
            DistanceBus::None => 1.0,
            DistanceBus::ExhaustPop => self.exhaust_pop.eval(dist_m, interior_view),
            DistanceBus::Transmission => self.transmission.eval(dist_m, interior_view),
            DistanceBus::BlowOffValve => self.blow_off_valve.eval(dist_m, interior_view),
            DistanceBus::ImpactRanged => self.impact_ranged.eval(dist_m, interior_view),
            DistanceBus::ImpactHard => self.impact_hard.eval(dist_m, interior_view),
            DistanceBus::ImpactSoftMetal => self.impact_soft_metal.eval(dist_m, interior_view),
            DistanceBus::ImpactBranch => self.impact_branch.eval(dist_m, interior_view),
            DistanceBus::ImpactSoft => self.impact_soft.eval(dist_m, interior_view),
            DistanceBus::Tire => self.tire.eval(dist_m, interior_view),
            DistanceBus::Siren => self.siren.eval(dist_m, interior_view),
            DistanceBus::ImpactGlass => self.impact_glass.eval(dist_m, interior_view),
            DistanceBus::ImpactShatter => self.impact_shatter.eval(dist_m, interior_view),
            DistanceBus::EngineFire => self.engine_fire.eval(dist_m, interior_view),
            DistanceBus::CoolerSteam => self.cooler_steam.eval(dist_m, interior_view),
            DistanceBus::Birdstrike => self.birdstrike.eval(dist_m, interior_view),
        }
    }
}

#[derive(Debug, Clone)]
struct QueuedSpeechClip {
    clip: Arc<AudioClip>,
    priority: SpeechPriority,
    gain: f32,
}

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// Background music track routing (`Audio/Sound.ini`, `RBR!0x004b4760`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum MusicMode {
    #[default]
    Off = 0,
    Frontend = 1,
    ServicePark = 2,
    Replay = 3,
}

/// Retail frontend UI navigation sound effects (`Audio/Frontend/*.wav`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UiSfxKind {
    CursorUp,
    CursorDown,
    Confirm,
    Back,
    Error,
}

/// Bus assignment separating stage one-shots (paused/reset with stage) from UI clicks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VoiceBus {
    #[default]
    Stage,
    Ui,
}

/// Continuous vehicle & environment telemetry parameters fed to the mixer each frame.
#[derive(Debug, Clone, Copy)]
pub struct AudioVehicleParams {
    pub engine_rpm: f32,
    pub throttle: f32,
    /// Foot brake pedal (`0.0..=1.0`, drives FMOD `event:/wheel` brake squeal).
    pub brake: f32,
    pub speed_mps: f32,
    /// Normalized turbocharger boost (`0.0..=1.0`, gauge boost for legacy `EngineSynth`).
    pub boost_norm: f32,
    /// When `true`, `FmodBankSynth` reads `fmod_boost_norm` (`((intake_pressure_pa / 101300) / 3).clamp(0, 1)`
    /// per `NGP.dll!0x100b373a..0x100b377d` & `NgpFmodDaemon.exe!0x14000ab2b`, `~0.333` at atmospheric
    /// idle on turbo cars, `0.0` on NA cars) instead of legacy `boost_norm` (`A3-O2-2`).
    pub has_fmod_boost: bool,
    pub fmod_boost_norm: f32,
    /// Aggregate wheel linear speed (km/h, used when `has_per_wheel_state == false`).
    pub wheel_speed_kmh: f32,
    /// Active gear index (`0` = Reverse, `1` = Neutral, `2` = 1st, ...; drives shift `fluctuation`).
    pub gear_idx: i32,
    /// Listener distance from car origin (meters; drives 3D `Distance` parameter curves).
    pub camera_distance_m: f32,
    /// Listener angle relative to car rear/exhaust axis (`0` = behind exhaust, `180` = ahead of
    /// nose; drives FMOD `Event Cone Angle` curves per `NGP.dll!0x100b435b`).
    pub camera_cone_deg: f32,
    /// Aggregate tyre slip intensity `0.0..=1.0` across grounded wheels.
    pub tyre_slip: f32,
    /// Fraction of wheels currently grounded (`0.0..=1.0`).
    pub grounded_ratio: f32,
    /// Continuous chassis wall-scrape intensity (`0.0..=1.0`, drives `Impact/Addon/skrynkel.wav`).
    pub scrape_intensity: f32,
    /// Gearbox missed-shift grinding intensity (`0.0..=1.0`, `RBRControls.dll!0x1000f410`).
    pub gear_grind_intensity: f32,
    /// Gearbox missed-shift grinding pitch multiplier (`0.5..=2.0`, default `1.0`).
    pub gear_grind_pitch: f32,
    /// Water wading immersion depth (`0.0..=1.0`, drives `Surfaces/Normal/water.wav` & `skidwater.wav`).
    pub water_depth: f32,
    /// Dynamic weather road surface wetness (`0.0..=1.0`, feeds `TIRE::SURFACES SkidWater` `RBR!0x004d69a0`).
    pub road_wetness: f32,
    /// Weather rainfall intensity (`0.0..=1.0`, drives procedural rain `RBR!0x004d17e0`/`0x004b7b90`).
    pub rain_intensity: f32,
    /// Stage/weather wind ambience intensity (`0.0..=1.0`, drives `Ambient/wind.wav`).
    pub wind_ambient: f32,
    /// Crowd proximity / excitement level (`0.0..=1.0`, drives `Ambient/crowd.wav`).
    pub crowd_level: f32,
    /// Wheel-thrown gravel/stone underbody debris ping rate (`0.0..=1.0`, drives `IMPACT::GRUS` `RBR!0x004d7330`).
    pub gravel_debris_rate: f32,
    /// Trackside wall/rock proximity reflection intensity for left & right ears (`0.0..=1.0`, `RBR!0x004b1bc0`).
    pub wall_reflection_l: f32,
    pub wall_reflection_r: f32,
    /// Stage-authored acoustic reflection path distances in meters (`.dls` `prop_kind 21..22`,
    /// `RBR!0x00477e46 -> 0x004acba4`; defaults `5.78 m` / `7.82 m` = `17 ms` / `23 ms`).
    pub refl_dist_l_m: f32,
    pub refl_dist_r_m: f32,
    /// True when `refl_dist_l_m`/`refl_dist_r_m` were explicitly authored by `.dls` `prop_kind 21..22`
    /// rather than legacy fallback distances (avoids overloading `5.78 m`/`7.82 m` as a sentinel).
    pub has_dls_refl_distances: bool,
    /// Trackside TV camera Doppler pitch multiplier (`0.78..=1.28`, `1.0` = no shift).
    pub doppler_ratio: f32,
    /// True when an external Trackside TV camera is active (gates ambient birds `RBR!0x004ab1b0`).
    pub tv_cam_active: bool,
    /// Helicopter ambient rotor intensity (`0.0..=1.0`, driven by `.dls` Sec3 `flags & 0x2` TV cam).
    pub heli_level: f32,
    /// When true, selects cockpit/interior rotor clip `heli_r.wav` over exterior `heli_g.wav`.
    pub heli_use_cockpit_clip: bool,
    /// Active `DirectorsCut.dll` ambient WAV slot (`0 = off`, `1 = heli1.wav`, `2 = heli2.wav`, `3 = crowd1.wav`).
    pub dc_ambient_slot: u8,
    /// Service Park workshop ambient bed + tool FX intensity (`0.0..=1.0`, `RBR!0x004b9410`).
    pub service_ambience_level: f32,
    pub surface_class: SurfaceAudioClass,
    pub interior_view: bool,
    /// Active menu/Service Park/replay music routing (`RBR!0x004b4760`).
    pub music_mode: MusicMode,
    /// Silences continuous vehicle & stage ambience while paused without blocking UI SFX or music.
    pub vehicle_paused: bool,
    pub master_volume: f32,
    /// True when `wheel_speeds_kmh`, `wheel_grounded`, `wheel_surfaces`, and `wheel_slips` carry
    /// exact per-wheel telemetry (`0=FL, 1=FR, 2=RL, 3=RR`).
    pub has_per_wheel_state: bool,
    /// Per-wheel linear tread speed (km/h) from wheel angular speed (`0.0` when locked!).
    pub wheel_speeds_kmh: [f32; 4],
    /// Per-wheel ground contact flags (`0=FL, 1=FR, 2=RL, 3=RR`).
    pub wheel_grounded: [bool; 4],
    /// Per-wheel road surface classes (`0=FL, 1=FR, 2=RL, 3=RR`).
    pub wheel_surfaces: [SurfaceAudioClass; 4],
    /// Per-wheel normalized tyre slip magnitude (`0.0..=4.0`; `1.0` = peak traction,
    /// `> tarmac/loose threshold` = skidding, `>= 2.0` = full skid per `RBR!0x004d61eb`).
    pub wheel_slips: [f32; 4],
    /// Per-wheel vertical contact patch normal load in Newtons (`RBR!0x004d61be`, `Fz_N / 5000.0`).
    pub wheel_normal_loads_n: [f32; 4],
    /// Per-wheel longitudinal angular slip velocity in rad/s (`RBR!0x00532b31..0x00532f6c`:
    /// `|v_hub_x / R - omega|`, feeding `CTireSnd` `spd_t = min(1, sv/40)` and `atten = min(1, hub*0.05 + sv*0.1)`).
    pub wheel_slip_vels_mps: [f32; 4],
    /// NGP `[NGP] tarmacSkidSoundThreshold` (`clamp(val, 10, 200) / 100.0`, static default `1.25`).
    pub tarmac_skid_threshold: f32,
    /// NGP `[NGP] skidSoundThreshold` for gravel/snow (`clamp(val, 10, 200) / 100.0`, static default `1.25`).
    pub loose_skid_threshold: f32,
    /// Minimum audible engine RPM (`RBR!0x004b06a0` vanilla `500.0`; NGP `0.75 * idle_rpm`,
    /// `NGP!DAT_10185adc`). Engine audio mutes below this floor.
    pub engine_min_rpm: f32,
    /// Listener-relative per-wheel stereo pan (`[-1.0, 1.0]` for `[FL, FR, RL, RR]`, `0x1400094b0`).
    pub wheel_pans: [f32; 4],
    /// Active pre-loaded replay music track index (selected on Replay mode entry, `RBR!0x004b4760`).
    pub replay_track_idx: u16,
    /// Ignition starter motor active (`VehicleState::starter_active`, drives FMOD `event:/ignition`).
    pub starter_active: bool,
    /// Engine currently running (`false` while stalled/cranking, matches `0x14000a4f0`).
    pub engine_running: bool,
    /// Lateral source pan relative to listener (`-1.0` = hard left, `0.0` = center, `+1.0` = hard right).
    pub source_pan: f32,
    /// Detached cabin door flags (`RBR!0x004b13b9..0x004b1438`, `RA2-4`): leaks direct engine
    /// signal into the corresponding cabin reflection channel when a door is torn off.
    pub door_detached_l: bool,
    pub door_detached_r: bool,
    /// True when all 4 wheels are grounded on off-road foliage/grass/rough surfaces (`RBR!0x004ace10`,
    /// `0x004d5fa0`): enables the periodic `Audio/Impact/Offroad/01..07.wav` brush-scrape scheduler.
    pub all_wheels_offroad: bool,
    /// Battery health scalar `[0.0, 1.0]` (`RBR!0x00506c90..0x00506d59` -> `NgpFmodDaemon.exe!0x14000b1eb`
    /// `A3-O4-3`): latched into FMOD `"battery"` only while engine is stopped & cranking.
    pub battery_health: f32,
    /// Explicit retail legacy `.eng` camera loudness scale (`RBR!0x004b0e42..0x004b0ebe -> 0x004ac8c0`
    /// `[esi+0x1d8]`, `A3a-O5-1`: `1.0` for modes `0..=8`, `0.8` for modes `>= 9` such as TopDown/FlyIn/
    /// Mode-13 Car-Flip; `<= 0.0` defaults to `1.0`).
    pub engine_cam_scale: f32,
    /// True while playing back a Replay (`RBR!0x004aaf75` `[eax+0x728] == 8`, `A3-R4-BLK-1`),
    /// independent of `music_mode == MusicMode::Replay` (which is `MusicMode::Off` while unpaused
    /// in `rbr-viewer`). Set by `AudioEngine::update_replay_frame` and cleared by
    /// `AudioEngine::update_vehicle_spatial` / `reset_stage_audio_*`.
    pub in_replay: bool,
    /// Per-wheel authored RBR surface material ID (`0..=255`, `RBR!0x00735c80`, `A3a-O4-2/3/5`).
    pub wheel_surface_ids: [u8; 4],
    /// Per-wheel positive suspension bump compression velocity (`m/s`, `[wheel+0x54]`, `A3a-O4-3`).
    pub wheel_bump_vel_mps: [f32; 4],
    /// True when active game mode is Rally School (`RBR!0x00565470() == 7`), which is the ONLY
    /// condition that skips Replay ambient proximity ducking (`RBR!0x004aaf8d`, `A3a-O4-4`).
    pub is_rally_school: bool,
    /// True when `turbo_omega_rad_s` & `turbo_load` carry explicit physics telemetry (`A3a-O4-6`).
    pub has_turbo_telemetry: bool,
    /// Turbocharger rotor angular speed (`rad/s`, `[esi+0x41950]`, `RBR!0x004b0f20`, `A3a-O4-6`).
    pub turbo_omega_rad_s: f32,
    /// Absolute intake pressure ratio in atm (`intake_pressure_pa / 101300.0`, unclamped `> 1.0`
    /// under boost; `[esi+0x41954]`, `RBR!0x00517e51`, `0x004b0f30`, `A3a-O4-6`, `R2-A3a-2`).
    pub turbo_load: f32,
    /// True when `trans_*` fields carry explicit drivetrain telemetry (`A3a-O4-6`).
    pub has_trans_telemetry: bool,
    /// Gearbox input shaft angular speed (`rad/s`, `[ebp+0x00]` at `RBR!0x004ae640`, `A3a-O4-6`).
    pub trans_omega_in_rad_s: f32,
    /// Gearbox output / propshaft angular speed (`rad/s`, `[ebp+0x08]` at `RBR!0x004ae664`, `A3a-O4-6`).
    pub trans_omega_out_rad_s: f32,
    /// Active gear mesh tooth count (`[ebp+0x04]` at `RBR!0x004ae643`, `A3a-O4-6`).
    pub trans_teeth_1: u32,
    /// Final-drive mesh tooth count (`[ebp+0x0c]` at `RBR!0x004ae659`, `A3a-O4-6`).
    pub trans_teeth_2: u32,
    /// Magnitude of transmitted drivetrain torque (`Nm`, `[ebp+0x18]` at `RBR!0x004ae58e`, `A3a-O4-6`).
    pub trans_torque_nm: f32,
    /// True when `wheel_hub_speeds_mps` carries exact per-wheel hub ground speeds (`[wheel+0x444]`,
    /// `RBR!0x00532f35..0x00532f6c`, `A3a-O5-4`).
    pub has_wheel_hub_speeds: bool,
    /// Per-wheel hub ground speed magnitudes `|v_hub|` (m/s, `[wheel+0x444]`, `A3a-O5-4`).
    pub wheel_hub_speeds_mps: [f32; 4],
    /// Full 360° listener-relative 3D source azimuth in degrees (`[-180, +180]`, `0°`=ahead,
    /// `+90°`=right, `±180°`=behind; `fmodstudio.dll!0x1800fa314`, `A3a-O7-1`/`A3b-O7-2`).
    /// Non-finite (`NaN`) falls back to `source_pan.asin().to_degrees()` for legacy callers.
    pub source_azimuth_deg: f32,
    /// Full 360° listener-relative 3D per-wheel azimuths in degrees (`[-180, +180]` for
    /// `[FL, FR, RL, RR]`; `NGP.dll!0x100b44d0`, `NgpFmodDaemon.exe!0x1400094b0`, `A3a-O7-1`/`A3b-O7-2`).
    /// Non-finite (`NaN`) falls back to `wheel_pans[i].asin().to_degrees()` for legacy callers.
    pub wheel_azimuths_deg: [f32; 4],
    /// Live 4-cylinder firing mask (`RBR!0x0051850b -> 0x004b07e7`, `A3a-O7-4`) driving `0.25x`
    /// per-cylinder misfire attenuation and half-load in the legacy `.eng` synthesizer.
    pub cyl_firing: [bool; 4],
    /// Per-wheel physics `.col` water splash flow in `[0.0, 1.0]` (`RBR!0x004d6560`
    /// `[eax+0x98] m_WaterSplashFlow`, `A3a-O7-7`).
    pub water_splash_flow: [f32; 4],
    /// Stage elapsed clock `[CHUD+0x140]` in seconds (`RBR!0x004d2ea9`, `0x00573ea3`, `A3a-O7-5`):
    /// `<= 0.0` applies retail `0.37151927 s` (`16384/44100`) pre-start speech gap; `> 0.0` uses `0.0 s`.
    pub stage_elapsed_s: f32,
}

/// Resolves retail legacy `.eng` / `CDXTurbo` / wall-reflection camera scale
/// (`RBR!0x004b0e42..0x004b0ebe -> 0x004ac8c0` `[esi+0x1d8]`, `A3a-O5-1`):
/// `1.0` (`[0x795e14]`) for camera modes `0..=8` (all driving/interior/chase/TV/heli/FreeFly),
/// `0.8` (`[0x72f610]`) for camera modes `>= 9` (`TopDown`, `DrivelineFlyIn`, external cinematics).
#[inline]
#[must_use]
pub fn retail_engine_cam_scale(p: &AudioVehicleParams) -> f32 {
    if p.interior_view {
        1.0
    } else if p.engine_cam_scale.is_finite() && p.engine_cam_scale > 0.0 {
        p.engine_cam_scale
    } else {
        1.0
    }
}

impl Default for AudioVehicleParams {
    fn default() -> Self {
        Self {
            engine_rpm: 1100.0,
            throttle: 0.0,
            brake: 0.0,
            speed_mps: 0.0,
            boost_norm: 0.0,
            has_fmod_boost: false,
            fmod_boost_norm: 0.0,
            wheel_speed_kmh: 0.0,
            gear_idx: 1,
            camera_distance_m: 4.5,
            camera_cone_deg: 15.0,
            tyre_slip: 0.0,
            grounded_ratio: 1.0,
            scrape_intensity: 0.0,
            gear_grind_intensity: 0.0,
            gear_grind_pitch: 1.0,
            water_depth: 0.0,
            road_wetness: 0.0,
            rain_intensity: 0.0,
            wind_ambient: 0.15,
            crowd_level: 0.0,
            gravel_debris_rate: 0.0,
            wall_reflection_l: 0.0,
            wall_reflection_r: 0.0,
            refl_dist_l_m: 5.78,
            refl_dist_r_m: 7.82,
            has_dls_refl_distances: false,
            doppler_ratio: 1.0,
            tv_cam_active: false,
            heli_level: 0.0,
            heli_use_cockpit_clip: false,
            dc_ambient_slot: 0,
            service_ambience_level: 0.0,
            surface_class: SurfaceAudioClass::Gravel,
            interior_view: false,
            music_mode: MusicMode::Off,
            vehicle_paused: false,
            master_volume: 0.85,
            has_per_wheel_state: false,
            wheel_speeds_kmh: [0.0; 4],
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Gravel; 4],
            wheel_slips: [0.0; 4],
            wheel_normal_loads_n: [3200.0; 4],
            wheel_slip_vels_mps: [0.0; 4],
            tarmac_skid_threshold: rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
            loose_skid_threshold: rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
            engine_min_rpm: 500.0,
            wheel_pans: [-0.55, 0.55, -0.55, 0.55],
            replay_track_idx: 0,
            starter_active: false,
            engine_running: true,
            source_pan: 0.0,
            door_detached_l: false,
            door_detached_r: false,
            all_wheels_offroad: false,
            battery_health: 1.0,
            engine_cam_scale: 0.0,
            in_replay: false,
            wheel_surface_ids: [0; 4],
            wheel_bump_vel_mps: [0.0; 4],
            is_rally_school: false,
            has_turbo_telemetry: false,
            turbo_omega_rad_s: 0.0,
            turbo_load: 0.0,
            has_trans_telemetry: false,
            trans_omega_in_rad_s: 0.0,
            trans_omega_out_rad_s: 0.0,
            trans_teeth_1: 0,
            trans_teeth_2: 9,
            trans_torque_nm: 0.0,
            has_wheel_hub_speeds: false,
            wheel_hub_speeds_mps: [0.0; 4],
            source_azimuth_deg: f32::NAN,
            wheel_azimuths_deg: [f32::NAN; 4],
            cyl_firing: [true; 4],
            water_splash_flow: [0.0; 4],
            stage_elapsed_s: 0.0,
        }
    }
}

/// Optional ambient, music & spatial environment audio clips loaded from `audio.dat` / `Audio/`.
#[derive(Debug, Clone, Default)]
pub struct AmbientAudioClips {
    pub water_skid: Option<Arc<AudioClip>>,
    pub wall_scrape: Option<Arc<AudioClip>>,
    /// Continuous gear-grinding loop (`Plugins/RBRControls/Shifter_Error.wav(.sample)` or synth fallback).
    pub gear_grind: Option<Arc<AudioClip>>,
    pub wind: Option<Arc<AudioClip>>,
    pub crowd: Option<Arc<AudioClip>>,
    pub gravel_pings: Vec<Arc<AudioClip>>,
    pub rumble: Option<Arc<AudioClip>>,
    /// Ambient forest/crow clips (`Audio/Ambient/europe.ini` `bird1..7`, loose RSF overrides).
    pub birds: Vec<Arc<AudioClip>>,
    /// All 7 off-road foliage/brush scrape clips (`Audio/Impact/Offroad/01..07.wav`, `RBR!0x004ace10`).
    pub offroad_brush: Vec<Arc<AudioClip>>,
    /// Legacy `[CAR::IGNITION]` starter cranking WAV (`Audio/Cars/Effects/ignition.wav`, `RBR!0x004ad090`).
    pub ignition_starter: Option<Arc<AudioClip>>,
    /// Cockpit/in-stage helicopter rotor loop (`Audio/Ambient/heli_r.wav` + WAV `smpl` loop points).
    pub heli_interior: Option<Arc<AudioClip>>,
    pub heli_interior_loop: Option<(u32, u32)>,
    /// Exterior helicopter rotor loop (`Audio/Ambient/heli_g.wav` + WAV `smpl` loop points).
    pub heli_exterior: Option<Arc<AudioClip>>,
    pub heli_exterior_loop: Option<(u32, u32)>,
    /// Service Park looping garage bed (`Audio/Service/bg.wav`, `RBR!0x004b9410`).
    pub service_bg: Option<Arc<AudioClip>>,
    /// Service Park 3D workshop tool/impact FX (`Audio/Service/{pneu,badaboom,medium,soft,flerp}.wav`).
    pub service_fx: Vec<Arc<AudioClip>>,
    pub music_frontend: Option<Arc<AudioClip>>,
    pub music_service_park: Option<Arc<AudioClip>>,
    pub music_replay: Option<Arc<AudioClip>>,
    pub music_frontend_stereo: Option<Arc<StereoAudioClip>>,
    pub music_service_park_stereo: Option<Arc<StereoAudioClip>>,
    pub music_replay_stereo: Option<Arc<StereoAudioClip>>,
    /// Pre-loaded pool of distinct `[MUSICPC::REPLAY]` stereo tracks for zero-alloc RT reselection.
    pub music_replay_tracks: Vec<Arc<StereoAudioClip>>,
    /// Looping radiator steam leak WAV (`Audio/Cars/Effects/cooler.wav`, `RBR!0x004ad2b0`, `1..5 m`).
    pub cooler_steam: Option<Arc<AudioClip>>,
    /// All 13 broken driveshaft click WAVs (`[CAR::DRIVESHAFT]` `DS1..13`, `RBR!0x004d7590`).
    pub driveshaft_clicks: Vec<Arc<AudioClip>>,
    /// All 8 damaged gearbox dogring rattle WAVs (`[CAR::DOGRINGS]` `DR1..8`, `RBR!0x004d3510`).
    pub dogring_rattle: Vec<Arc<AudioClip>>,
    /// All 11 `[CAR%d::EXHAUSTNEW]` `PopsNew/1..11` clips for the 11-event sequencer (`RBR!0x004b0940` -> `0x004af180`).
    pub exhaust_pops_new: Vec<Arc<AudioClip>>,
}

/// Coarse audio surface bucket matching `Audio/Surfaces/{Normal,Skid}/*{tarmac,gravel,snow}.wav`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SurfaceAudioClass {
    Tarmac = 0,
    Gravel = 1,
    Snow = 2,
}

impl SurfaceAudioClass {
    #[must_use]
    pub const fn from_surface_type(surface: SurfaceType) -> Self {
        match surface {
            SurfaceType::Tarmac => Self::Tarmac,
            SurfaceType::Snow => Self::Snow,
            SurfaceType::Gravel
            | SurfaceType::Dirt
            | SurfaceType::Grass
            | SurfaceType::RoughOrUndefined => Self::Gravel,
        }
    }

    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Tarmac,
            2 => Self::Snow,
            _ => Self::Gravel,
        }
    }

    #[must_use]
    pub const fn idx(self) -> usize {
        self as usize
    }
}

#[derive(Debug, Clone)]
struct LoopingVoice {
    clip: Arc<AudioClip>,
    phase: f64,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
    /// When true (`loop_start < fade_len`, e.g. RIFF `smpl` `dwStart == 0` on `heli_r`/`heli_g`),
    /// crossfades the `[loop_end - fade_len, loop_end)` tail into `[loop_start, loop_start + fade_len)`
    /// and wraps to `loop_start + fade_len` so the seam is C1-continuous with zero step pop.
    overlap_fade: bool,
}

impl LoopingVoice {
    fn new(clip: Arc<AudioClip>) -> Option<Self> {
        Self::new_with_loop_points(clip, None)
    }

    fn new_with_loop_points(
        clip: Arc<AudioClip>,
        loop_points: Option<(u32, u32)>,
    ) -> Option<Self> {
        if clip.sample_rate == 0 || clip.samples.is_empty() {
            return None;
        }
        let n = clip.samples.len();
        let (loop_start, loop_end, fade_len, overlap_fade) = if let Some((s, e)) = loop_points
            && (s as usize) < n
            && (e as usize) > (s as usize)
        {
            let start_f = s as f64;
            // RIFF `smpl` `dwEnd` is the inclusive last sample index (`n - 1` for full-clip loops),
            // so the exclusive loop upper bound is `(e + 1).min(n)`.
            let end_f = ((e as usize).saturating_add(1)).min(n).max(s as usize + 1) as f64;
            let span = end_f - start_f;
            let raw_fade = (span * 0.04).min(128.0);
            if start_f >= raw_fade {
                (start_f, end_f, raw_fade, false)
            } else if raw_fade >= 8.0 && span >= 3.0 * raw_fade {
                (start_f, end_f, raw_fade, true)
            } else {
                (start_f, end_f, 0.0, false)
            }
        } else if n >= 512 {
            let s = (n as f64) * 0.10;
            let e = (n as f64) * 0.90;
            let f = ((e - s) * 0.08).min(s).min(512.0);
            (s, e, f, false)
        } else {
            (0.0, (n as f64).max(1.0), 0.0, false)
        };
        Some(Self {
            clip,
            phase: loop_start,
            loop_start,
            loop_end,
            fade_len,
            overlap_fade,
        })
    }

    fn reset(&mut self) {
        self.phase = self.loop_start;
    }

    #[inline]
    fn sample_interp(&self, pos: f64, inc: f64) -> f32 {
        let len = self.clip.samples.len();
        if len == 0 {
            return 0.0;
        }
        let max_idx = len - 1;
        if inc <= 1.05 {
            let p = pos.clamp(0.0, max_idx as f64);
            let i0 = p.floor() as usize;
            let i1 = (i0 + 1).min(max_idx);
            let frac = (p - i0 as f64) as f32;
            let a = sanitize_f32(self.clip.samples[i0], 0.0);
            let b = sanitize_f32(self.clip.samples[i1], 0.0);
            return a + (b - a) * frac;
        }
        let cutoff = 0.40 / inc;
        let half_taps: isize = ((8.0 * inc).ceil() as isize).clamp(12, 48);
        let half_w = half_taps as f64;
        let base = pos.floor() as isize;
        let max_i = max_idx as isize;
        let mut acc = 0.0f64;
        let mut wsum = 0.0f64;
        for k in -half_taps..=half_taps {
            let si = (base + k).clamp(0, max_i) as usize;
            let d = pos - (base + k) as f64;
            let w = blackman_sinc_weight(d, cutoff, half_w);
            acc += f64::from(sanitize_f32(self.clip.samples[si], 0.0)) * w;
            wsum += w;
        }
        if wsum.abs() > 1e-12 {
            (acc / wsum) as f32
        } else {
            0.0
        }
    }

    #[inline]
    fn next_sample(&mut self, out_rate: f32, pitch: f32) -> f32 {
        if self.clip.samples.len() < 4 || self.clip.sample_rate == 0 {
            return 0.0;
        }
        let sr = normalize_sample_rate(out_rate);
        let raw_p = sanitize_f32(pitch, 1.0);
        if raw_p <= 0.0 {
            return 0.0;
        }
        let p = raw_p.clamp(0.01, 4.0);
        let inc = f64::from(p * (self.clip.sample_rate as f32 / sr));
        if !inc.is_finite() || inc <= 0.0 {
            return 0.0;
        }
        let wrap_start = if self.overlap_fade {
            self.loop_start + self.fade_len
        } else {
            self.loop_start
        };
        let span = (self.loop_end - wrap_start).max(1.0);
        self.phase += inc;
        if !self.phase.is_finite() {
            self.phase = self.loop_start;
        }
        if self.phase >= self.loop_end {
            self.phase = wrap_start + (self.phase - self.loop_end).rem_euclid(span);
        }
        let mut s = self.sample_interp(self.phase, inc);
        let dist = self.loop_end - self.phase;
        if self.fade_len >= 8.0 && dist < self.fade_len {
            let t = ((self.fade_len - dist) / self.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let lead_pos = if self.overlap_fade {
                self.loop_start + (self.fade_len - dist)
            } else {
                self.loop_start - dist
            };
            let lead = self.sample_interp(lead_pos, inc);
            s = s * (1.0 - w) + lead * w;
        }
        if s.is_finite() { s } else { 0.0 }
    }
}

#[derive(Debug, Clone)]
struct StereoLoopingVoice {
    clip: Arc<StereoAudioClip>,
    phase: f64,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
}

impl StereoLoopingVoice {
    fn from_stereo(clip: Arc<StereoAudioClip>) -> Option<Self> {
        if clip.sample_rate == 0 || clip.frames.is_empty() {
            return None;
        }
        let n = clip.frames.len();
        let (loop_start, loop_end, fade_len) = if n >= 512 {
            let s = (n as f64) * 0.02;
            let e = (n as f64) * 0.98;
            let f = ((e - s) * 0.04).min(s).min(512.0);
            (s, e, f)
        } else {
            (0.0, (n as f64).max(1.0), 0.0)
        };
        Some(Self {
            clip,
            phase: 0.0,
            loop_start,
            loop_end,
            fade_len,
        })
    }

    /// Full-file stereo loop (`[0..len)`, zero trim, zero crossfade) matching `WINMM.dll!PlaySoundA`
    /// (`SND_ASYNC | SND_LOOP`, `DirectorsCut.dll!0x10086ec0`, `A3a-O1-2`).
    fn from_stereo_full(clip: Arc<StereoAudioClip>) -> Option<Self> {
        if clip.sample_rate == 0 || clip.frames.is_empty() {
            return None;
        }
        let n = clip.frames.len();
        Some(Self {
            clip,
            phase: 0.0,
            loop_start: 0.0,
            loop_end: (n as f64).max(1.0),
            fade_len: 0.0,
        })
    }

    fn from_mono(clip: Arc<AudioClip>) -> Option<Self> {
        if clip.sample_rate == 0 || clip.samples.is_empty() {
            return None;
        }
        Self::from_stereo(Arc::new(StereoAudioClip::from_mono(&clip)))
    }

    fn reset(&mut self) {
        self.phase = 0.0;
    }

    #[inline]
    fn sample_interp(&self, pos: f64, inc: f64) -> (f32, f32) {
        let len = self.clip.frames.len();
        if len == 0 {
            return (0.0, 0.0);
        }
        let max_idx = len - 1;
        if inc <= 1.05 {
            let p = pos.clamp(0.0, max_idx as f64);
            let i0 = p.floor() as usize;
            let i1 = (i0 + 1).min(max_idx);
            let frac = (p - i0 as f64) as f32;
            let [l0, r0] = self.clip.frames[i0];
            let [l1, r1] = self.clip.frames[i1];
            let a0 = sanitize_f32(l0, 0.0);
            let b0 = sanitize_f32(l1, 0.0);
            let a1 = sanitize_f32(r0, 0.0);
            let b1 = sanitize_f32(r1, 0.0);
            return (a0 + (b0 - a0) * frac, a1 + (b1 - a1) * frac);
        }
        let cutoff = 0.40 / inc;
        let half_taps: isize = ((8.0 * inc).ceil() as isize).clamp(12, 48);
        let half_w = half_taps as f64;
        let base = pos.floor() as isize;
        let max_i = max_idx as isize;
        let mut acc_l = 0.0f64;
        let mut acc_r = 0.0f64;
        let mut wsum = 0.0f64;
        for k in -half_taps..=half_taps {
            let si = (base + k).clamp(0, max_i) as usize;
            let d = pos - (base + k) as f64;
            let w = blackman_sinc_weight(d, cutoff, half_w);
            let [l, r] = self.clip.frames[si];
            acc_l += f64::from(sanitize_f32(l, 0.0)) * w;
            acc_r += f64::from(sanitize_f32(r, 0.0)) * w;
            wsum += w;
        }
        if wsum.abs() > 1e-12 {
            ((acc_l / wsum) as f32, (acc_r / wsum) as f32)
        } else {
            (0.0, 0.0)
        }
    }

    #[inline]
    fn next_stereo(&mut self, out_rate: f32) -> (f32, f32) {
        if self.clip.frames.is_empty() || self.clip.sample_rate == 0 {
            return (0.0, 0.0);
        }
        let sr = normalize_sample_rate(out_rate);
        let inc = f64::from(self.clip.sample_rate as f32 / sr);
        if !inc.is_finite() || inc <= 0.0 {
            return (0.0, 0.0);
        }
        let span = (self.loop_end - self.loop_start).max(1.0);
        let (mut l, mut r) = self.sample_interp(self.phase, inc);
        let dist = self.loop_end - self.phase;
        if self.fade_len >= 8.0 && self.phase >= self.loop_start && dist < self.fade_len {
            let t = ((self.fade_len - dist) / self.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let (ll, lr) = self.sample_interp(self.loop_start - dist, inc);
            l = l * (1.0 - w) + ll * w;
            r = r * (1.0 - w) + lr * w;
        }
        self.phase += inc;
        if !self.phase.is_finite() {
            self.phase = self.loop_start;
        }
        if self.phase >= self.loop_end {
            self.phase = self.loop_start + (self.phase - self.loop_start).rem_euclid(span);
        }
        (
            if l.is_finite() { l } else { 0.0 },
            if r.is_finite() { r } else { 0.0 },
        )
    }
}

#[derive(Debug, Clone)]
struct OneShotVoice {
    clip: Arc<AudioClip>,
    phase: f64,
    gain: f32,
    pitch: f32,
    /// Stereo pan in `[-1.0, 1.0]` (`-1.0` = hard left, `0.0` = center, `+1.0` = hard right).
    pan: f32,
    bus: VoiceBus,
    /// When true, exterior-origin stage sound receives retail's 1000 Hz interior LP filter inside
    /// cockpit views (`RBR!0x004dde60`).
    exterior_origin: bool,
    /// 3D distance rolloff bus (`Audio/Ingame.ini` `[SOUNDDEF::*]`).
    distance_bus: DistanceBus,
    /// Optional Chamberlin SVF LP cutoff in Hz (`RBR!0x004d3a30..0x004d3b07`, `A3a-O7-3`; `<= 0.0` = bypass).
    svf_cutoff_hz: f32,
    svf_low: f32,
    svf_band: f32,
}

impl OneShotVoice {
    #[inline]
    fn next_sample(&mut self, out_rate: f32) -> Option<f32> {
        let len = self.clip.samples.len();
        if len == 0 || self.clip.sample_rate == 0 || !self.phase.is_finite() {
            self.phase = len as f64;
            return None;
        }
        let sr = normalize_sample_rate(out_rate);
        let pitch = sanitize_f32(self.pitch, 0.0);
        if pitch <= 0.0 {
            self.phase = len as f64;
            return None;
        }
        let inc = f64::from(pitch * (self.clip.sample_rate as f32 / sr));
        if !inc.is_finite() || inc <= 0.0 {
            self.phase = len as f64;
            return None;
        }
        let idx = self.phase.floor() as usize;
        if idx >= len {
            return None;
        }
        let sample = if inc <= 1.05 {
            let a = sanitize_f32(self.clip.samples[idx], 0.0);
            let b = sanitize_f32(self.clip.samples[(idx + 1).min(len - 1)], 0.0);
            let frac = (self.phase - idx as f64) as f32;
            a + (b - a) * frac
        } else {
            // Scale-adaptive Blackman-windowed sinc anti-aliasing filter (zero RT allocations).
            let cutoff = 0.40 / inc;
            let half_taps: isize = ((8.0 * inc).ceil() as isize).clamp(12, 48);
            let half_w = half_taps as f64;
            let base = self.phase.floor() as isize;
            let max_i = (len - 1) as isize;
            let mut acc = 0.0f64;
            let mut wsum = 0.0f64;
            for k in -half_taps..=half_taps {
                let si = (base + k).clamp(0, max_i) as usize;
                let d = self.phase - (base + k) as f64;
                let w = blackman_sinc_weight(d, cutoff, half_w);
                acc += f64::from(sanitize_f32(self.clip.samples[si], 0.0)) * w;
                wsum += w;
            }
            if wsum.abs() > 1e-12 {
                (acc / wsum) as f32
            } else {
                0.0
            }
        };
        self.phase += inc;
        let filtered = if self.svf_cutoff_hz > 0.0 {
            // Exact `RBR!0x004d3a30..0x004d3b07` (`A3a-O7-3`): Chamberlin SVF LP with
            // `f = 2 * sin(cutoff * PI / sr)` (`7.123787e-5 = PI / 44100`), `1/Q = 0.945` (`0x7355c8`),
            // `low += f * band; high = q * input - low - q * band; band += f * high; out = clamp(low, -1, 1)`.
            const Q_INV: f32 = 0.945;
            let f = (2.0 * (self.svf_cutoff_hz * std::f32::consts::PI / sr).min(1.45).sin())
                .clamp(0.0, 1.9);
            self.svf_low += f * self.svf_band;
            let high = Q_INV * sample - self.svf_low - Q_INV * self.svf_band;
            self.svf_band += f * high;
            self.svf_low.clamp(-1.0, 1.0)
        } else {
            sample
        };
        let out = filtered * self.gain;
        Some(if out.is_finite() { out } else { 0.0 })
    }
}

/// Zero-`Arc` scalar voice for `IMPACT::GRUS` stone pings referencing `MixerState::gravel_pings`
/// by index, guaranteeing gravel pings never consume retirement capacity or stall over any run length.
#[derive(Debug, Clone, Copy)]
struct GravelPingVoice {
    clip_idx: usize,
    phase: f64,
    gain: f32,
    pitch: f32,
    pan: f32,
}

impl GravelPingVoice {
    #[inline]
    fn next_sample(&mut self, clips: &[Arc<AudioClip>], out_rate: f32) -> Option<f32> {
        let clip = clips.get(self.clip_idx)?;
        let len = clip.samples.len();
        if len == 0 || clip.sample_rate == 0 || !self.phase.is_finite() {
            self.phase = len as f64;
            return None;
        }
        let sr = normalize_sample_rate(out_rate);
        let pitch = sanitize_f32(self.pitch, 0.0);
        if pitch <= 0.0 {
            self.phase = len as f64;
            return None;
        }
        let inc = f64::from(pitch * (clip.sample_rate as f32 / sr));
        if !inc.is_finite() || inc <= 0.0 {
            self.phase = len as f64;
            return None;
        }
        let idx = self.phase.floor() as usize;
        if idx >= len {
            return None;
        }
        let sample = if inc <= 1.05 {
            let a = sanitize_f32(clip.samples[idx], 0.0);
            let b = sanitize_f32(clip.samples[(idx + 1).min(len - 1)], 0.0);
            let frac = (self.phase - idx as f64) as f32;
            a + (b - a) * frac
        } else {
            let cutoff = 0.40 / inc;
            let half_taps: isize = ((8.0 * inc).ceil() as isize).clamp(12, 48);
            let half_w = half_taps as f64;
            let base = self.phase.floor() as isize;
            let max_i = (len - 1) as isize;
            let mut acc = 0.0f64;
            let mut wsum = 0.0f64;
            for k in -half_taps..=half_taps {
                let si = (base + k).clamp(0, max_i) as usize;
                let d = self.phase - (base + k) as f64;
                let w = blackman_sinc_weight(d, cutoff, half_w);
                acc += f64::from(sanitize_f32(clip.samples[si], 0.0)) * w;
                wsum += w;
            }
            if wsum.abs() > 1e-12 {
                (acc / wsum) as f32
            } else {
                0.0
            }
        };
        self.phase += inc;
        let out = sample * self.gain;
        Some(if out.is_finite() { out } else { 0.0 })
    }
}

#[derive(Debug, Clone)]
struct WheelRoadBank {
    surface_normal: [Option<LoopingVoice>; 3],
    surface_skid: [Option<LoopingVoice>; 3],
    rumble: Option<LoopingVoice>,
    phase_stagger: f64,
    smooth_roll: [f32; 3],
    smooth_skid: [f32; 3],
    smooth_rumble: f32,
}

impl WheelRoadBank {
    fn new(
        normal_clips: &[Option<Arc<AudioClip>>; 3],
        skid_clips: &[Option<Arc<AudioClip>>; 3],
        rumble: Option<Arc<AudioClip>>,
        phase_stagger: f64,
    ) -> Self {
        let init_voice = |opt: &Option<Arc<AudioClip>>| {
            opt.as_ref().and_then(|c| {
                let mut v = LoopingVoice::new(Arc::clone(c))?;
                let span = (v.loop_end - v.loop_start).max(1.0);
                v.phase = v.loop_start + (phase_stagger % 1.0) * span;
                Some(v)
            })
        };
        Self {
            surface_normal: [
                init_voice(&normal_clips[0]),
                init_voice(&normal_clips[1]),
                init_voice(&normal_clips[2]),
            ],
            surface_skid: [
                init_voice(&skid_clips[0]),
                init_voice(&skid_clips[1]),
                init_voice(&skid_clips[2]),
            ],
            rumble: init_voice(&rumble),
            phase_stagger,
            smooth_roll: [0.0; 3],
            smooth_skid: [0.0; 3],
            smooth_rumble: 0.0,
        }
    }

    fn set_rumble(&mut self, rumble: Option<Arc<AudioClip>>, phase_stagger: f64) {
        self.phase_stagger = phase_stagger;
        self.rumble = rumble.and_then(|c| {
            let mut v = LoopingVoice::new(c)?;
            let span = (v.loop_end - v.loop_start).max(1.0);
            v.phase = v.loop_start + (phase_stagger % 1.0) * span;
            Some(v)
        });
    }

    fn reset(&mut self) {
        let stagger = self.phase_stagger % 1.0;
        for v in self.surface_normal.iter_mut().flatten() {
            let span = (v.loop_end - v.loop_start).max(1.0);
            v.phase = v.loop_start + stagger * span;
        }
        for v in self.surface_skid.iter_mut().flatten() {
            let span = (v.loop_end - v.loop_start).max(1.0);
            v.phase = v.loop_start + stagger * span;
        }
        if let Some(r) = &mut self.rumble {
            let span = (r.loop_end - r.loop_start).max(1.0);
            r.phase = r.loop_start + stagger * span;
        }
        self.smooth_roll = [0.0; 3];
        self.smooth_skid = [0.0; 3];
        self.smooth_rumble = 0.0;
    }
}

/// Exact retail `CDXSound::SetVolume` (`RBR!0x004d2740` + `0x004d2060`) linear-amplitude transfer
/// curve for a `0.0..=1.0` mixer slider:
/// - `v < 0.0001` (`f64 @ 0x007353a0`): muted (`0.0`, `DSBVOLUME_MIN = -10000 mB`)
/// - `v >= 1.0`: unity (`1.0`, `0 mB`)
/// - otherwise: `dB = 6.0 * log2(v)` => linear amplitude `10^(6*log2(v)/20) = v^(0.3 / log10(2)) = v^0.99657843`.
///
/// Provenance: rbr_sse_non4gb:0x004d2740, rbr_sse_non4gb:0x004d2060
#[must_use]
pub fn rbr_slider_to_linear_gain(v: f32) -> f32 {
    if !v.is_finite() || v < 0.0001 {
        return 0.0;
    }
    if v >= 1.0 {
        return 1.0;
    }
    // `6.0 / (20.0 * log10(2.0)) = 0.996_578_428_466_208_7`
    v.powf(0.996_578_43).clamp(0.0, 1.0)
}

/// Retail 6-channel audio mixer gains (`SSoundSettings` @ `0x01660df8`, `RBR!0x005868e0`) plus
/// `OSND_INCAR` (`0x01660e28`, Force In-Car Sound, `RBR!0x004b0de9`).
///
/// Provenance: rbr_sse_non4gb:0x005868e0, rbr_sse_non4gb:0x00595690, rbr_sse_non4gb:0x0056ce30, rbr_sse_non4gb:0x004b0de9
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AudioMixerGains {
    /// `ENG_VOL` (`0.0..=1.0`, retail default `0.90`).
    pub engine: f32,
    /// `CODRV_VOL` (`0.0..=1.0`, retail default `0.90`).
    pub codriver: f32,
    /// `EFF_VOL` (`0.0..=1.0`, retail default `0.90`).
    pub effects: f32,
    /// `MUS_VOL` (`0.0..=1.0`, retail default `0.90`).
    pub music: f32,
    /// `TIRE_VOL` (`0.0..=1.0`, retail default `0.90`).
    pub tyres: f32,
    /// `RPLMUS_VOL` (`0.0..=1.0`, retail default `0.90`).
    pub replay_music: f32,
    /// `OSND_INCAR` (`0x01660e28`, retail default `false`): forces interior engine/cabin acoustics
    /// when not in Replay (`game_mode != 8`).
    pub force_in_car_sound: bool,
}

impl Default for AudioMixerGains {
    fn default() -> Self {
        Self::retail_default()
    }
}

impl AudioMixerGains {
    /// Retail `SSoundSettings::ResetDefaults` (`RBR!0x005868e0`): all 6 channels at `0.90`, `OSND_INCAR = false`.
    #[must_use]
    pub const fn retail_default() -> Self {
        Self {
            engine: 0.90,
            codriver: 0.90,
            effects: 0.90,
            music: 0.90,
            tyres: 0.90,
            replay_music: 0.90,
            force_in_car_sound: false,
        }
    }

    /// Unity (`1.0`) pass-through gains for headless/synthetic mixer tests.
    #[must_use]
    pub const fn unity() -> Self {
        Self {
            engine: 1.0,
            codriver: 1.0,
            effects: 1.0,
            music: 1.0,
            tyres: 1.0,
            replay_music: 1.0,
            force_in_car_sound: false,
        }
    }

    /// Builds [`AudioMixerGains`] from a decoded binary `.rbr` `NUOS` (`'SOUN'`) profile chunk.
    #[must_use]
    pub fn from_rbr_sound(s: &rbr_formats::profile::RbrSoundSettings) -> Self {
        Self {
            engine: sanitize_f32(s.eng_vol, 0.90).clamp(0.0, 1.0),
            codriver: sanitize_f32(s.codrv_vol, 0.90).clamp(0.0, 1.0),
            effects: sanitize_f32(s.eff_vol, 0.90).clamp(0.0, 1.0),
            music: sanitize_f32(s.mus_vol, 0.90).clamp(0.0, 1.0),
            tyres: sanitize_f32(s.tire_vol, 0.90).clamp(0.0, 1.0),
            replay_music: sanitize_f32(s.rplmus_vol, 0.90).clamp(0.0, 1.0),
            force_in_car_sound: s.force_in_car_sound,
        }
    }

    /// Parses an `[AUDIO]` INI section (from `controls.ini`) on top of `base` defaults.
    #[must_use]
    pub fn from_ini_section(sec: &rbr_formats::ini::IniSection, base: Self) -> Self {
        let mut out = base;
        if let Some(v) = sec.get_f32("engine_vol").filter(|v| v.is_finite()) {
            out.engine = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("codriver_vol").filter(|v| v.is_finite()) {
            out.codriver = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("effects_vol").filter(|v| v.is_finite()) {
            out.effects = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("music_vol").filter(|v| v.is_finite()) {
            out.music = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("tyres_vol").filter(|v| v.is_finite()) {
            out.tyres = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("replay_music_vol").filter(|v| v.is_finite()) {
            out.replay_music = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_bool("force_in_car_sound") {
            out.force_in_car_sound = v;
        }
        out
    }

    /// Formats the deterministic `[AUDIO]` INI section written into `controls.ini`.
    #[must_use]
    pub fn format_ini_section(&self) -> String {
        format!(
            "[AUDIO]\nengine_vol = {:.2}\ncodriver_vol = {:.2}\neffects_vol = {:.2}\nmusic_vol = {:.2}\ntyres_vol = {:.2}\nreplay_music_vol = {:.2}\nforce_in_car_sound = {}\n",
            sanitize_f32(self.engine, 0.90).clamp(0.0, 1.0),
            sanitize_f32(self.codriver, 0.90).clamp(0.0, 1.0),
            sanitize_f32(self.effects, 0.90).clamp(0.0, 1.0),
            sanitize_f32(self.music, 0.90).clamp(0.0, 1.0),
            sanitize_f32(self.tyres, 0.90).clamp(0.0, 1.0),
            sanitize_f32(self.replay_music, 0.90).clamp(0.0, 1.0),
            u8::from(self.force_in_car_sound),
        )
    }

    #[must_use]
    pub fn sanitized(self) -> Self {
        Self {
            engine: sanitize_f32(self.engine, 0.90).clamp(0.0, 1.0),
            codriver: sanitize_f32(self.codriver, 0.90).clamp(0.0, 1.0),
            effects: sanitize_f32(self.effects, 0.90).clamp(0.0, 1.0),
            music: sanitize_f32(self.music, 0.90).clamp(0.0, 1.0),
            tyres: sanitize_f32(self.tyres, 0.90).clamp(0.0, 1.0),
            replay_music: sanitize_f32(self.replay_music, 0.90).clamp(0.0, 1.0),
            force_in_car_sound: self.force_in_car_sound,
        }
    }
}

/// Exact 4 retail 11-event `[CAR%d::EXHAUSTNEW]` pop sequencer tables from
/// `RichardBurnsRally_SSE.exe!0x007c3808` (`0x007318e4`, `0x00731914`, `0x00731944`, `0x00731974`),
/// stepped at `44,100 Hz` by `RBR!0x004b0940` -> `0x004af180` (`(clip_idx, delay_samples_44k)`).
///
/// Provenance: rbr_sse_non4gb:0x004b0940, rbr_sse_non4gb:0x004af180
pub const RETAIL_EXHAUST_POP_SEQS: [[(u8, u16); 12]; 4] = [
    [
        (0, 904),
        (5, 932),
        (2, 1032),
        (1, 2379),
        (2, 1632),
        (3, 1729),
        (4, 1489),
        (5, 617),
        (6, 770),
        (7, 1800),
        (8, 2930),
        (9, 0),
    ],
    [
        (10, 904),
        (9, 1032),
        (8, 2379),
        (7, 932),
        (6, 2930),
        (5, 1632),
        (4, 1729),
        (3, 1489),
        (2, 617),
        (1, 770),
        (0, 1800),
        (9, 0),
    ],
    [
        (7, 1800),
        (2, 1632),
        (0, 904),
        (2, 1032),
        (5, 932),
        (1, 2379),
        (3, 1729),
        (8, 2930),
        (4, 1489),
        (5, 617),
        (6, 770),
        (9, 0),
    ],
    [
        (10, 904),
        (9, 932),
        (8, 1032),
        (7, 2379),
        (6, 1632),
        (5, 1729),
        (4, 1489),
        (3, 617),
        (2, 770),
        (1, 1800),
        (0, 2930),
        (5, 0),
    ],
];

/// Continuous mechanical-damage telemetry feeding lock-free RT car SFX voices (zero RT allocs):
/// - `radiator_leak_01`: drives looping `cooler.wav` (`RBR!0x004ad2b0`, `>= 0.004`, `1..5 m`)
/// - `wheel_broken_omega`: per-wheel `|omega|` when `!driveshaft_intact[w]` (`RBR!0x004d7590`, `> 10 rad/s`)
/// - `dogring_rattle_freq_hz` / `dogring_rattle_vol`: damaged-gearbox rattle (`RBR!0x004d3510`, interior-only 2D)
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CarAudioExtras {
    pub radiator_leak_01: f32,
    pub wheel_broken_omega: [f32; 4],
    pub dogring_rattle_freq_hz: f32,
    pub dogring_rattle_vol: f32,
}

impl CarAudioExtras {
    #[must_use]
    pub fn sanitized(self) -> Self {
        Self {
            radiator_leak_01: sanitize_f32(self.radiator_leak_01, 0.0).clamp(0.0, 1.0),
            wheel_broken_omega: self
                .wheel_broken_omega
                .map(|w| sanitize_f32(w, 0.0).abs().clamp(0.0, 500.0)),
            dogring_rattle_freq_hz: sanitize_f32(self.dogring_rattle_freq_hz, 0.0).clamp(0.0, 1000.0),
            dogring_rattle_vol: sanitize_f32(self.dogring_rattle_vol, 0.0).clamp(0.0, 1.0),
        }
    }
}

/// Complete real-time audio mixer state (executed on the `cpal` callback or offline test thread).
pub struct MixerState {
    pub sample_rate: f32,
    pub params: AudioVehicleParams,
    /// Per-bus retail 6-channel mixer gains & `OSND_INCAR` flag (defaults to unity for headless tests).
    pub mixer_gains: AudioMixerGains,
    /// Continuous mechanical-damage car SFX parameters (radiator leak, broken driveshafts, dogring rattle).
    pub car_extras: CarAudioExtras,
    pub engine: EngineSynth,
    wheel_banks: [WheelRoadBank; 4],
    water_skid: Option<LoopingVoice>,
    wall_scrape: Option<LoopingVoice>,
    gear_grind: Option<LoopingVoice>,
    ambient_wind: Option<LoopingVoice>,
    ambient_crowd: Option<LoopingVoice>,
    heli_interior: Option<LoopingVoice>,
    heli_exterior: Option<LoopingVoice>,
    dc_ambient_voices: [Option<StereoLoopingVoice>; 3],
    dc_ambient_last_slot: u8,
    smooth_dc_ambient_gains: [f32; 3],
    service_bg: Option<LoopingVoice>,
    music_frontend: Option<StereoLoopingVoice>,
    music_service_park: Option<StereoLoopingVoice>,
    music_replay_tracks: Vec<StereoLoopingVoice>,
    active_replay_track: usize,
    prev_music_mode: MusicMode,
    gravel_pings: Vec<Arc<AudioClip>>,
    gravel_voices: [Option<GravelPingVoice>; MAX_GRAVEL_VOICES],
    bird_clips: Vec<Arc<AudioClip>>,
    bird_voices: [Option<GravelPingVoice>; MAX_AMBIENT_POINT_VOICES],
    bird_countdown: i32,
    bird_next_idx: usize,
    bird_rng: u32,
    service_fx_clips: Vec<Arc<AudioClip>>,
    service_fx_voices: [Option<GravelPingVoice>; MAX_AMBIENT_POINT_VOICES],
    service_fx_countdown: i32,
    service_fx_rng: u32,
    /// Off-road brush scrape scheduler (`RBR!0x004ace10`, 7 `Impact/Offroad/01..07.wav` clips, zero RT alloc).
    offroad_brush_clips: Vec<Arc<AudioClip>>,
    offroad_brush_voices: [Option<GravelPingVoice>; MAX_AMBIENT_POINT_VOICES],
    offroad_brush_countdown: i32,
    offroad_brush_rng: u32,
    /// Legacy `[CAR::IGNITION]` starter WAV fallback (`RBR!0x004ad090`, NGP `0x4ad199` maxDist=10 m).
    ignition_starter: Option<LoopingVoice>,
    ignition_active: bool,
    smooth_ignition_gain: f32,
    /// Looping radiator steam WAV (`cooler.wav`, `RBR!0x004ad2b0`, NGP `0x004ad37e` `1..5 m`).
    cooler_steam: Option<LoopingVoice>,
    smooth_cooler_gain: f32,
    /// Broken driveshaft rotational clicks (`[CAR::DRIVESHAFT]`, `RBR!0x004d7590`, zero RT alloc).
    driveshaft_clips: Vec<Arc<AudioClip>>,
    driveshaft_voices: [Option<GravelPingVoice>; 4],
    driveshaft_accum: [f32; 4],
    driveshaft_rng: u32,
    /// Damaged gearbox interior-only dogring rattle (`[CAR::DOGRINGS]`, `RBR!0x004d3510`, zero RT alloc).
    dogring_rattle_clips: Vec<Arc<AudioClip>>,
    dogring_rattle_voices: [Option<GravelPingVoice>; 4],
    dogring_rattle_accum: f32,
    dogring_rattle_rng: u32,
    /// 11-event `[CAR%d::EXHAUSTNEW]` pop sequencer (`RBR!0x004b0940` -> `0x004af180`, zero RT alloc).
    exhaust_pops_new_clips: Vec<Arc<AudioClip>>,
    exhaust_seq_voice: Option<GravelPingVoice>,
    exhaust_seq_active: bool,
    exhaust_seq_id: u8,
    exhaust_seq_step: u8,
    exhaust_seq_countdown_44k: f32,
    /// Truncated integer RPM (`__ftol2`, `RBR!0x004b0895..0x004b08a6`, `A3a-O5-6`) from the
    /// previous telemetry update, paired with `exhaust_seq_last_raw_rpm` to ignore duplicate
    /// RT-block renders of the same physics frame.
    exhaust_seq_prev_rpm_int: i32,
    exhaust_seq_last_raw_rpm: f32,
    rain_synth: ProceduralRainSynth,
    interior_lp_l: RetailInteriorLp,
    interior_lp_r: RetailInteriorLp,
    amp_sounds: AudioAmpSounds,
    distance_envelopes: IngameDistanceEnvelopes,
    gravel_ping_countdown: i32,
    gravel_rng: u32,
    wall_refl_buf: Vec<f32>,
    wall_refl_write: usize,
    wall_refl_lp_l: f32,
    wall_refl_lp_r: f32,
    /// Dual-tap crossfade state (`RBR!0x004accc5..0x004acce2`) eliminating delay-tap clicks on
    /// `.dls` spline reflection distance motion and interior↔exterior switches (zero RT allocs).
    wall_refl_tap_l_cur: usize,
    wall_refl_tap_l_prev: usize,
    wall_refl_xfade_l: f32,
    wall_refl_tap_r_cur: usize,
    wall_refl_tap_r_prev: usize,
    wall_refl_xfade_r: f32,
    wall_refl_taps_init: bool,
    one_shots: Vec<OneShotVoice>,
    codriver_queue: VecDeque<QueuedSpeechClip>,
    active_codriver: Option<OneShotVoice>,
    codriver_gap_samples: usize,
    codriver_env: f32,
    /// Dedicated 1-slot heavy-impact vocal reaction voice (`ugh.wav`/`ughhard.wav`, interior only,
    /// overlays cleanly without stomping `codriver_queue` or `active_codriver`).
    impact_reaction_voice: Option<OneShotVoice>,
    /// Dedicated UI-bus sequential co-driver preview queue for the in-game Pacenote Editor.
    /// Advances even while `vehicle_paused == true` without touching stage `codriver_queue` or
    /// ducking music (worst-case `live_clip_count` = 24 + 32 + 1 + 1 + 16 + 1 = 75 << 256).
    codriver_preview_queue: VecDeque<Arc<AudioClip>>,
    active_codriver_preview: Option<OneShotVoice>,
    codriver_preview_gap_samples: usize,
    /// Pre-allocated retirement queue so expired/evicted/cleared `Arc<AudioClip>`s are never
    /// deallocated on the RT audio thread.
    retired_clips: Vec<Arc<AudioClip>>,
    // Smoothers to avoid zipper noise on frame-rate telemetry updates
    smooth_rpm: f32,
    smooth_throttle: f32,
    smooth_doppler: f32,
    smooth_source_pan: f32,
    smooth_water_gain: f32,
    smooth_scrape_gain: f32,
    smooth_grind_gain: f32,
    smooth_grind_pitch: f32,
    smooth_wind_gain: f32,
    smooth_crowd_gain: f32,
    smooth_heli_gain: f32,
    smooth_service_bg_gain: f32,
    smooth_refl_l: f32,
    smooth_refl_r: f32,
    smooth_music_fe: f32,
    smooth_music_sp: f32,
    smooth_music_rp: f32,
    smooth_vehicle_gate: f32,
    smooth_duck: f32,
    /// Replay camera-to-car proximity music duck (`RBR!0x004d4980`: `max(0.5, d*0.01)` for `d < 100 m`).
    smooth_replay_music_duck: f32,
    /// Replay camera-to-car proximity ambient duck (`RBR!0x004aaf50..0x004ab058`: `d*0.01` when `!tv_cam`).
    smooth_replay_amb_duck: f32,
    smooth_master_vol: f32,
}

impl MixerState {
    #[must_use]
    pub fn new(
        sample_rate: f32,
        mut engine: EngineSynth,
        normal_clips: [Option<Arc<AudioClip>>; 3],
        skid_clips: [Option<Arc<AudioClip>>; 3],
    ) -> Self {
        let sr = normalize_sample_rate(sample_rate);
        engine.prepare(sr);
        let mut rain_synth = ProceduralRainSynth::default();
        rain_synth.prepare(sr);
        let refl_len = reflection_buffer_len(sr);
        let wheel_banks = [
            WheelRoadBank::new(&normal_clips, &skid_clips, None, 0.00),
            WheelRoadBank::new(&normal_clips, &skid_clips, None, 0.27),
            WheelRoadBank::new(&normal_clips, &skid_clips, None, 0.53),
            WheelRoadBank::new(&normal_clips, &skid_clips, None, 0.79),
        ];
        Self {
            sample_rate: sr,
            params: AudioVehicleParams::default(),
            mixer_gains: AudioMixerGains::unity(),
            car_extras: CarAudioExtras::default(),
            engine,
            wheel_banks,
            water_skid: None,
            wall_scrape: None,
            gear_grind: None,
            ambient_wind: None,
            ambient_crowd: None,
            heli_interior: None,
            heli_exterior: None,
            dc_ambient_voices: [None, None, None],
            dc_ambient_last_slot: 0,
            smooth_dc_ambient_gains: [0.0; 3],
            service_bg: None,
            music_frontend: None,
            music_service_park: None,
            music_replay_tracks: Vec::new(),
            active_replay_track: 0,
            prev_music_mode: MusicMode::Off,
            gravel_pings: Vec::new(),
            gravel_voices: [None; MAX_GRAVEL_VOICES],
            bird_clips: Vec::new(),
            bird_voices: [None; MAX_AMBIENT_POINT_VOICES],
            bird_countdown: (sr * 2.0) as i32,
            bird_next_idx: 0,
            bird_rng: 0x5B17_C3D1,
            service_fx_clips: Vec::new(),
            service_fx_voices: [None; MAX_AMBIENT_POINT_VOICES],
            service_fx_countdown: (sr * 1.5) as i32,
            service_fx_rng: 0x9E37_79B9,
            offroad_brush_clips: Vec::new(),
            offroad_brush_voices: [None; MAX_AMBIENT_POINT_VOICES],
            offroad_brush_countdown: 0,
            offroad_brush_rng: 0x6D2B_79F5,
            ignition_starter: None,
            ignition_active: false,
            smooth_ignition_gain: 0.0,
            cooler_steam: None,
            smooth_cooler_gain: 0.0,
            driveshaft_clips: Vec::new(),
            driveshaft_voices: [None; 4],
            driveshaft_accum: [0.0; 4],
            driveshaft_rng: 0x1B87_3593,
            dogring_rattle_clips: Vec::new(),
            dogring_rattle_voices: [None; 4],
            dogring_rattle_accum: 0.0,
            dogring_rattle_rng: 0x45D9_F3B1,
            exhaust_pops_new_clips: Vec::new(),
            exhaust_seq_voice: None,
            exhaust_seq_active: false,
            exhaust_seq_id: 0,
            exhaust_seq_step: 0,
            exhaust_seq_countdown_44k: 0.0,
            exhaust_seq_prev_rpm_int: 1100,
            exhaust_seq_last_raw_rpm: 1100.0,
            rain_synth,
            interior_lp_l: RetailInteriorLp::new(sr, 1000.0),
            interior_lp_r: RetailInteriorLp::new(sr, 1000.0),
            amp_sounds: AudioAmpSounds::unity(),
            distance_envelopes: IngameDistanceEnvelopes::default(),
            gravel_ping_countdown: 2400,
            gravel_rng: 0xA341_316C,
            wall_refl_buf: vec![0.0; refl_len],
            wall_refl_write: 0,
            wall_refl_lp_l: 0.0,
            wall_refl_lp_r: 0.0,
            wall_refl_tap_l_cur: 1,
            wall_refl_tap_l_prev: 1,
            wall_refl_xfade_l: 1.0,
            wall_refl_tap_r_cur: 1,
            wall_refl_tap_r_prev: 1,
            wall_refl_xfade_r: 1.0,
            wall_refl_taps_init: false,
            one_shots: Vec::with_capacity(MAX_ONE_SHOTS),
            codriver_queue: VecDeque::with_capacity(MAX_CODRIVER_QUEUE),
            active_codriver: None,
            codriver_gap_samples: 0,
            codriver_env: 0.0,
            impact_reaction_voice: None,
            codriver_preview_queue: VecDeque::with_capacity(MAX_CODRIVER_PREVIEW_QUEUE),
            active_codriver_preview: None,
            codriver_preview_gap_samples: 0,
            retired_clips: Vec::with_capacity(MAX_RETIRED_CLIPS),
            smooth_rpm: 1100.0,
            smooth_throttle: 0.0,
            smooth_doppler: 1.0,
            smooth_source_pan: 0.0,
            smooth_water_gain: 0.0,
            smooth_scrape_gain: 0.0,
            smooth_grind_gain: 0.0,
            smooth_grind_pitch: 1.0,
            smooth_wind_gain: 0.0,
            smooth_crowd_gain: 0.0,
            smooth_heli_gain: 0.0,
            smooth_service_bg_gain: 0.0,
            smooth_refl_l: 0.0,
            smooth_refl_r: 0.0,
            smooth_music_fe: 0.0,
            smooth_music_sp: 0.0,
            smooth_music_rp: 0.0,
            smooth_vehicle_gate: 1.0,
            smooth_duck: 1.0,
            smooth_replay_music_duck: 1.0,
            smooth_replay_amb_duck: 1.0,
            smooth_master_vol: 0.85,
        }
    }

    /// Pre-prepares all DSP chains, filters, and reflection delay buffers for the negotiated device
    /// sample rate off the real-time audio thread (guarantees 0 RT allocations on callback #1).
    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        self.sample_rate = sr;
        self.engine.prepare(sr);
        self.rain_synth.prepare(sr);
        self.interior_lp_l.prepare(sr, 1000.0);
        self.interior_lp_r.prepare(sr, 1000.0);
        let needed_refl = reflection_buffer_len(sr);
        if self.wall_refl_buf.len() != needed_refl {
            self.wall_refl_buf.resize(needed_refl, 0.0);
            self.wall_refl_buf.fill(0.0);
            self.wall_refl_write = 0;
            self.wall_refl_taps_init = false;
            self.wall_refl_xfade_l = 1.0;
            self.wall_refl_xfade_r = 1.0;
        }
    }

    /// Applies retail `audio.ini` `[AMP::SOUNDS]` multipliers and optional 10-band Car EQ
    /// (`[OPTIONS::SOUNDS] EnableEQOnCars`, `[EQ_*::CAR1..CAR8]`, `RBR!0x004d4a70` / `0x004dda40`).
    #[must_use]
    pub fn with_audio_ini(mut self, cfg: &AudioIniConfig, car_slot: Option<usize>) -> Self {
        self.amp_sounds = cfg.amp;
        let idx = car_slot.unwrap_or(0).min(7);
        self.engine.configure_car_eq(
            cfg.enable_eq_on_cars,
            cfg.eq_noload[idx],
            cfg.eq_fullload[idx],
        );
        self
    }

    /// Applies parsed `Audio/Ingame.ini` `[SOUNDDEF::*]` 3D distance attenuation envelopes
    /// (`RBR!0x004d4a70`) to non-FMOD stage buses with zero RT allocations.
    #[must_use]
    pub fn with_ingame_sound_defs(mut self, defs: &IngameSoundDefs) -> Self {
        self.distance_envelopes = IngameDistanceEnvelopes::from_ini(defs);
        self
    }

    #[cfg(test)]
    pub(crate) fn set_ingame_sound_defs(&mut self, defs: &IngameSoundDefs) {
        self.distance_envelopes = IngameDistanceEnvelopes::from_ini(defs);
    }

    /// Compatibility builder retained for callers constructing `MixerState`; discrete FMOD events
    /// now render natively inside `FmodBankSynth` with full stereo, bus DSP, and view lifetime.
    #[must_use]
    pub fn with_fmod_oneshots(self, _oneshots: Option<FmodOneShotBank>) -> Self {
        self
    }

    /// Attaches shipped `Plugins/DirectorsCut/data/sounds/{heli1,heli2,crowd1}.wav` loops
    /// (`DirectorsCut.dll!0x10086b30`, `A3a-O1-2`) in native full-length stereo for lock-free
    /// zero-allocation ambient playback.
    #[must_use]
    pub fn with_dc_ambient_clips(mut self, clips: [Option<Arc<StereoAudioClip>>; 3]) -> Self {
        self.dc_ambient_voices = clips.map(|c| c.and_then(StereoLoopingVoice::from_stereo_full));
        self
    }

    /// Attaches spatial ambient, water, wall-scrape, rumble, stereo music, and `IMPACT::GRUS`
    /// wheelhouse stone ping pools.
    #[must_use]
    pub fn with_ambient_clips(mut self, clips: AmbientAudioClips) -> Self {
        self.water_skid = clips.water_skid.and_then(LoopingVoice::new);
        self.wall_scrape = clips.wall_scrape.and_then(LoopingVoice::new);
        self.gear_grind = clips.gear_grind.and_then(LoopingVoice::new);
        self.ambient_wind = clips.wind.and_then(LoopingVoice::new);
        self.ambient_crowd = clips.crowd.and_then(LoopingVoice::new);
        self.heli_interior = clips
            .heli_interior
            .and_then(|c| LoopingVoice::new_with_loop_points(c, clips.heli_interior_loop));
        self.heli_exterior = clips
            .heli_exterior
            .and_then(|c| LoopingVoice::new_with_loop_points(c, clips.heli_exterior_loop));
        self.service_bg = clips.service_bg.and_then(LoopingVoice::new);
        self.bird_clips = clips
            .birds
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        self.service_fx_clips = clips
            .service_fx
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        self.offroad_brush_clips = clips
            .offroad_brush
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        self.ignition_starter = clips.ignition_starter.and_then(LoopingVoice::new);
        self.cooler_steam = clips.cooler_steam.and_then(LoopingVoice::new);
        self.driveshaft_clips = clips
            .driveshaft_clicks
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        self.dogring_rattle_clips = clips
            .dogring_rattle
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        self.exhaust_pops_new_clips = clips
            .exhaust_pops_new
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        for (i, wb) in self.wheel_banks.iter_mut().enumerate() {
            wb.set_rumble(clips.rumble.clone(), i as f64 * 0.27);
        }
        self.music_frontend = clips
            .music_frontend_stereo
            .and_then(StereoLoopingVoice::from_stereo)
            .or_else(|| clips.music_frontend.and_then(StereoLoopingVoice::from_mono));
        self.music_service_park = clips
            .music_service_park_stereo
            .and_then(StereoLoopingVoice::from_stereo)
            .or_else(|| {
                clips
                    .music_service_park
                    .and_then(StereoLoopingVoice::from_mono)
            });
        let mut replay_tracks: Vec<StereoLoopingVoice> = clips
            .music_replay_tracks
            .into_iter()
            .filter_map(StereoLoopingVoice::from_stereo)
            .collect();
        if replay_tracks.is_empty()
            && let Some(single) = clips
                .music_replay_stereo
                .and_then(StereoLoopingVoice::from_stereo)
                .or_else(|| clips.music_replay.and_then(StereoLoopingVoice::from_mono))
        {
            replay_tracks.push(single);
        }
        self.music_replay_tracks = replay_tracks;
        self.active_replay_track = 0;
        self.gravel_pings = clips
            .gravel_pings
            .into_iter()
            .filter(|c| c.sample_rate > 0 && !c.samples.is_empty())
            .collect();
        self
    }

    pub fn set_params(&mut self, params: AudioVehicleParams) {
        self.params = params;
    }

    /// Starts the retail 11-event `[CAR%d::EXHAUSTNEW]` pop sequencer (`RBR!0x004b0940` -> `0x004af180`)
    /// if not already active (strictly zero RT allocations).
    pub fn trigger_exhaust_pop_sequence(&mut self, seed: u8) {
        if self.exhaust_seq_active || self.exhaust_pops_new_clips.is_empty() {
            return;
        }
        self.exhaust_seq_active = true;
        self.exhaust_seq_id = seed & 3;
        self.exhaust_seq_step = 0;
        self.exhaust_seq_countdown_44k = 0.0;
        let min_rpm = sanitize_f32(self.params.engine_min_rpm, 500.0).clamp(100.0, 2000.0);
        let rpm_init = sanitize_f32(self.params.engine_rpm, 1100.0).clamp(min_rpm, 9000.0);
        self.exhaust_seq_prev_rpm_int = rpm_init as i32;
        self.exhaust_seq_last_raw_rpm = rpm_init;
    }

    /// True when the dedicated 1-slot heavy-impact vocal reaction voice is currently playing.
    #[must_use]
    pub fn has_active_impact_reaction(&self) -> bool {
        self.impact_reaction_voice.is_some()
    }

    /// Number of clips currently held live by one-shots or co-driver speech (stage + UI preview).
    #[must_use]
    pub fn live_clip_count(&self) -> usize {
        self.one_shots.len()
            + self.codriver_queue.len()
            + usize::from(self.active_codriver.is_some())
            + usize::from(self.impact_reaction_voice.is_some())
            + self.codriver_preview_queue.len()
            + usize::from(self.active_codriver_preview.is_some())
    }

    /// True when the pre-allocated retirement sink has guaranteed space for every currently-live
    /// clip PLUS at least one additional admitted clip, proving that neither `mix_interleaved` nor
    /// `reset_stage_state` can ever drop/free an `Arc<AudioClip>` on the RT audio thread.
    #[must_use]
    pub fn has_retirement_headroom(&self) -> bool {
        self.retired_clips.len() + self.live_clip_count() < self.retired_clips.capacity()
    }

    #[inline]
    fn retire_clip(&mut self, clip: Arc<AudioClip>) {
        debug_assert!(
            self.retired_clips.len() < self.retired_clips.capacity(),
            "retirement headroom invariant violated before retire_clip"
        );
        if self.retired_clips.len() < self.retired_clips.capacity() {
            self.retired_clips.push(clip);
        }
    }

    /// Moves retired clips into an off-thread reclamation buffer without allocating on the RT thread.
    pub fn drain_retired_into(&mut self, dst: &mut Vec<Arc<AudioClip>>) {
        while dst.len() < dst.capacity() {
            let Some(c) = self.retired_clips.pop() else {
                break;
            };
            dst.push(c);
        }
    }

    /// Drops retired clips (call off the real-time audio thread).
    pub fn reclaim_retired(&mut self) {
        self.retired_clips.clear();
    }

    /// Number of clips currently awaiting off-thread reclamation.
    #[must_use]
    pub fn retired_count(&self) -> usize {
        self.retired_clips.len()
    }

    /// Triggers a centered Stage one-shot clip (paused/reset with stage).
    pub fn play_one_shot(&mut self, clip: Arc<AudioClip>, gain: f32, pitch: f32) {
        self.play_one_shot_on_bus(clip, gain, pitch, 0.0, VoiceBus::Stage);
    }

    /// Triggers a stereo-panned Stage one-shot clip (`pan` in `[-1.0, 1.0]`).
    pub fn play_one_shot_panned(&mut self, clip: Arc<AudioClip>, gain: f32, pitch: f32, pan: f32) {
        self.play_one_shot_on_bus(clip, gain, pitch, pan, VoiceBus::Stage);
    }

    /// Triggers a crisp UI one-shot clip (unaffected by stage pause, stage reset, or co-driver ducking).
    pub fn play_ui_one_shot(&mut self, clip: Arc<AudioClip>, gain: f32, pitch: f32) {
        self.play_one_shot_on_bus(clip, gain, pitch, 0.0, VoiceBus::Ui);
    }

    /// Attempts to admit a one-shot clip while strictly upholding the RT zero-free retirement
    /// headroom invariant (`retired + live <= capacity`). Returns `Err(clip)` without dropping
    /// `clip` if retirement headroom is exhausted so RT callers can retain ownership in the mailbox.
    pub fn try_play_one_shot_on_bus(
        &mut self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
    ) -> Result<(), Arc<AudioClip>> {
        self.try_play_one_shot_with_origin(clip, gain, pitch, pan, bus, false)
    }

    /// Same as [`Self::try_play_one_shot_on_bus`], additionally tagging whether the sound originates
    /// outside the cabin so cockpit views apply retail's 1000 Hz interior LP (`RBR!0x004dde60`).
    pub fn try_play_one_shot_with_origin(
        &mut self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
        exterior_origin: bool,
    ) -> Result<(), Arc<AudioClip>> {
        self.try_play_one_shot_full(clip, gain, pitch, pan, bus, exterior_origin, DistanceBus::None)
    }

    /// Full one-shot admission with explicit interior-LP origin flag and `Audio/Ingame.ini` 3D
    /// distance attenuation bus (`RBR!0x004d4a70`).
    #[allow(clippy::too_many_arguments)]
    pub fn try_play_one_shot_full(
        &mut self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
        exterior_origin: bool,
        distance_bus: DistanceBus,
    ) -> Result<(), Arc<AudioClip>> {
        self.try_play_one_shot_filtered(
            clip,
            gain,
            pitch,
            pan,
            bus,
            exterior_origin,
            distance_bus,
            0.0,
        )
    }

    /// Full one-shot admission with optional Chamberlin SVF LP cutoff (`RBR!0x004d3a30`, `A3a-O7-3`).
    #[allow(clippy::too_many_arguments)]
    pub fn try_play_one_shot_filtered(
        &mut self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
        exterior_origin: bool,
        distance_bus: DistanceBus,
        svf_cutoff_hz: f32,
    ) -> Result<(), Arc<AudioClip>> {
        if clip.sample_rate == 0
            || clip.samples.is_empty()
            || !gain.is_finite()
            || gain <= 0.0
            || !pitch.is_finite()
            || pitch <= 0.0
        {
            if self.has_retirement_headroom() {
                self.retire_clip(clip);
                return Ok(());
            }
            return Err(clip);
        }
        if !self.has_retirement_headroom() {
            return Err(clip);
        }
        if self.one_shots.len() >= MAX_ONE_SHOTS {
            // Prefer evicting an oldest Stage voice before touching UI clicks.
            let evict_idx = self
                .one_shots
                .iter()
                .position(|v| v.bus == VoiceBus::Stage)
                .unwrap_or(0);
            let evicted = self.one_shots.remove(evict_idx);
            self.retire_clip(evicted.clip);
        }
        self.one_shots.push(OneShotVoice {
            clip,
            phase: 0.0,
            gain: gain.clamp(0.0, 2.0),
            pitch: pitch.clamp(0.25, 4.0),
            pan: sanitize_f32(pan, 0.0).clamp(-1.0, 1.0),
            bus,
            exterior_origin: exterior_origin && bus == VoiceBus::Stage,
            distance_bus: if bus == VoiceBus::Stage {
                distance_bus
            } else {
                DistanceBus::None
            },
            svf_cutoff_hz: sanitize_f32(svf_cutoff_hz, 0.0).max(0.0),
            svf_low: 0.0,
            svf_band: 0.0,
        });
        Ok(())
    }

    pub fn play_one_shot_on_bus(
        &mut self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
    ) {
        let _ = self.try_play_one_shot_on_bus(clip, gain, pitch, pan, bus);
    }

    /// Attempts to enqueue a co-driver pacenote clip while strictly upholding the RT zero-free
    /// retirement headroom invariant. Returns `Err(clip)` without dropping `clip` if headroom is exhausted.
    pub fn try_enqueue_codriver_clip(&mut self, clip: Arc<AudioClip>) -> Result<(), Arc<AudioClip>> {
        self.try_enqueue_speech_clip(clip, SpeechPriority::PaceNote, 0.92)
    }

    /// Priority-aware sequential speech enqueue (`PaceNote`, `Damage`, `Incident`), matching
    /// `RBR!0x004dd4d0` (`SpInsert`):
    /// - Higher priority (`Incident`, `Damage`) inserts ahead of queued lower-priority `PaceNote`s
    ///   while preserving FIFO order among equal-priority items (zero RT heap allocations).
    /// - When full, higher-priority items evict the oldest lowest-priority queued clip.
    pub fn try_enqueue_speech_clip(
        &mut self,
        clip: Arc<AudioClip>,
        priority: SpeechPriority,
        gain: f32,
    ) -> Result<(), Arc<AudioClip>> {
        self.try_enqueue_speech_clip_with_purge(clip, priority, gain, false)
    }

    /// Priority-aware speech enqueue with optional immediate queue + active-speech purge
    /// (`RBR!0x004dd4d0` `CDXSpeech::SpInsert`, `RBR!0x004b7d22..0x004b7d43` `CRallyIncidentSnd` for `SpectatorChopper`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004dd4d0
    pub fn try_enqueue_speech_clip_with_purge(
        &mut self,
        clip: Arc<AudioClip>,
        priority: SpeechPriority,
        gain: f32,
        purge_queue: bool,
    ) -> Result<(), Arc<AudioClip>> {
        if clip.sample_rate == 0 || clip.samples.is_empty() || !gain.is_finite() || gain <= 0.0 {
            if self.has_retirement_headroom() {
                self.retire_clip(clip);
                return Ok(());
            }
            return Err(clip);
        }
        if !self.has_retirement_headroom() {
            return Err(clip);
        }
        if purge_queue {
            self.clear_codriver_queue();
        }
        if self.codriver_queue.len() >= MAX_CODRIVER_QUEUE {
            // Prefer evicting the oldest lower-priority queued clip (e.g. PaceNote for Damage/Incident).
            if let Some(pos) = self
                .codriver_queue
                .iter()
                .position(|q| q.priority < priority)
                && let Some(evicted) = self.codriver_queue.remove(pos)
            {
                self.retire_clip(evicted.clip);
            } else {
                self.retire_clip(clip);
                return Ok(());
            }
        }
        // Retail `RBR!0x004dd4d0`: insert ahead of the first lower-priority item (FIFO within tier).
        let insert_idx = self
            .codriver_queue
            .iter()
            .position(|q| q.priority < priority)
            .unwrap_or(self.codriver_queue.len());
        self.codriver_queue.insert(
            insert_idx,
            QueuedSpeechClip {
                clip,
                priority,
                gain: gain.clamp(0.0, 2.0),
            },
        );
        Ok(())
    }

    /// Plays a heavy-impact vocal reaction (`ugh.wav`/`ughhard.wav`) when `interior_view == true`,
    /// purging active co-driver speech & queued stale pacenotes (`RBR!0x004b29d7..0x004b2a17`:
    /// `0x4dd600` + `vfn+0x10`) and retiring purged clips off-thread (zero RT frees).
    pub fn try_play_impact_reaction(
        &mut self,
        clip: Arc<AudioClip>,
        gain: f32,
    ) -> Result<(), Arc<AudioClip>> {
        let in_replay = self.params.in_replay || self.params.music_mode == MusicMode::Replay;
        let eff_interior =
            self.params.interior_view || (self.mixer_gains.force_in_car_sound && !in_replay);
        if clip.sample_rate == 0
            || clip.samples.is_empty()
            || !gain.is_finite()
            || gain <= 0.0
            || !eff_interior
        {
            if self.has_retirement_headroom() {
                self.retire_clip(clip);
                return Ok(());
            }
            return Err(clip);
        }
        if !self.has_retirement_headroom() {
            return Err(clip);
        }
        // Retail `CCollisionSnd` (`0x004b29fd`): clear speech queue & stop current phrase on heavy hit.
        self.clear_codriver_queue();
        if let Some(prev) = self.impact_reaction_voice.take() {
            self.retire_clip(prev.clip);
        }
        self.impact_reaction_voice = Some(OneShotVoice {
            clip,
            phase: 0.0,
            gain: gain.clamp(0.0, 2.0),
            pitch: 1.0,
            pan: 0.0,
            bus: VoiceBus::Stage,
            exterior_origin: false,
            distance_bus: DistanceBus::None,
            svf_cutoff_hz: 0.0,
            svf_low: 0.0,
            svf_band: 0.0,
        });
        Ok(())
    }

    /// Appends a single co-driver clip to the bounded sequential speech queue (zero reallocation).
    pub fn enqueue_codriver_clip(&mut self, clip: Arc<AudioClip>) {
        let _ = self.try_enqueue_codriver_clip(clip);
    }

    /// Appends a sequence of co-driver clips without growing `codriver_queue` past `MAX_CODRIVER_QUEUE`.
    pub fn enqueue_codriver_clips(&mut self, clips: impl IntoIterator<Item = Arc<AudioClip>>) {
        for c in clips {
            self.enqueue_codriver_clip(c);
        }
    }

    /// Clears queued and active co-driver clips, retiring them off-thread (zero RT frees).
    ///
    /// Provenance: rbr_sse_non4gb:0x004dd600
    pub fn clear_codriver_queue(&mut self) {
        while let Some(q) = self.codriver_queue.pop_front() {
            self.retire_clip(q.clip);
        }
        if let Some(active) = self.active_codriver.take() {
            self.retire_clip(active.clip);
        }
        self.codriver_gap_samples = 0;
        self.codriver_env = 0.0;
    }

    /// Attempts to enqueue a UI-bus co-driver preview clip (for in-game Pacenote Editor audition)
    /// while upholding the RT zero-free retirement headroom invariant.
    pub fn try_enqueue_codriver_preview_clip(
        &mut self,
        clip: Arc<AudioClip>,
    ) -> Result<(), Arc<AudioClip>> {
        if clip.sample_rate == 0 || clip.samples.is_empty() {
            if self.has_retirement_headroom() {
                self.retire_clip(clip);
                return Ok(());
            }
            return Err(clip);
        }
        if !self.has_retirement_headroom() {
            return Err(clip);
        }
        if self.codriver_preview_queue.len() >= MAX_CODRIVER_PREVIEW_QUEUE {
            self.retire_clip(clip);
            return Ok(());
        }
        self.codriver_preview_queue.push_back(clip);
        Ok(())
    }

    /// Clears queued and active UI-bus co-driver preview clips, retiring them off-thread (zero RT frees).
    pub fn clear_codriver_preview_queue(&mut self) {
        while let Some(c) = self.codriver_preview_queue.pop_front() {
            self.retire_clip(c);
        }
        if let Some(active) = self.active_codriver_preview.take() {
            self.retire_clip(active.clip);
        }
        self.codriver_preview_gap_samples = 0;
    }

    /// Complete stage reset aligned to explicit destination `gear_idx`: retires active stage
    /// one-shots & co-driver speech, clears gravel pings, reflection delay lines, ambient
    /// wind/crowd cursors, rain synth, surface smoothers, and engine/FMOD shift + DSP + RNG state
    /// without disturbing UI clicks or menu music (zero RT allocs or frees).
    pub fn reset_stage_state_with_gear(&mut self, gear_idx: i32) {
        self.params.gear_idx = gear_idx;
        self.clear_codriver_queue();
        if let Some(impact_v) = self.impact_reaction_voice.take() {
            self.retire_clip(impact_v.clip);
        }
        self.gravel_voices = [None; MAX_GRAVEL_VOICES];
        self.bird_voices = [None; MAX_AMBIENT_POINT_VOICES];
        self.offroad_brush_voices = [None; MAX_AMBIENT_POINT_VOICES];
        self.offroad_brush_countdown = 0;
        self.offroad_brush_rng = 0x6D2B_79F5;
        self.ignition_active = false;
        self.smooth_ignition_gain = 0.0;
        if let Some(v) = &mut self.ignition_starter {
            v.reset();
        }
        self.smooth_cooler_gain = 0.0;
        if let Some(v) = &mut self.cooler_steam {
            v.reset();
        }
        self.driveshaft_voices = [None; 4];
        self.driveshaft_accum = [0.0; 4];
        self.dogring_rattle_voices = [None; 4];
        self.dogring_rattle_accum = 0.0;
        self.exhaust_seq_voice = None;
        self.exhaust_seq_active = false;
        self.exhaust_seq_step = 0;
        self.exhaust_seq_countdown_44k = 0.0;
        self.smooth_replay_music_duck = 1.0;
        self.smooth_replay_amb_duck = 1.0;
        let sr = normalize_sample_rate(self.sample_rate);
        self.bird_countdown = (sr * 2.0) as i32;
        self.bird_next_idx = 0;
        self.bird_rng = 0x5B17_C3D1;
        self.interior_lp_l.reset();
        self.interior_lp_r.reset();
        let mut i = 0;
        while i < self.one_shots.len() {
            if self.one_shots[i].bus == VoiceBus::Stage {
                let removed = self.one_shots.swap_remove(i);
                self.retire_clip(removed.clip);
            } else {
                i += 1;
            }
        }
        self.engine.reset_with_gear(gear_idx);
        for wb in &mut self.wheel_banks {
            wb.reset();
        }
        if let Some(v) = &mut self.water_skid {
            v.reset();
        }
        if let Some(v) = &mut self.wall_scrape {
            v.reset();
        }
        if let Some(v) = &mut self.gear_grind {
            v.reset();
        }
        if let Some(v) = &mut self.ambient_wind {
            v.reset();
        }
        if let Some(v) = &mut self.ambient_crowd {
            v.reset();
        }
        if let Some(v) = &mut self.heli_interior {
            v.reset();
        }
        if let Some(v) = &mut self.heli_exterior {
            v.reset();
        }
        for v in self.dc_ambient_voices.iter_mut().flatten() {
            v.reset();
        }
        self.dc_ambient_last_slot = 0;
        self.smooth_dc_ambient_gains = [0.0; 3];
        self.rain_synth.reset();
        self.gravel_ping_countdown = 2400;
        self.gravel_rng = 0xA341_316C;
        self.wall_refl_buf.fill(0.0);
        self.wall_refl_write = 0;
        self.wall_refl_lp_l = 0.0;
        self.wall_refl_lp_r = 0.0;
        self.wall_refl_taps_init = false;
        self.wall_refl_xfade_l = 1.0;
        self.wall_refl_xfade_r = 1.0;
        self.smooth_rpm = sanitize_f32(self.params.engine_rpm, 1100.0).clamp(0.0, 20_000.0);
        self.smooth_throttle = 0.0;
        self.smooth_doppler = 1.0;
        self.smooth_source_pan = 0.0;
        self.smooth_water_gain = 0.0;
        self.smooth_scrape_gain = 0.0;
        self.smooth_grind_gain = 0.0;
        self.smooth_grind_pitch = 1.0;
        self.smooth_wind_gain = 0.0;
        self.smooth_crowd_gain = 0.0;
        self.smooth_heli_gain = 0.0;
        self.smooth_refl_l = 0.0;
        self.smooth_refl_r = 0.0;
        self.smooth_vehicle_gate = if self.params.vehicle_paused { 0.0 } else { 1.0 };
        self.smooth_duck = 1.0;
        // `A3a-O6-2`: preserve `self.prev_music_mode` across stage/replay-seek audio resets so
        // active `Replay`/`Frontend`/`ServicePark` music continues smoothly without rewinding to 0.
    }

    /// Complete stage reset using `self.params.gear_idx`.
    pub fn reset_stage_state(&mut self) {
        self.reset_stage_state_with_gear(self.params.gear_idx);
    }

    /// Mixes interleaved PCM frames directly into `output` (`channels == 0` zeroes `output` and returns;
    /// trailing partial frames are always zeroed; surround channels `>= 2` are zeroed cleanly).
    pub fn mix_interleaved(&mut self, output: &mut [f32], channels: usize) {
        if channels == 0 {
            output.fill(0.0);
            return;
        }
        let sr = normalize_sample_rate(self.sample_rate);
        // Ensure wall reflection buffer has valid size (no-op if `prepare()` was called).
        let refl_needed = reflection_buffer_len(sr);
        if self.wall_refl_buf.len() < refl_needed {
            self.wall_refl_buf.resize(refl_needed, 0.0);
            self.wall_refl_write = 0;
            self.wall_refl_taps_init = false;
            self.wall_refl_xfade_l = 1.0;
            self.wall_refl_xfade_r = 1.0;
        }

        // Sanitize all telemetry inputs up front so non-finite inputs can never enter recursive state.
        let mut p = sanitize_params(self.params);
        let in_replay = p.in_replay || p.music_mode == MusicMode::Replay;
        let gains = self.mixer_gains.sanitized();
        // Exact retail `OSND_INCAR` (`RBR!0x004b0de9`, `0x004b0e35`, `A3a-O5-1`): forces interior
        // acoustics (`edi = 3`, `[esi+0x1d8] = 1.0`) in live driving, ignored during Replay (`game_mode == 8`).
        if gains.force_in_car_sound && !in_replay {
            p.interior_view = true;
            p.engine_cam_scale = 1.0;
        }
        let g_engine = rbr_slider_to_linear_gain(gains.engine);
        let g_codriver = rbr_slider_to_linear_gain(gains.codriver);
        let g_effects = rbr_slider_to_linear_gain(gains.effects);
        let g_music = rbr_slider_to_linear_gain(gains.music);
        let g_tyres = rbr_slider_to_linear_gain(gains.tyres);
        let g_replay_music = rbr_slider_to_linear_gain(gains.replay_music);
        let extras = self.car_extras.sanitized();

        let alpha_fast = (1.0 - (-1.0 / (0.025 * f64::from(sr))).exp()) as f32;
        let alpha_gate = (1.0 - (-1.0 / (0.030 * f64::from(sr))).exp()) as f32;
        let alpha_duck = (1.0 - (-1.0 / (0.045 * f64::from(sr))).exp()) as f32;
        let alpha_music = (1.0 - (-1.0 / (0.140 * f64::from(sr))).exp()) as f32;
        // Retail `RBR!0x004b12c3..0x004b12e6`: 750.0 Hz (`0x443b8000`) reflection LP inside cabin;
        // outside computes `min(max((L + R) * 31.25, 100.0), min(16_000.0 / d.max(1.0), 2_000.0))`.
        let refl_lp_hz = if p.interior_view {
            750.0
        } else {
            let dist_cap = (16_000.0 / p.camera_distance_m.max(1.0)).min(2_000.0);
            ((p.refl_dist_l_m + p.refl_dist_r_m) * 31.25)
                .max(100.0)
                .min(dist_cap)
        };
        let alpha_refl_lp =
            (1.0 - (-std::f64::consts::TAU * f64::from(refl_lp_hz) / f64::from(sr)).exp()) as f32;
        let codriver_env_decay = (-1.0 / (0.045 * f64::from(sr))).exp() as f32;
        self.interior_lp_l.prepare(sr, 1000.0);
        self.interior_lp_r.prepare(sr, 1000.0);

        let amp = self.amp_sounds;
        let dist_m = p.camera_distance_m;
        let exhaust_atten = self.distance_envelopes.exhaust.eval(dist_m, p.interior_view);
        let turbo_atten = self.distance_envelopes.turbo.eval(dist_m, p.interior_view);
        let trans_atten = self.distance_envelopes.transmission.eval(dist_m, p.interior_view);
        let tire_atten = self.distance_envelopes.tire.eval(dist_m, p.interior_view);
        let gravel_atten = if !p.interior_view && dist_m > 20.0 {
            // Retail `RBR!0x004d736e`: hard 20 m gravel debris cutoff outside the cabin.
            0.0
        } else {
            self.distance_envelopes.gravel.eval(dist_m, p.interior_view)
        };
        let scrape_atten = self.distance_envelopes.impact_ranged.eval(dist_m, p.interior_view);

        // Exact `NGP.dll!0x100b32f6..0x100b3305` & `NgpFmodDaemon.exe!0x14000a4f0` (`A3-O3-2`):
        // whenever `"event:/wind"` loads (`56/57` car `.bank` files; `Aston_Vantage_RGT` lacks it),
        // NGP unconditionally mutes `CSoundMgr+0x10738` (`Audio/Ambient/wind.wav`) to `0.003f`
        // (`-50.4 dB`) across ALL views (no camera/interior check).
        let wind_fmod_mute = if self.engine.has_fmod_wind() { 0.003 } else { 1.0 };
        // Exact `RBR!0x004d6560` & `0x004d63b3..0x004d6ea9` (`A3a-O7-7`): `SkidWater` is driven
        // strictly by physics `m_WaterSplashFlow` (`[eax+0x98]` clamped `[0, 1]`, `* 0.9` decay to
        // `0.001`), NEVER triggered by stage `road_wetness`, attenuated by `tire_atten` (`10..40 m`).
        let max_water_flow = p
            .water_splash_flow
            .iter()
            .copied()
            .map(|f| sanitize_f32(f, 0.0).clamp(0.0, 1.0))
            .fold(0.0f32, f32::max);
        let target_water = max_water_flow * tire_atten;
        let target_scrape = p.scrape_intensity * 0.55 * amp.impacts * scrape_atten;
        let target_grind = if p.vehicle_paused {
            0.0
        } else {
            sanitize_f32(p.gear_grind_intensity, 0.0).clamp(0.0, 1.0) * 0.65 * trans_atten
        };
        let target_grind_pitch = {
            let gp = sanitize_f32(p.gear_grind_pitch, 1.0);
            if gp > 0.1 { gp.clamp(0.5, 2.0) } else { 1.0 }
        };
        // Exact `RBRControls.dll!0x1000f65f`: fast ~10 ms attack, 150 ms release decay.
        let alpha_grind_att = (1.0 - (-1.0 / (0.010 * f64::from(sr))).exp()) as f32;
        let alpha_grind_rel = (1.0 - (-1.0 / (0.150 * f64::from(sr))).exp()) as f32;
        // Exact `RBR!0x004aaf50..0x004ab43b` (`cmpl $0x8, 0x728(%eax); jne 0x4ab19d`, `R1-A3a-4`,
        // `A3a-O5-7`): `CAmbientSounds::Update` (sole `wind.wav` driver) runs ONLY in Replay (`game_mode == 8`).
        // - Live driving (`!in_replay`): ALWAYS silent (`0.0`, both interior and exterior).
        // - Replay + exterior (`in_replay && !interior_view`, `wind_enum != -1` i.e. `wind_ambient > 0`):
        //   full `amp.wind * wind_fmod_mute` (ducked by `smooth_replay_amb_duck`; NO `0.22` and NO
        //   `wind_ambient` volume multiplier — wind strength controls pitch `(wind_enum + 1) * 0.25`).
        // - Replay + interior (`in_replay && interior_view`): silent during active playback (`0x00499900 != 0`).
        let target_wind = if in_replay && !p.interior_view && p.wind_ambient > 0.0 {
            amp.wind * wind_fmod_mute
        } else {
            0.0
        };
        // Retail `RichardBurnsRally_SSE.exe` has 0 references to `crowd.wav` (`A3a-O3-9`).
        let target_crowd = 0.0;
        // Retail `RBR!0x004d58f0..0x004d595d` (`RA2-1`): active helicopter camera places the rotor
        // source `DS3DMODE_HEADRELATIVE` at `(0, -1, 0)` (`1 m < 50 m` MinDistance => full `1.0`
        // gain), NEVER attenuated by car-to-camera distance.
        let target_heli = if p.vehicle_paused {
            0.0
        } else {
            p.heli_level * 0.90 * amp.helicopter
        };
        let target_service_bg = if p.music_mode == MusicMode::ServicePark {
            p.service_ambience_level * 0.30 * amp.servicepark_bg
        } else {
            0.0
        };
        // Legacy `[CAR::IGNITION]` starter WAV fallback (`RBR!0x004ad090` + NGP `0x4ad199` fix:
        // `minDist = 1.0 m`, `maxDist = 10.0 m`) when active car has no FMOD `event:/ignition`.
        let legacy_ignition_on =
            !p.vehicle_paused && p.starter_active && !self.engine.has_fmod_ignition();
        if legacy_ignition_on
            && !self.ignition_active
            && let Some(v) = &mut self.ignition_starter
        {
            v.reset();
        }
        self.ignition_active = legacy_ignition_on;
        let ignition_atten = if p.interior_view || dist_m <= 1.0 {
            1.0
        } else if dist_m >= 10.0 {
            0.0
        } else {
            (1.0 / dist_m).clamp(0.0, 1.0) * (1.0 - (dist_m - 1.0) / 9.0).max(0.0)
        };
        let target_ignition_gain = if legacy_ignition_on {
            0.55 * amp.ignition * ignition_atten
        } else {
            0.0
        };
        // Retail `RBR!0x004ad2b0` + NGP `0x004ad37e` (`1..5 m`): looping `cooler.wav` steam hiss
        // when radiator leak `>= 0.004` (`0.25 * leak >= 0.001`). Active in both FMOD & legacy modes!
        let cooler_atten = self.distance_envelopes.cooler_steam.eval(dist_m, p.interior_view);
        let target_cooler_gain = if !p.vehicle_paused && extras.radiator_leak_01 >= 0.004 {
            0.25 * extras.radiator_leak_01 * amp.broken_cooler * cooler_atten
        } else {
            0.0
        };
        // Retail `RBR!0x004d4980` (`CRBRMaster::vfn_02`) & `0x004aaf50..0x004ab058` (`A3a-O4-4`):
        // Replay camera-to-car proximity ducking (`d < 100 m` -> music floor `0.5`, ambient floor `0.0`)
        // while the replayed vehicle audio is actively playing (`!p.vehicle_paused`); ambient ducking
        // is skipped ONLY when game mode is Rally School (`0x565470() == 7`), NOT on `tv_cam_active`.
        let (target_replay_music_duck, target_replay_amb_duck) =
            if in_replay && !p.vehicle_paused {
            let m_duck = if dist_m < 100.0 {
                (dist_m * 0.01).max(0.5)
            } else {
                1.0
            };
            let a_duck = if !p.is_rally_school && dist_m < 100.0 {
                (dist_m * 0.01).clamp(0.0, 1.0)
            } else {
                1.0
            };
            (m_duck, a_duck)
        } else {
            (1.0, 1.0)
        };
        let exhaust_pop_atten = self.distance_envelopes.exhaust_pop.eval(dist_m, p.interior_view);
        // Retail `RBR!0x004b0835..0x004b08a6` (`A3a-O5-6`): compare clamped RPM against truncated
        // integer `prev_rpm_int = __ftol2(prev_rpm)` whenever telemetry updates (ignoring unchanged
        // RT-block repeats of the same frame) so gradual acceleration cancels active pops immediately.
        let cur_clamped_rpm = p.engine_rpm.clamp(p.engine_min_rpm, 9000.0);
        if (cur_clamped_rpm - self.exhaust_seq_last_raw_rpm).abs() > 0.0 {
            if self.exhaust_seq_active && cur_clamped_rpm > self.exhaust_seq_prev_rpm_int as f32 {
                self.exhaust_seq_active = false;
            }
            self.exhaust_seq_prev_rpm_int = cur_clamped_rpm as i32;
            self.exhaust_seq_last_raw_rpm = cur_clamped_rpm;
        }
        let inv_sr = 1.0 / sr;
        let step_44k = 44_100.0 / sr;
        // Retail `RBR!0x004b1344..0x004b139c` (`RA2-4`, `A3-O4-4`, `A3-R4-BLK-1`): reflection gain
        // ramps `128..256` (`0.5..1.0`) over `0..4500 RPM` for ALL non-Replay driving
        // (`[edx+0x728] != 8`; bypassed strictly in Replay mode, even when `MusicMode::Off`).
        let refl_rpm_ramp = if in_replay {
            1.0
        } else {
            0.5 + 0.5 * (p.engine_rpm / 4500.0).clamp(0.0, 1.0)
        };
        // Exact `NGP.dll!0x100b325e..0x100b329d` (`A3-O3-1`): whenever FMOD `event:/engine_int`
        // is loaded (`57/57` car `.bank` files), NGP pushes BOTH `Engine` (`+0x10708`) and
        // `EnviormentalReflections` (`+0x1073c`) to `0.003f` (`-50.4 dB`), muting both trackside
        // wall reflections (`RBR!0x004b12eb`) and detached-door bleed (`0x004b13a1`).
        let env_refl_amp = amp.environmental_reflections
            * if self.engine.is_fmod_active() {
                0.003
            } else {
                1.0
            };
        let target_refl_l = if p.vehicle_paused {
            0.0
        } else {
            p.wall_reflection_l * 0.34 * env_refl_amp * refl_rpm_ramp
        };
        let target_refl_r = if p.vehicle_paused {
            0.0
        } else {
            p.wall_reflection_r * 0.34 * env_refl_amp * refl_rpm_ramp
        };
        // Retail `RBR!0x004b13a1..0x004b14dc` (`RA2-4`, `A3a-O2-2`): detached left/right door inside
        // the cabin leaks direct unfiltered engine energy at unramped `ENG_VOL` (the `128..256`
        // RPM ramp at `0x004b1344..0x004b139c` applies strictly to trackside wall reflections).
        let door_leak_l = if p.interior_view && !p.vehicle_paused && p.door_detached_l {
            0.26 * env_refl_amp
        } else {
            0.0
        };
        let door_leak_r = if p.interior_view && !p.vehicle_paused && p.door_detached_r {
            0.26 * env_refl_amp
        } else {
            0.0
        };
        let target_doppler = p.doppler_ratio;
        let target_pan = p.source_pan;
        let target_vehicle_gate = if p.vehicle_paused { 0.0 } else { 1.0 };
        let (target_music_fe, target_music_sp, target_music_rp) = match p.music_mode {
            MusicMode::Off => (0.0, 0.0, 0.0),
            MusicMode::Frontend => (0.36, 0.0, 0.0),
            MusicMode::ServicePark => (0.0, 0.42, 0.0),
            MusicMode::Replay => (0.0, 0.0, 0.36),
        };
        // Retail `CMusic::Play` (`RBR!0x004b4760..0x004b4ae2`) & `CMusic::Stop` (`0x004b4b20`,
        // `A3a-O4-7`): stopping on mode exit clears the Ogg stream, so every mode entry restarts
        // Frontend / ServicePark / Replay music from sample `0` (even on the same replay track).
        if p.music_mode != self.prev_music_mode {
            match p.music_mode {
                MusicMode::Frontend => {
                    if let Some(v) = &mut self.music_frontend {
                        v.reset();
                    }
                }
                MusicMode::ServicePark => {
                    if let Some(v) = &mut self.music_service_park {
                        v.reset();
                    }
                }
                MusicMode::Replay => {
                    if !self.music_replay_tracks.is_empty() {
                        let wanted =
                            usize::from(p.replay_track_idx) % self.music_replay_tracks.len();
                        self.active_replay_track = wanted;
                        self.music_replay_tracks[wanted].reset();
                    }
                }
                MusicMode::Off => {}
            }
            self.prev_music_mode = p.music_mode;
        } else if p.music_mode == MusicMode::Replay && !self.music_replay_tracks.is_empty() {
            let wanted = usize::from(p.replay_track_idx) % self.music_replay_tracks.len();
            if wanted != self.active_replay_track {
                self.active_replay_track = wanted;
                self.music_replay_tracks[wanted].reset();
            }
        }
        let refl_len = self.wall_refl_buf.len();
        // Retail `RBR!0x004b12c3` / `0x004acba4`: delay = (dist_m / 340.0) * sr; cockpit pins
        // left & right cabin reflection taps to `1.6 m / 1.4 m`.
        let (eff_dist_l, eff_dist_r) = if p.interior_view {
            (1.6, 1.4)
        } else {
            (p.refl_dist_l_m, p.refl_dist_r_m)
        };
        let tap_l = (((eff_dist_l / 340.0) * sr).round() as usize).clamp(1, refl_len - 1);
        let tap_r = (((eff_dist_r / 340.0) * sr).round() as usize).clamp(1, refl_len - 1);
        if !self.wall_refl_taps_init {
            self.wall_refl_tap_l_cur = tap_l;
            self.wall_refl_tap_l_prev = tap_l;
            self.wall_refl_xfade_l = 1.0;
            self.wall_refl_tap_r_cur = tap_r;
            self.wall_refl_tap_r_prev = tap_r;
            self.wall_refl_xfade_r = 1.0;
            self.wall_refl_taps_init = true;
        } else {
            self.wall_refl_tap_l_cur = self.wall_refl_tap_l_cur.clamp(1, refl_len - 1);
            self.wall_refl_tap_l_prev = self.wall_refl_tap_l_prev.clamp(1, refl_len - 1);
            self.wall_refl_tap_r_cur = self.wall_refl_tap_r_cur.clamp(1, refl_len - 1);
            self.wall_refl_tap_r_prev = self.wall_refl_tap_r_prev.clamp(1, refl_len - 1);
        }
        // ~10 ms linear dual-tap crossfade (`RBR!0x004accc5..0x004acce2`) eliminating tap-snap clicks.
        let refl_xfade_step = 1.0 / (0.010 * sr).max(16.0);

        // Per-wheel target rolling/skid/rumble gains (0=FL, 1=FR, 2=RL, 3=RR) using exact
        // `CTireSnd::Update` (`RBR!0x004d5fd0`, `0x004d61be..0x004d6486`, `0x004d6750..0x004d685f`).
        let mut wheel_roll_targets = [[0.0f32; 3]; 4];
        let mut wheel_skid_targets = [[0.0f32; 3]; 4];
        let mut wheel_rumble_targets = [0.0f32; 4];
        let mut wheel_rumble_pitches = [0.8f32; 4];
        let mut wheel_tyre_base_pitches = [1.0f32; 4];
        let mut gravel_surface_id = p.wheel_surface_ids[0];
        let mut found_gravel_surface = false;
        for wi in 0..4 {
            let sid = p.wheel_surface_ids[wi];
            let (spd, hub_mps, grounded, surf, slip, normal_load_n, slip_vel_rads, bump_vel_mps) =
                if p.has_per_wheel_state {
                    let tread_mps = p.wheel_speeds_kmh[wi] / 3.6;
                    let hub = if p.has_wheel_hub_speeds {
                        p.wheel_hub_speeds_mps[wi]
                    } else {
                        tread_mps.max(p.speed_mps)
                    };
                    (
                        tread_mps,
                        hub,
                        if p.wheel_grounded[wi] { 1.0 } else { 0.0 },
                        p.wheel_surfaces[wi],
                        p.wheel_slips[wi],
                        p.wheel_normal_loads_n[wi],
                        p.wheel_slip_vels_mps[wi],
                        p.wheel_bump_vel_mps[wi],
                    )
                } else {
                    (
                        p.speed_mps,
                        p.speed_mps,
                        p.grounded_ratio,
                        p.surface_class,
                        p.tyre_slip * 2.0,
                        p.wheel_normal_loads_n[wi],
                        (p.tyre_slip * p.speed_mps) / 0.315,
                        p.wheel_bump_vel_mps[wi],
                    )
                };
            let _ = spd;
            if !found_gravel_surface && grounded > 0.0 && matches!(surf, SurfaceAudioClass::Gravel)
            {
                gravel_surface_id = sid;
                found_gravel_surface = true;
            }
            // Exact `RBR!0x004d6453..0x004d6486` (`A3a-O4-2`): base pitch from `0x735c80[sid].d3 / 65536`.
            wheel_tyre_base_pitches[wi] = retail_surface_tyre_pitch_factor(sid);
            let is_tarmac = retail_surface_is_tarmac(sid, surf);
            let (skidding, retail_gain) = compute_retail_tyre_sound_gain(
                normal_load_n,
                slip,
                hub_mps,
                slip_vel_rads,
                is_tarmac,
                p.tarmac_skid_threshold,
                p.loose_skid_threshold,
            );
            // Exact `RBR!0x004d648b..0x004d6513` (`A3a-O5-5`): dual-surface `d4` crossfade
            // across all 27 hybrid surface IDs (`Mat1 = (65536 - d4)/65536`, `Mat2 = d4/65536`).
            let (mat1_idx, w1, mat2_idx, w2) = retail_surface_dual_blend(sid, surf);
            if skidding {
                let g_skid = retail_gain * grounded * 0.105 * tire_atten;
                wheel_skid_targets[wi][mat1_idx] += g_skid * w1;
                if w2 > 0.0 {
                    wheel_skid_targets[wi][mat2_idx] += g_skid * w2;
                }
            } else {
                let g_roll = retail_gain * grounded * 0.085 * tire_atten;
                wheel_roll_targets[wi][mat1_idx] += g_roll * w1;
                if w2 > 0.0 {
                    wheel_roll_targets[wi][mat2_idx] += g_roll * w2;
                }
            }
            // Exact `RBR!0x004d6750..0x004d685f` (`A3a-O4-3`, `A3a-O5-4`): `CAR::RUMBLE` is strictly
            // interior-only (`bInsideCar != 0`) and silenced only on tarmac (`d1 == 1`), driven by
            // per-wheel hub speed (`[ebp+0x24] = [wheel+0x444]`, NOT wheel tread speed):
            //   `speed_term = min(1.0, hub_mps * 0.1)`
            //   `raw = min(1.0, (bump_vel + 1.0 + Fz_n * 1.5625e-5) * speed_term)`
            //   `pitch = 0.8 + 0.4 * speed_term` (no Doppler), output `* 0.5 * TIRE_VOL`.
            let rumble_speed_term = (hub_mps * 0.1).min(1.0);
            wheel_rumble_pitches[wi] = 0.8 + 0.4 * rumble_speed_term;
            wheel_rumble_targets[wi] = if p.interior_view && grounded > 0.0 && !is_tarmac {
                ((bump_vel_mps + 1.0 + normal_load_n * 1.5625e-5) * rumble_speed_term).min(1.0)
                    * grounded
            } else {
                0.0
            };
        }
        // Sample-rate-invariant per-sample equivalent of retail `0x004d67f5` `alpha = 0.25` per 60 Hz tick,
        // and `0x004d63b3..0x004d6453` (`A3a-O7-7`) `* 0.9` per 60 Hz water-splash flow decay to `0.001`.
        let alpha_rumble = (1.0 - 0.75_f64.powf(60.0 / f64::from(sr))) as f32;
        let water_decay_mul = 0.9_f64.powf(60.0 / f64::from(sr)) as f32;

        let mut chunks = output.chunks_exact_mut(channels);
        for frame in chunks.by_ref() {
            self.smooth_rpm = smooth_finite(self.smooth_rpm, p.engine_rpm, alpha_fast, 1100.0);
            self.smooth_throttle =
                smooth_finite(self.smooth_throttle, p.throttle, alpha_fast, 0.0);
            self.smooth_doppler =
                smooth_finite(self.smooth_doppler, target_doppler, alpha_fast, 1.0);
            self.smooth_source_pan =
                smooth_finite(self.smooth_source_pan, target_pan, alpha_fast, 0.0);
            if target_water >= self.smooth_water_gain {
                self.smooth_water_gain = target_water;
            } else {
                self.smooth_water_gain *= water_decay_mul;
                if !self.smooth_water_gain.is_finite() || self.smooth_water_gain < 0.001 {
                    self.smooth_water_gain = 0.0;
                }
            }
            self.smooth_scrape_gain =
                smooth_finite(self.smooth_scrape_gain, target_scrape, alpha_fast, 0.0);
            let grind_alpha = if target_grind > self.smooth_grind_gain {
                alpha_grind_att
            } else {
                alpha_grind_rel
            };
            self.smooth_grind_gain =
                smooth_finite(self.smooth_grind_gain, target_grind, grind_alpha, 0.0);
            if target_grind > 1e-4 {
                self.smooth_grind_pitch =
                    smooth_finite(self.smooth_grind_pitch, target_grind_pitch, alpha_fast, 1.0);
            }
            self.smooth_wind_gain =
                smooth_finite(self.smooth_wind_gain, target_wind, alpha_fast, 0.0);
            self.smooth_crowd_gain =
                smooth_finite(self.smooth_crowd_gain, target_crowd, alpha_fast, 0.0);
            self.smooth_heli_gain =
                smooth_finite(self.smooth_heli_gain, target_heli, alpha_fast, 0.0);
            self.smooth_service_bg_gain =
                smooth_finite(self.smooth_service_bg_gain, target_service_bg, alpha_music, 0.0);
            self.smooth_ignition_gain =
                smooth_finite(self.smooth_ignition_gain, target_ignition_gain, alpha_fast, 0.0);
            self.smooth_cooler_gain =
                smooth_finite(self.smooth_cooler_gain, target_cooler_gain, alpha_fast, 0.0);
            self.smooth_replay_music_duck = smooth_finite(
                self.smooth_replay_music_duck,
                target_replay_music_duck,
                alpha_duck,
                1.0,
            );
            self.smooth_replay_amb_duck = smooth_finite(
                self.smooth_replay_amb_duck,
                target_replay_amb_duck,
                alpha_duck,
                1.0,
            );
            self.smooth_refl_l = smooth_finite(self.smooth_refl_l, target_refl_l, alpha_fast, 0.0);
            self.smooth_refl_r = smooth_finite(self.smooth_refl_r, target_refl_r, alpha_fast, 0.0);
            self.smooth_vehicle_gate =
                smooth_finite(self.smooth_vehicle_gate, target_vehicle_gate, alpha_gate, 1.0);
            self.smooth_music_fe =
                smooth_finite(self.smooth_music_fe, target_music_fe, alpha_music, 0.0);
            self.smooth_music_sp =
                smooth_finite(self.smooth_music_sp, target_music_sp, alpha_music, 0.0);
            self.smooth_music_rp =
                smooth_finite(self.smooth_music_rp, target_music_rp, alpha_music, 0.0);
            self.smooth_master_vol =
                smooth_finite(self.smooth_master_vol, p.master_volume, alpha_fast, 0.85);

            // 1. Engine (FMOD Studio bank or stock `.eng`): evaluate with PHYSICAL telemetry,
            //    and pass `self.smooth_doppler` strictly to playback pitch!
            //    `A3-O2-3`: FMOD Studio events apply their own authored `PRMB` `seekSpeed` /
            //    `seekSpeedDescending` slewing (`fmodstudio.dll!0x180014e74`), so feed raw
            //    `p.throttle` to FMOD banks (avoiding double-smoothing asymmetric instant lift-off).
            let mut engine_params = p;
            engine_params.engine_rpm = self.smooth_rpm;
            engine_params.throttle = if self.engine.fmod_synth().is_some() {
                p.throttle
            } else {
                self.smooth_throttle
            };
            let (eng_l, eng_r, turbo_l, turbo_r) = if self.smooth_vehicle_gate > 1e-4 {
                // `FmodBankSynth::next_stereo_sample` renders continuous events AND stereo/DSP/view-aware
                // discrete gear/backfire/blowoff runtimes with zero RT heap allocs or Arc refcount drops.
                // `A3a-O4-6`: pass `amp.engine_transmission` and `amp.transmission_diff` separately!
                // `A3b-O6-2`: pass smoothed `source_pan` into `FmodBankSynth` so its 3D `Pan` DSPs
                // receive click-free `azimuth_deg`, and skip the blanket post-mix `smooth_source_pan`
                // on FMOD banks (which already localize per-event and pin `event:/wind` to listener).
                engine_params.source_pan = self.smooth_source_pan;
                let (el, er, turbo_m) = self.engine.next_stereo_sample_attenuated(
                    &engine_params,
                    sr,
                    self.smooth_doppler,
                    exhaust_atten,
                    turbo_atten,
                    trans_atten,
                    amp.engine,
                    amp.turbo,
                    amp.engine_transmission,
                    amp.transmission_diff,
                );
                if self.engine.is_fmod_active() {
                    (el, er, 0.0, 0.0)
                } else {
                    let (pl, pr) = pan_gains(self.smooth_source_pan);
                    // `A3-O4-2` & `A3a-O5-1`: preserve unity stereo image (unity at center `pl = pr = 1/sqrt(2)`)
                    // with zero duplicate `0.62` attenuation or `28%` mid collapse; legacy `.eng` applies
                    // exact retail `cam_scale` (`1.0` for cams `0..=8`, `0.8` for `>= 9`) inside `EngineSynth`.
                    let center_norm = std::f32::consts::SQRT_2;
                    let l_out = el * pl * center_norm;
                    let r_out = er * pr * center_norm;
                    let tl_out = turbo_m * pl * center_norm;
                    let tr_out = turbo_m * pr * center_norm;
                    (l_out, r_out, tl_out, tr_out)
                }
            } else {
                (0.0, 0.0, 0.0, 0.0)
            };

            // Retail `0x01660e08` (`ENG_VOL`) drives engine + `trans.wav` whine AND folds into
            // `[esi+0x1d8]` (`RBR!0x004ac912..0x004ac922`), which `CDXTurbo` (`0x004b0f65`) then
            // multiplies by `SFX_VOL` (`0x01660e10`, `0x004d394d`, `R1-A3a-3`).
            let mut stage_l = eng_l * g_engine + turbo_l * g_engine * g_effects;
            let mut stage_r = eng_r * g_engine + turbo_r * g_engine * g_effects;

            // 2. Per-wheel road rolling (`RBR!0x004d4870` -> `1000 Hz` cabin LP inside),
            //    unfiltered tyre skid (`RBR!0x004d4870` arg2 == 1 bypasses cabin LP, `A3a-O4-2`),
            //    and cabin-only off-road `CAR::RUMBLE` (`RBR!0x004d6750..0x004d685f`, `A3a-O4-3`).
            let mut ext_sfx_l = 0.0f32;
            let mut ext_sfx_r = 0.0f32;
            if self.smooth_vehicle_gate > 1e-4 {
                for wi in 0..4 {
                    let wb = &mut self.wheel_banks[wi];
                    let tyre_pitch = wheel_tyre_base_pitches[wi] * self.smooth_doppler;
                    let mut roll_mono = 0.0f32;
                    let mut skid_mono = 0.0f32;
                    for si in 0..3 {
                        wb.smooth_roll[si] = smooth_finite(
                            wb.smooth_roll[si],
                            wheel_roll_targets[wi][si],
                            alpha_fast,
                            0.0,
                        );
                        wb.smooth_skid[si] = smooth_finite(
                            wb.smooth_skid[si],
                            wheel_skid_targets[wi][si],
                            alpha_fast,
                            0.0,
                        );
                        if wb.smooth_roll[si] > 1e-4
                            && let Some(v) = &mut wb.surface_normal[si]
                        {
                            roll_mono += v.next_sample(sr, tyre_pitch) * wb.smooth_roll[si];
                        }
                        if wb.smooth_skid[si] > 1e-4
                            && let Some(v) = &mut wb.surface_skid[si]
                        {
                            skid_mono += v.next_sample(sr, tyre_pitch) * wb.smooth_skid[si];
                        }
                    }
                    wb.smooth_rumble = smooth_finite(
                        wb.smooth_rumble,
                        wheel_rumble_targets[wi],
                        alpha_rumble,
                        0.0,
                    );
                    let rumble_mono = if wb.smooth_rumble > 1e-4
                        && let Some(r_v) = &mut wb.rumble
                    {
                        r_v.next_sample(sr, wheel_rumble_pitches[wi]) * wb.smooth_rumble * 0.5
                    } else {
                        0.0
                    };
                    let (pl, pr) = pan_gains(p.wheel_pans[wi]);
                    // Rolling tyre loops (`is_skidding == 0`) route through `1000 Hz` cabin LP
                    // inside cabin (`RBR!0x004d4870`); skidding tyres (`is_skidding == 1`) bypass it!
                    ext_sfx_l += roll_mono * g_tyres * pl * self.smooth_vehicle_gate;
                    ext_sfx_r += roll_mono * g_tyres * pr * self.smooth_vehicle_gate;
                    stage_l += (skid_mono + rumble_mono) * g_tyres * pl;
                    stage_r += (skid_mono + rumble_mono) * g_tyres * pr;
                }
            }

            // 2b. Water wading/spray (`SkidWater` only — retail has zero `normwater.wav` refs,
            //     `A3a-O4-8`), wall scraping, wind, crowd, and procedural rain (`RBR!0x004d17e0`).
            let mut env_mono = 0.0f32;
            if self.smooth_vehicle_gate > 1e-4 {
                // Exact `RBR!0x004d63b3..0x004d6ea9`, `0x004d7ec0..0x004d7ee6` (`A3a-O7-7`):
                // `SkidWater` plays at fixed `1.0x` pitch (zero speed/Doppler modulation) with
                // gain `TIRE_VOL * flow * tire_atten` (`10..40 m`).
                if self.smooth_water_gain >= 0.001
                    && let Some(v) = &mut self.water_skid
                {
                    env_mono += v.next_sample(sr, 1.0) * self.smooth_water_gain * g_tyres;
                }
                if self.smooth_scrape_gain > 1e-4
                    && let Some(v) = &mut self.wall_scrape
                {
                    let sp = 0.8 + (p.speed_mps / 30.0).clamp(0.0, 0.5);
                    env_mono += v.next_sample(sr, sp) * self.smooth_scrape_gain * g_effects;
                }
                if self.smooth_grind_gain > 1e-4
                    && let Some(v) = &mut self.gear_grind
                {
                    let gp = self.smooth_grind_pitch.clamp(0.5, 2.0);
                    env_mono += v.next_sample(sr, gp) * self.smooth_grind_gain * g_engine;
                }
                if self.smooth_ignition_gain > 1e-4
                    && let Some(v) = &mut self.ignition_starter
                {
                    // Retail `RBR!0x004ad090 @ 0x004ad156`: ignition starter routes to `SFX_VOL` (`0x01660e10`).
                    env_mono += v.next_sample(sr, self.smooth_doppler)
                        * self.smooth_ignition_gain
                        * g_effects;
                }
                if self.smooth_cooler_gain > 1e-4
                    && let Some(v) = &mut self.cooler_steam
                {
                    env_mono += v.next_sample(sr, 1.0) * self.smooth_cooler_gain * g_effects;
                }
                if self.smooth_wind_gain > 1e-4
                    && let Some(v) = &mut self.ambient_wind
                {
                    // Exact `RBR!0x004ab122..0x004ab42e` (`A3a-O4-4`, `R1-A3a-4`): Replay exterior
                    // `wind.wav` uses weather wind enum `* 0.25` (strictly independent of car speed).
                    let wp = (p.wind_ambient * 4.0).round().clamp(1.0, 4.0) * 0.25;
                    env_mono += v.next_sample(sr, wp)
                        * self.smooth_wind_gain
                        * self.smooth_replay_amb_duck
                        * g_effects;
                }
                if self.smooth_crowd_gain > 1e-4
                    && let Some(v) = &mut self.ambient_crowd
                {
                    env_mono += v.next_sample(sr, 1.0)
                        * self.smooth_crowd_gain
                        * self.smooth_replay_amb_duck
                        * g_effects;
                }
                if self.smooth_heli_gain > 1e-4 {
                    let heli_voice = if p.heli_use_cockpit_clip {
                        self.heli_interior.as_mut().or(self.heli_exterior.as_mut())
                    } else {
                        self.heli_exterior.as_mut().or(self.heli_interior.as_mut())
                    };
                    if let Some(v) = heli_voice {
                        env_mono += v.next_sample(sr, 1.0) * self.smooth_heli_gain * g_effects;
                    }
                }
                // Advance exact retail 2-pole impulse resonator rain (`RBR!0x004b76a0`/`0x004d17e0`).
                if p.rain_intensity > 1e-4 || self.rain_synth.is_active() {
                    let (rl, rr) =
                        self.rain_synth
                            .next_stereo_sample(p.rain_intensity, p.interior_view, sr);
                    stage_l += rl * amp.rain * g_effects;
                    stage_r += rr * amp.rain * g_effects;
                }
            }
            // 2b-ii. Retail broken driveshaft rotational clicks (`RBR!0x004d7590`), damaged gearbox
            //        interior dogring rattle (`RBR!0x004d3510`), and 11-event `[CAR%d::EXHAUSTNEW]`
            //        pop sequencer (`RBR!0x004b0940` -> `0x004af180`): zero RT heap allocations!
            if !p.vehicle_paused {
                if !self.driveshaft_clips.is_empty() && amp.driveshaft_broken > 1e-4 {
                    // Retail `RBR!0x004d7678..0x004d76ee` + `CSoundVoice` ctor `0x004dcc59..0x004dcc72`
                    // (`A3a-O3-3`): broken driveshaft clicks inherit `1..10 m` 3D rolloff.
                    let ds_atten = self
                        .distance_envelopes
                        .driveshaft_broken
                        .eval(dist_m, p.interior_view);
                    for w in 0..4 {
                        let omega = extras.wheel_broken_omega[w];
                        if omega > 10.0 {
                            let period = std::f32::consts::TAU / omega;
                            self.driveshaft_accum[w] += inv_sr;
                            if self.driveshaft_accum[w] > period {
                                self.driveshaft_accum[w] = 0.0;
                                let mut x = self.driveshaft_rng;
                                x ^= x << 13;
                                x ^= x >> 17;
                                x ^= x << 5;
                                self.driveshaft_rng = x;
                                let clip_idx = (x as usize) % self.driveshaft_clips.len();
                                self.driveshaft_voices[w] = Some(GravelPingVoice {
                                    clip_idx,
                                    phase: 0.0,
                                    gain: amp.driveshaft_broken.clamp(0.0, 2.0),
                                    pitch: 1.0,
                                    pan: p.wheel_pans[w],
                                });
                            }
                        } else {
                            self.driveshaft_accum[w] = 0.0;
                        }
                        if let Some(v) = self.driveshaft_voices[w].as_mut() {
                            let pan = v.pan;
                            if let Some(s) = v.next_sample(&self.driveshaft_clips, sr) {
                                let (pl, pr) = pan_gains(pan);
                                ext_sfx_l += s
                                    * ds_atten
                                    * g_effects
                                    * pl
                                    * std::f32::consts::SQRT_2
                                    * self.smooth_vehicle_gate;
                                ext_sfx_r += s
                                    * ds_atten
                                    * g_effects
                                    * pr
                                    * std::f32::consts::SQRT_2
                                    * self.smooth_vehicle_gate;
                            } else {
                                self.driveshaft_voices[w] = None;
                            }
                        }
                    }
                }
                if !self.dogring_rattle_clips.is_empty() {
                    if p.interior_view && extras.dogring_rattle_freq_hz > 1e-4 && extras.dogring_rattle_vol > 1e-4 {
                        let period = (1.0 / extras.dogring_rattle_freq_hz).clamp(0.005, 5.0);
                        self.dogring_rattle_accum += inv_sr;
                        if self.dogring_rattle_accum >= period {
                            self.dogring_rattle_accum -= period;
                            let mut x = self.dogring_rattle_rng;
                            x ^= x << 13;
                            x ^= x >> 17;
                            x ^= x << 5;
                            self.dogring_rattle_rng = x;
                            let clip_idx = (x as usize) % self.dogring_rattle_clips.len();
                            let slot = self
                                .dogring_rattle_voices
                                .iter()
                                .position(Option::is_none)
                                .unwrap_or(0);
                            self.dogring_rattle_voices[slot] = Some(GravelPingVoice {
                                clip_idx,
                                phase: 0.0,
                                // Retail `RBR!0x004d3510`: 2D interior-only `vol * 0.7f * g_effects`.
                                gain: (extras.dogring_rattle_vol * 0.7).clamp(0.0, 2.0),
                                pitch: 1.0,
                                pan: 0.0,
                            });
                        }
                    } else {
                        self.dogring_rattle_accum = 0.0;
                    }
                    // Always advance active rattle cursors outside `if p.interior_view` so
                    // switching cockpit -> exterior drains in-flight samples cleanly instead of
                    // freezing them mid-sample and clicking on return to cockpit.
                    for slot in &mut self.dogring_rattle_voices {
                        let Some(v) = slot.as_mut() else {
                            continue;
                        };
                        if let Some(s) = v.next_sample(&self.dogring_rattle_clips, sr) {
                            if p.interior_view {
                                let scaled = s * g_effects * std::f32::consts::FRAC_1_SQRT_2;
                                stage_l += scaled;
                                stage_r += scaled;
                            }
                        } else {
                            *slot = None;
                        }
                    }
                }
                if self.exhaust_seq_active && !self.exhaust_pops_new_clips.is_empty() {
                    self.exhaust_seq_countdown_44k -= step_44k;
                    if self.exhaust_seq_countdown_44k <= 0.0 {
                        let table = &RETAIL_EXHAUST_POP_SEQS[(self.exhaust_seq_id & 3) as usize];
                        let idx = usize::from(self.exhaust_seq_step);
                        if idx < table.len() {
                            let (clip_slot, delay_44k) = table[idx];
                            let clip_idx = usize::from(clip_slot) % self.exhaust_pops_new_clips.len();
                            self.exhaust_seq_voice = Some(GravelPingVoice {
                                clip_idx,
                                phase: 0.0,
                                gain: (amp.pop * exhaust_pop_atten).clamp(0.0, 2.0),
                                pitch: 1.0,
                                pan: self.smooth_source_pan,
                            });
                            if delay_44k == 0 || idx + 1 >= table.len() {
                                self.exhaust_seq_active = false;
                            } else {
                                self.exhaust_seq_step += 1;
                                self.exhaust_seq_countdown_44k = f32::from(delay_44k);
                            }
                        } else {
                            self.exhaust_seq_active = false;
                        }
                    }
                }
                if let Some(v) = self.exhaust_seq_voice.as_mut() {
                    let pan = v.pan;
                    if let Some(s) = v.next_sample(&self.exhaust_pops_new_clips, sr) {
                        let (pl, pr) = pan_gains(pan);
                        // `A3a-O2-3`: `RBR!0x004af180` (`ExhaustNew`) does not call `0x4d4870` (`1000 Hz` LP).
                        stage_l += s * g_effects * pl * std::f32::consts::SQRT_2;
                        stage_r += s * g_effects * pr * std::f32::consts::SQRT_2;
                    } else {
                        self.exhaust_seq_voice = None;
                    }
                }
            }
            stage_l += env_mono * std::f32::consts::FRAC_1_SQRT_2;
            stage_r += env_mono * std::f32::consts::FRAC_1_SQRT_2;

            // 2c. Stochastic `IMPACT::GRUS` wheelhouse gravel/stone pings (`RBR!0x004d7330`,
            //     `0x004d736e` 20 m exterior cutoff & `[SOUNDDEF::GRAVEL]` 3..10 m attenuation) —
            //     strictly suppressed when `vehicle_paused` is true!
            if !p.vehicle_paused
                && !self.gravel_pings.is_empty()
                && p.gravel_debris_rate > 0.02
                && gravel_atten > 1e-4
            {
                self.gravel_ping_countdown -= 1;
                if self.gravel_ping_countdown <= 0 {
                    let mut x = self.gravel_rng;
                    x ^= x << 13;
                    x ^= x >> 17;
                    x ^= x << 5;
                    self.gravel_rng = x;
                    let idx = (x as usize) % self.gravel_pings.len();
                    let u0 = ((x >> 8) & 0xFF) as f32 / 255.0;
                    let pan = (u0 * 2.0 - 1.0) * 0.72;
                    // Exact `RBR!0x004d73d4..0x004d742e` & `0x004d60f7` (`A3a-O4-5`):
                    // `SetFreqFactor = [0x735c80][surface_id].d0 + (rand() % 10) * 0.02 - 0.1`.
                    let base_d0 = retail_surface_gravel_base_pitch(gravel_surface_id);
                    let jitter_step = (((x >> 16) % 10) as f32) * 0.02 - 0.1;
                    let pitch = base_d0 + jitter_step;
                    let gain = (0.14 + 0.22 * p.gravel_debris_rate)
                        * if p.interior_view { 0.85 } else { 0.65 }
                        * amp.gravel_particles
                        * gravel_atten;
                    // Scalar indexed voice pool: 0 Arc clones, 0 retirement slots consumed!
                    let slot = self
                        .gravel_voices
                        .iter()
                        .position(Option::is_none)
                        .unwrap_or_else(|| {
                            self.gravel_voices
                                .iter()
                                .enumerate()
                                .max_by(|(_, a), (_, b)| {
                                    let pa = a.map_or(0.0, |v| v.phase);
                                    let pb = b.map_or(0.0, |v| v.phase);
                                    pa.total_cmp(&pb)
                                })
                                .map_or(0, |(i, _)| i)
                        });
                    self.gravel_voices[slot] = Some(GravelPingVoice {
                        clip_idx: idx,
                        phase: 0.0,
                        gain: gain.clamp(0.0, 2.0),
                        pitch: pitch.clamp(0.10, 4.0),
                        pan: sanitize_f32(pan, 0.0).clamp(-1.0, 1.0),
                    });
                    let pings_per_sec = 2.5 + 14.0 * p.gravel_debris_rate;
                    let gap = (sr / pings_per_sec) * (0.45 + u0 * 1.15);
                    self.gravel_ping_countdown = gap.clamp(900.0, sr * 1.5) as i32;
                }
            }

            // 2c-i. Periodic off-road foliage/brush scrape scheduler (`RBR!0x004ace10`):
            //       fires 1 of 7 `Audio/Impact/Offroad/01..07.wav` clips when `speed_kmh >= 5.0`
            //       and all 4 wheels are on off-road surfaces; resets timer to `0` on-road,
            //       cadence `10.0 / speed_kmh`, `minDist = 10 m`, `maxDist = 11 m` (int) / `20 m` (ext).
            let offroad_speed_kmh = p.speed_mps * 3.6;
            if p.vehicle_paused || !p.all_wheels_offroad {
                self.offroad_brush_countdown = 0;
            } else if !self.offroad_brush_clips.is_empty() && offroad_speed_kmh >= 5.0 {
                let max_d = if p.interior_view { 11.0 } else { 20.0 };
                let brush_atten = if dist_m <= 10.0 {
                    1.0
                } else if dist_m >= max_d {
                    0.0
                } else {
                    (1.0 - (dist_m - 10.0) / (max_d - 10.0)).clamp(0.0, 1.0)
                };
                self.offroad_brush_countdown -= 1;
                if self.offroad_brush_countdown <= 0 {
                    let gap = ((10.0 / offroad_speed_kmh) * sr).clamp(sr * 0.05, sr * 2.5);
                    self.offroad_brush_countdown = gap as i32;
                    if brush_atten > 1e-4 && amp.offtrack > 1e-4 {
                        let mut x = self.offroad_brush_rng;
                        x ^= x << 13;
                        x ^= x >> 17;
                        x ^= x << 5;
                        self.offroad_brush_rng = x;
                        let idx = (x as usize) % self.offroad_brush_clips.len();
                        let u0 = ((x >> 8) & 0xFF) as f32 / 255.0;
                        let pan = (u0 * 2.0 - 1.0) * 0.78;
                        // Retail `RBR!0x004ace10..0x004ad087` -> `0x004d4940` (`A3-O4-6`): unity pitch
                        // (`0` `SetFrequency` calls) and `1.0 * AMP::Offtrack * SFX_VOL * atten` gain.
                        let pitch: f32 = 1.0;
                        let gain = amp.offtrack * brush_atten;
                        let slot = self
                            .offroad_brush_voices
                            .iter()
                            .position(Option::is_none)
                            .unwrap_or_else(|| {
                                self.offroad_brush_voices
                                    .iter()
                                    .enumerate()
                                    .max_by(|(_, a), (_, b)| {
                                        let pa = a.map_or(0.0, |v| v.phase);
                                        let pb = b.map_or(0.0, |v| v.phase);
                                        pa.total_cmp(&pb)
                                    })
                                    .map_or(0, |(i, _)| i)
                            });
                        self.offroad_brush_voices[slot] = Some(GravelPingVoice {
                            clip_idx: idx,
                            phase: 0.0,
                            gain: gain.clamp(0.0, 2.0),
                            pitch: pitch.clamp(0.25, 4.0),
                            pan: sanitize_f32(pan, 0.0).clamp(-1.0, 1.0),
                        });
                    }
                }
            }

            // 2c-ii. Exterior Replay forest birds (`Audio/Ambient/europe.ini`, `RBR!0x004aaf50..0x004ab301`,
            //        `A3-O4-7`): gated strictly on Replay (`[eax+0x728] == 8`) & `dist > 50 m`,
            //        deterministic 2..5 s cadence, round-robin clips, unity pitch (`0` `SetFrequency`),
            //        and `atten * amp.bird` volume!
            if !p.vehicle_paused
                && !p.interior_view
                && in_replay
                && p.camera_distance_m > 50.0
                && !self.bird_clips.is_empty()
                && amp.bird > 1e-4
            {
                self.bird_countdown -= 1;
                if self.bird_countdown <= 0 {
                    let mut x = self.bird_rng;
                    x ^= x << 13;
                    x ^= x >> 17;
                    x ^= x << 5;
                    self.bird_rng = x;
                    let clip_idx = self.bird_next_idx % self.bird_clips.len();
                    self.bird_next_idx = self.bird_next_idx.wrapping_add(1);
                    // Retail `RBR!0x004ab1fd..0x004ab2b9` (`A3a-O3-5`): spawn each bird voice in 3D
                    // at `listener + (rand%30 - 15, rand%5 + 5, rand%30 - 15)` (`r in [5.0, 23.09] m`)
                    // with `MinDistance = 5.0 m`, `MaxDistance = 30.0 m` 3D spatial rolloff.
                    let dx = (((x >> 8) % 30) as f32) - 15.0;
                    let dy = (((x >> 16) % 5) as f32) + 5.0;
                    let dz = (((x >> 20) % 30) as f32) - 15.0;
                    let spawn_r = (dx * dx + dy * dy + dz * dz).sqrt();
                    let bird_3d_rolloff = DistanceEnvelope::new(5.0, 30.0, 0.0).eval(spawn_r, false);
                    let pan = (dx / 15.0).clamp(-1.0, 1.0) * 0.85;
                    let atten = (p.camera_distance_m * 0.01).clamp(0.0, 1.0);
                    let gain = atten * amp.bird * bird_3d_rolloff;
                    let slot = self
                        .bird_voices
                        .iter()
                        .position(Option::is_none)
                        .unwrap_or(0);
                    self.bird_voices[slot] = Some(GravelPingVoice {
                        clip_idx,
                        phase: 0.0,
                        gain: gain.clamp(0.0, 2.0),
                        pitch: 1.0,
                        pan,
                    });
                    // Retail `RBR!0x004ab1b0`: `2.0 + (rand() % 4)` seconds (`2..=5 s`).
                    let interval_s = 2.0 + ((x & 3) as f32);
                    self.bird_countdown = (sr * interval_s).clamp(sr, sr * 6.0) as i32;
                }
            }

            // 2d. Stereo trackside wall/bank early reflections (`RBR!0x004b11cc..0x004b1434`, `A3a-O5-1`):
            //     taps ONLY the pre-`AMP::Engine` engine signal (`0x004ced33`, `A3a-O3-8`; never
            //     tyres, wind, rain, helicopter, crowd, or scrape) scaled by `cam_scale` (`[esi+0x1d8]`).
            //     Dual-tap crossfade (`RBR!0x004accc5..0x004acce2`) prevents zipper clicks across `.dls`
            //     spline motion and interior↔exterior switches.
            let refl_src = self.engine.last_unfiltered_eng()
                * retail_engine_cam_scale(&p)
                * g_engine
                * self.smooth_vehicle_gate;
            self.wall_refl_buf[self.wall_refl_write] = if refl_src.is_finite() { refl_src } else { 0.0 };
            if self.wall_refl_xfade_l >= 1.0 && self.wall_refl_tap_l_cur != tap_l {
                self.wall_refl_tap_l_prev = self.wall_refl_tap_l_cur;
                self.wall_refl_tap_l_cur = tap_l;
                self.wall_refl_xfade_l = 0.0;
            }
            let raw_l = if self.wall_refl_xfade_l < 1.0 {
                let a = self.wall_refl_buf
                    [(self.wall_refl_write + refl_len - self.wall_refl_tap_l_prev) % refl_len];
                let b = self.wall_refl_buf
                    [(self.wall_refl_write + refl_len - self.wall_refl_tap_l_cur) % refl_len];
                let t = self.wall_refl_xfade_l;
                self.wall_refl_xfade_l = (self.wall_refl_xfade_l + refl_xfade_step).min(1.0);
                a + (b - a) * t
            } else {
                self.wall_refl_buf
                    [(self.wall_refl_write + refl_len - self.wall_refl_tap_l_cur) % refl_len]
            };
            if self.wall_refl_xfade_r >= 1.0 && self.wall_refl_tap_r_cur != tap_r {
                self.wall_refl_tap_r_prev = self.wall_refl_tap_r_cur;
                self.wall_refl_tap_r_cur = tap_r;
                self.wall_refl_xfade_r = 0.0;
            }
            let raw_r = if self.wall_refl_xfade_r < 1.0 {
                let a = self.wall_refl_buf
                    [(self.wall_refl_write + refl_len - self.wall_refl_tap_r_prev) % refl_len];
                let b = self.wall_refl_buf
                    [(self.wall_refl_write + refl_len - self.wall_refl_tap_r_cur) % refl_len];
                let t = self.wall_refl_xfade_r;
                self.wall_refl_xfade_r = (self.wall_refl_xfade_r + refl_xfade_step).min(1.0);
                a + (b - a) * t
            } else {
                self.wall_refl_buf
                    [(self.wall_refl_write + refl_len - self.wall_refl_tap_r_cur) % refl_len]
            };
            self.wall_refl_write = if self.wall_refl_write + 1 >= refl_len {
                0
            } else {
                self.wall_refl_write + 1
            };
            self.wall_refl_lp_l = smooth_finite(self.wall_refl_lp_l, raw_l, alpha_refl_lp, 0.0);
            self.wall_refl_lp_r = smooth_finite(self.wall_refl_lp_r, raw_r, alpha_refl_lp, 0.0);

            // Apply smooth vehicle pause gate to BOTH continuous vehicle and buffered wall reflections
            // so long `.dls` delay lines (up to ~0.56 s) silence cleanly with the pause gate.
            // Open/detached cabin door bleed (`RBR!0x004b13a1..0x004b1509`) injects **unfiltered
            // pre-400 Hz-cabin-LP exterior engine PCM** (`CDXEngine+0x20df8`) into the affected side!
            let door_bleed_src = (self.engine.last_unfiltered_eng() * g_engine).clamp(-0.75, 0.75);
            let mut veh_l = (stage_l
                + self.wall_refl_lp_l * self.smooth_refl_l
                + door_bleed_src * door_leak_l)
                * self.smooth_vehicle_gate;
            let mut veh_r = (stage_r
                + self.wall_refl_lp_r * self.smooth_refl_r
                + door_bleed_src * door_leak_r)
                * self.smooth_vehicle_gate;

            // 3. One-shot SFX separated into Stage bus (paused when `vehicle_paused`) and UI bus (always live),
            //    plus zero-Arc scalar gravel ping and ambient bird voices on the Stage bus.
            //    Exterior-origin stage sounds (plus tyre loops accumulated above) pass through
            //    retail's 1000 Hz interior LP (`RBR!0x004dde60`) when `interior_view == true`.
            if !p.vehicle_paused {
                for slot in &mut self.gravel_voices {
                    let Some(v) = slot.as_mut() else {
                        continue;
                    };
                    let pan = v.pan;
                    if let Some(s) = v.next_sample(&self.gravel_pings, sr) {
                        let (pl, pr) = pan_gains(pan);
                        ext_sfx_l += s * g_tyres * pl * std::f32::consts::SQRT_2 * self.smooth_vehicle_gate;
                        ext_sfx_r += s * g_tyres * pr * std::f32::consts::SQRT_2 * self.smooth_vehicle_gate;
                    } else {
                        *slot = None;
                    }
                }
                for slot in &mut self.offroad_brush_voices {
                    let Some(v) = slot.as_mut() else {
                        continue;
                    };
                    let pan = v.pan;
                    if let Some(s) = v.next_sample(&self.offroad_brush_clips, sr) {
                        let (pl, pr) = pan_gains(pan);
                        // `A3a-O2-3`: `RBR!0x004acee0` (`COffroad`) does not call `0x4d4870` (`1000 Hz` LP).
                        veh_l += s * g_effects * pl * std::f32::consts::SQRT_2 * self.smooth_vehicle_gate;
                        veh_r += s * g_effects * pr * std::f32::consts::SQRT_2 * self.smooth_vehicle_gate;
                    } else {
                        *slot = None;
                    }
                }
                for slot in &mut self.bird_voices {
                    let Some(v) = slot.as_mut() else {
                        continue;
                    };
                    let pan = v.pan;
                    if let Some(s) = v.next_sample(&self.bird_clips, sr) {
                        let (pl, pr) = pan_gains(pan);
                        let bird_gate = if p.interior_view { 0.0 } else { self.smooth_vehicle_gate };
                        veh_l += s * g_effects * pl * std::f32::consts::SQRT_2 * bird_gate;
                        veh_r += s * g_effects * pr * std::f32::consts::SQRT_2 * bird_gate;
                    } else {
                        *slot = None;
                    }
                }
            }
            let mut ui_l = 0.0f32;
            let mut ui_r = 0.0f32;
            let mut i = 0;
            while i < self.one_shots.len() {
                let bus = self.one_shots[i].bus;
                if bus == VoiceBus::Stage && p.vehicle_paused {
                    i += 1;
                    continue;
                }
                let pan = self.one_shots[i].pan;
                let ext_orig = self.one_shots[i].exterior_origin;
                let dist_bus = self.one_shots[i].distance_bus;
                if let Some(s) = self.one_shots[i].next_sample(sr) {
                    let (pl, pr) = pan_gains(pan);
                    let dist_atten = self
                        .distance_envelopes
                        .eval_bus(dist_bus, dist_m, p.interior_view);
                    // Retail `0x01660e10` (`SFX_VOL`) drives ExhaustPop (`0x004af327`/`0x004af45b`),
                    // Transmission one-shots (`0x004d34db`/`0x004d354b`), and BlowOffValve (`0x004d3cfa`);
                    // only `DistanceBus::Tire` routes to `g_tyres`.
                    let channel_gain = match (bus, dist_bus) {
                        (VoiceBus::Ui, _) => g_effects,
                        (VoiceBus::Stage, DistanceBus::Tire) => g_tyres,
                        (VoiceBus::Stage, _) => g_effects,
                    };
                    let s_att = s * dist_atten * channel_gain;
                    let pl = pl * std::f32::consts::SQRT_2;
                    let pr = pr * std::f32::consts::SQRT_2;
                    match bus {
                        VoiceBus::Stage if ext_orig => {
                            ext_sfx_l += s_att * pl * self.smooth_vehicle_gate;
                            ext_sfx_r += s_att * pr * self.smooth_vehicle_gate;
                        }
                        VoiceBus::Stage => {
                            veh_l += s_att * pl * self.smooth_vehicle_gate;
                            veh_r += s_att * pr * self.smooth_vehicle_gate;
                        }
                        VoiceBus::Ui => {
                            ui_l += s * g_effects * pl;
                            ui_r += s * g_effects * pr;
                        }
                    }
                    i += 1;
                } else {
                    let done = self.one_shots.swap_remove(i);
                    self.retire_clip(done.clip);
                }
            }
            if p.interior_view {
                veh_l += self.interior_lp_l.process(ext_sfx_l);
                veh_r += self.interior_lp_r.process(ext_sfx_r);
            } else {
                self.interior_lp_l.reset();
                self.interior_lp_r.reset();
                veh_l += ext_sfx_l;
                veh_r += ext_sfx_r;
            }

            // 4. Co-driver sequential speech bus (paused cleanly when `vehicle_paused` is true so
            //    active notes freeze in place and never leak into or duck menu music!).
            let mut codriver_sample = 0.0f32;
            if !p.vehicle_paused {
                if self.active_codriver.is_none() {
                    if self.codriver_gap_samples > 0 {
                        self.codriver_gap_samples -= 1;
                    } else if let Some(next_item) = self.codriver_queue.pop_front() {
                        self.active_codriver = Some(OneShotVoice {
                            clip: next_item.clip,
                            phase: 0.0,
                            gain: next_item.gain,
                            pitch: 1.0,
                            pan: 0.0,
                            bus: VoiceBus::Stage,
                            exterior_origin: false,
                            distance_bus: DistanceBus::None,
                            svf_cutoff_hz: 0.0,
                            svf_low: 0.0,
                            svf_band: 0.0,
                        });
                    }
                }
                if let Some(voice) = &mut self.active_codriver {
                    if let Some(s) = voice.next_sample(sr) {
                        codriver_sample = s;
                    } else if let Some(done) = self.active_codriver.take() {
                        self.retire_clip(done.clip);
                        // Exact `RBR!0x004d2ea9..0x004d2f36` (`0x007354e8 = 0.37151927f`,
                        // `16384/44100` s) & `0x00573ea3..0x00573ebb` (`A3a-O7-5`):
                        // `0.37151927 s` gap while `[CHUD+0x140] <= 0.0`, `0.0 s` live.
                        self.codriver_gap_samples = if sanitize_f32(p.stage_elapsed_s, 0.0) <= 0.0 {
                            (0.371_519_27 * sr).round() as usize
                        } else {
                            0
                        };
                    }
                }
                // Dedicated 1-slot heavy-impact vocal reaction voice (`ugh`/`ughhard`, interior only),
                // overlaying cleanly without stomping `active_codriver` or `codriver_queue`.
                if let Some(voice) = &mut self.impact_reaction_voice {
                    if let Some(s) = voice.next_sample(sr) {
                        if p.interior_view {
                            codriver_sample += s;
                        }
                    } else if let Some(done) = self.impact_reaction_voice.take() {
                        self.retire_clip(done.clip);
                    }
                }
            }

            // 4b. Dedicated UI-bus co-driver audition queue (advances unconditionally even while
            //     `vehicle_paused == true`, routes into `ui_l`/`ui_r`, never touches frozen stage
            //     `codriver_queue` or `codriver_env`/`smooth_duck`, and still obeys master mute).
            if self.active_codriver_preview.is_none() {
                if self.codriver_preview_gap_samples > 0 {
                    self.codriver_preview_gap_samples -= 1;
                } else if let Some(next_clip) = self.codriver_preview_queue.pop_front() {
                    self.active_codriver_preview = Some(OneShotVoice {
                        clip: next_clip,
                        phase: 0.0,
                        gain: 0.92,
                        pitch: 1.0,
                        pan: 0.0,
                        bus: VoiceBus::Ui,
                        exterior_origin: false,
                        distance_bus: DistanceBus::None,
                        svf_cutoff_hz: 0.0,
                        svf_low: 0.0,
                        svf_band: 0.0,
                    });
                }
            }
            if let Some(voice) = &mut self.active_codriver_preview {
                if let Some(s) = voice.next_sample(sr) {
                    ui_l += s * g_codriver;
                    ui_r += s * g_codriver;
                } else if let Some(done) = self.active_codriver_preview.take() {
                    self.retire_clip(done.clip);
                    // Pre-stage menu audition (`[CHUD+0x140] <= 0.0`): exact `16384/44100 s` (`A3a-O7-5`).
                    self.codriver_preview_gap_samples = (0.371_519_27 * sr).round() as usize;
                }
            }
            codriver_sample *= g_codriver;

            // Track actual co-driver speech envelope for telemetry; retail `CDXSpeech`
            // (`RBR!0x004d2e80..0x004d2f62`, `A3a-O7-6`) plays directly at `CODRV_VOL` with
            // ZERO ducking of stage vehicle audio (`smooth_duck = 1.0`).
            let cd_mag = codriver_sample.abs();
            self.codriver_env = if cd_mag > self.codriver_env {
                cd_mag
            } else {
                self.codriver_env * codriver_env_decay
            };
            if !self.codriver_env.is_finite() || self.codriver_env < 1e-6 {
                self.codriver_env = 0.0;
            }
            let _ = alpha_duck;
            self.smooth_duck = 1.0;

            // 5. Stereo Frontend / Service Park / Replay music (`Audio/Sound.ini`, `RBR!0x004b4760`),
            //    preserving native stereo L/R channels and NEVER ducked by paused/silent speech.
            let mut music_l = 0.0f32;
            let mut music_r = 0.0f32;
            if self.smooth_music_fe > 1e-4
                && let Some(v) = &mut self.music_frontend
            {
                let (ml, mr) = v.next_stereo(sr);
                music_l += ml * self.smooth_music_fe * g_music;
                music_r += mr * self.smooth_music_fe * g_music;
            }
            if self.smooth_music_sp > 1e-4
                && let Some(v) = &mut self.music_service_park
            {
                let (ml, mr) = v.next_stereo(sr);
                music_l += ml * self.smooth_music_sp * g_music;
                music_r += mr * self.smooth_music_sp * g_music;
            }
            if self.smooth_music_rp > 1e-4
                && let Some(v) = self.music_replay_tracks.get_mut(self.active_replay_track)
            {
                let (ml, mr) = v.next_stereo(sr);
                let rp_gain =
                    self.smooth_music_rp * self.smooth_replay_music_duck * g_replay_music;
                music_l += ml * rp_gain;
                music_r += mr * rp_gain;
            }
            // 5b. Service Park garage ambient bed + 3D workshop tool FX (`Audio/Service.ini`, `RBR!0x004b9410`),
            //     active ONLY in `MusicMode::ServicePark` with `service_ambience_level > 0`.
            if self.smooth_service_bg_gain > 1e-4
                && let Some(v) = &mut self.service_bg
            {
                let s = v.next_sample(sr, 1.0) * self.smooth_service_bg_gain * g_effects;
                music_l += s * std::f32::consts::FRAC_1_SQRT_2;
                music_r += s * std::f32::consts::FRAC_1_SQRT_2;
            }
            if p.music_mode == MusicMode::ServicePark
                && p.service_ambience_level > 1e-3
                && !self.service_fx_clips.is_empty()
                && amp.servicepark_fx > 1e-4
            {
                self.service_fx_countdown -= 1;
                if self.service_fx_countdown <= 0 {
                    let mut x = self.service_fx_rng;
                    x ^= x << 13;
                    x ^= x >> 17;
                    x ^= x << 5;
                    self.service_fx_rng = x;
                    let clip_idx = (x as usize) % self.service_fx_clips.len();
                    let u0 = ((x >> 8) & 0xFF) as f32 / 255.0;
                    let u1 = ((x >> 16) & 0xFF) as f32 / 255.0;
                    let pan = (u0 * 2.0 - 1.0) * 0.85;
                    let gain = (0.20 + 0.14 * u1) * p.service_ambience_level * amp.servicepark_fx;
                    let slot = self
                        .service_fx_voices
                        .iter()
                        .position(Option::is_none)
                        .unwrap_or(0);
                    self.service_fx_voices[slot] = Some(GravelPingVoice {
                        clip_idx,
                        phase: 0.0,
                        gain: gain.clamp(0.0, 2.0),
                        pitch: 0.94 + u1 * 0.12,
                        pan,
                    });
                    let interval_s = 2.5 + u0 * 3.5;
                    self.service_fx_countdown = (sr * interval_s).clamp(sr, sr * 7.0) as i32;
                }
                for slot in &mut self.service_fx_voices {
                    let Some(v) = slot.as_mut() else {
                        continue;
                    };
                    let pan = v.pan;
                    if let Some(s) = v.next_sample(&self.service_fx_clips, sr) {
                        let (pl, pr) = pan_gains(pan);
                        music_l += s * g_effects * pl;
                        music_r += s * g_effects * pr;
                    } else {
                        *slot = None;
                    }
                }
            } else {
                self.service_fx_voices = [None; MAX_AMBIENT_POINT_VOICES];
            }

            // 5c. `DirectorsCut.dll` ambient WAV bed (`0x10086b30` / `0x10086ec0`, `A3a-O1-2`):
            //     `WINMM.dll!PlaySoundA(path, NULL, SND_ASYNC|SND_LOOP)` plays native full-length
            //     stereo from sample `0` on each start/switch, independent of RBR `Effects` volume,
            //     with fast anti-pop gain smoothing.
            if p.dc_ambient_slot != self.dc_ambient_last_slot {
                if let Some(slot_idx) = p.dc_ambient_slot.checked_sub(1)
                    && let Some(Some(v)) = self.dc_ambient_voices.get_mut(slot_idx as usize)
                {
                    v.reset();
                }
                self.dc_ambient_last_slot = p.dc_ambient_slot;
            }
            let mut dc_l = 0.0f32;
            let mut dc_r = 0.0f32;
            for idx in 0..3 {
                let target = if p.dc_ambient_slot == (idx + 1) as u8 {
                    1.0
                } else {
                    0.0
                };
                self.smooth_dc_ambient_gains[idx] =
                    smooth_finite(self.smooth_dc_ambient_gains[idx], target, alpha_fast, 0.0);
                let g = self.smooth_dc_ambient_gains[idx];
                if g > 1e-4
                    && let Some(v) = self.dc_ambient_voices[idx].as_mut()
                {
                    let (dl, dr) = v.next_stereo(sr);
                    dc_l += dl * g;
                    dc_r += dr * g;
                }
            }

            // 6. Combine Stage (ducked) + Co-Driver + Music + UI + DC Ambient, then soft-limit & master gain.
            let raw_l = veh_l * self.smooth_duck + codriver_sample + music_l + ui_l + dc_l;
            let raw_r = veh_r * self.smooth_duck + codriver_sample + music_r + ui_r + dc_r;
            let out_l = soft_limit(raw_l * self.smooth_master_vol);
            let out_r = soft_limit(raw_r * self.smooth_master_vol);

            if channels == 1 {
                frame[0] = 0.5 * (out_l + out_r);
            } else {
                frame[0] = out_l;
                frame[1] = out_r;
                if channels > 2 {
                    frame[2..].fill(0.0);
                }
            }
        }
        // Always clear any trailing partial frame so caller sentinel/stale values never leak out.
        chunks.into_remainder().fill(0.0);
    }
}

#[inline]
fn reflection_buffer_len(sample_rate: f32) -> usize {
    let sr = normalize_sample_rate(sample_rate);
    // Retail `RBR!0x004acba4` caps reflection delay at `0x60c0` samples @ 44.1 kHz (~0.562 s / ~191 m).
    (((f64::from(sr) * 0.565).ceil()) as usize).clamp(2048, 220_000)
}

#[inline]
fn pan_gains(pan: f32) -> (f32, f32) {
    let p = sanitize_f32(pan, 0.0).clamp(-1.0, 1.0);
    (((1.0 - p) * 0.5).sqrt(), ((1.0 + p) * 0.5).sqrt())
}

#[inline]
fn smooth_finite(cur: f32, target: f32, alpha: f32, fallback: f32) -> f32 {
    let base = if cur.is_finite() { cur } else { fallback };
    let t = if target.is_finite() { target } else { fallback };
    let next = base + (t - base) * alpha;
    if next.is_finite() { next } else { fallback }
}

#[inline]
fn soft_limit(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    x.tanh().clamp(-1.0, 1.0)
}

/// Exact retail/NGP `CTireSnd::Update` 3-factor tyre rolling/skid voice selector and normalized
/// gain (`RBR!0x004d6197..0x004d6399`, `NGP.dll!0x100f1510..0x100f15ee`).
///
/// Returns `(is_skidding, gain_01)`:
/// - `is_skidding = slip_norm > threshold` (`[ebx+0x2c4]`)
/// - `load_t = min(1, Fz_N / 5000)`
/// - `slip_t = 1.0` if `slip_norm >= 2.0`, else `(slip_norm - threshold) * 1.3333334` if
///   `slip_norm >= threshold`, else `0.5` on tarmac / `0.0` on loose surfaces
/// - `spd_t = min(1, slip_vel_rads / 40)` (`RBR!0x004d613a..0x004d6285`, `[ebp+0x20] = [wheel+0x440]`)
/// - `atten = min(1, hub_speed_mps * 0.05 + slip_vel_rads * 0.10)` (`RBR!0x004d631d..0x004d6385`, `[ebp+0x24] = [wheel+0x444]`)
/// - `gain_01 = min(4000, (spd_t + slip_t + load_t) * 2000 * atten) / 4000`
///
/// Provenance: rbr_sse_non4gb:0x004d5fd0, rbr_sse_non4gb:0x00532ae1, ngp_dll:0x100f1510
#[must_use]
pub fn compute_retail_tyre_sound_gain(
    normal_load_n: f32,
    slip_norm: f32,
    hub_speed_mps: f32,
    slip_vel_rads: f32,
    is_tarmac: bool,
    tarmac_threshold: f32,
    loose_threshold: f32,
) -> (bool, f32) {
    let fz = sanitize_f32(normal_load_n, 0.0).max(0.0);
    let slip = sanitize_f32(slip_norm, 0.0).max(0.0);
    let v = sanitize_f32(hub_speed_mps, 0.0).max(0.0);
    let sv = sanitize_f32(slip_vel_rads, 0.0).max(0.0);
    let thresh = sanitize_f32(
        if is_tarmac {
            tarmac_threshold
        } else {
            loose_threshold
        },
        rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
    )
    .clamp(0.10, 2.0);
    let is_skidding = slip > thresh;
    let load_t = (fz / 5000.0).min(1.0);
    let slip_t = if slip >= 2.0 {
        1.0
    } else if slip >= thresh {
        ((slip - thresh) * 1.333_333_4).clamp(0.0, 1.0)
    } else if is_tarmac {
        0.5
    } else {
        0.0
    };
    // Exact `RBR!0x004d613a..0x004d6385` (`A3a-O5-4`): `spd_t` uses `slip_vel_rads / 40.0`,
    // and `atten` uses `hub_speed_mps * 0.05 + slip_vel_rads * 0.10`.
    let spd_t = (sv / 40.0).min(1.0);
    let atten = (v * 0.05 + sv * 0.10).min(1.0);
    let gain = (((spd_t + slip_t + load_t) * 2000.0 * atten).min(4000.0) / 4000.0).clamp(0.0, 1.0);
    (is_skidding, gain)
}

#[inline]
fn sanitize_params(mut p: AudioVehicleParams) -> AudioVehicleParams {
    p.engine_rpm = sanitize_f32(p.engine_rpm, 1100.0).clamp(0.0, 20_000.0);
    p.throttle = sanitize_f32(p.throttle, 0.0).clamp(0.0, 1.0);
    p.brake = sanitize_f32(p.brake, 0.0).clamp(0.0, 1.0);
    p.speed_mps = sanitize_f32(p.speed_mps, 0.0).abs().clamp(0.0, 150.0);
    p.boost_norm = sanitize_f32(p.boost_norm, 0.0).clamp(0.0, 1.0);
    p.fmod_boost_norm = sanitize_f32(p.fmod_boost_norm, 0.0).clamp(0.0, 1.0);
    p.wheel_speed_kmh = sanitize_f32(p.wheel_speed_kmh, 0.0).abs().clamp(0.0, 350.0);
    p.camera_distance_m = sanitize_f32(p.camera_distance_m, 4.5).clamp(0.0, 1500.0);
    p.camera_cone_deg = sanitize_f32(p.camera_cone_deg, 0.0).clamp(0.0, 180.0);
    p.tyre_slip = sanitize_f32(p.tyre_slip, 0.0).clamp(0.0, 1.0);
    p.grounded_ratio = sanitize_f32(p.grounded_ratio, 1.0).clamp(0.0, 1.0);
    p.scrape_intensity = sanitize_f32(p.scrape_intensity, 0.0).clamp(0.0, 1.0);
    p.water_depth = sanitize_f32(p.water_depth, 0.0).clamp(0.0, 1.0);
    p.road_wetness = sanitize_f32(p.road_wetness, 0.0).clamp(0.0, 1.0);
    p.rain_intensity = sanitize_f32(p.rain_intensity, 0.0).clamp(0.0, 1.0);
    p.wind_ambient = sanitize_f32(p.wind_ambient, 0.0).clamp(0.0, 1.0);
    p.crowd_level = sanitize_f32(p.crowd_level, 0.0).clamp(0.0, 1.0);
    p.gravel_debris_rate = sanitize_f32(p.gravel_debris_rate, 0.0).clamp(0.0, 1.0);
    p.wall_reflection_l = sanitize_f32(p.wall_reflection_l, 0.0).clamp(0.0, 1.0);
    p.wall_reflection_r = sanitize_f32(p.wall_reflection_r, 0.0).clamp(0.0, 1.0);
    p.refl_dist_l_m = sanitize_f32(p.refl_dist_l_m, 5.78).clamp(1.0, 190.0);
    p.refl_dist_r_m = sanitize_f32(p.refl_dist_r_m, 7.82).clamp(1.0, 190.0);
    p.doppler_ratio = sanitize_f32(p.doppler_ratio, 1.0).clamp(0.70, 1.40);
    p.heli_level = sanitize_f32(p.heli_level, 0.0).clamp(0.0, 1.0);
    p.service_ambience_level = sanitize_f32(p.service_ambience_level, 0.0).clamp(0.0, 1.0);
    p.master_volume = sanitize_f32(p.master_volume, 0.85).clamp(0.0, 1.5);
    p.source_pan = sanitize_f32(p.source_pan, 0.0).clamp(-1.0, 1.0);
    p.tarmac_skid_threshold = sanitize_f32(
        p.tarmac_skid_threshold,
        rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
    )
    .clamp(0.10, 2.0);
    p.loose_skid_threshold = sanitize_f32(
        p.loose_skid_threshold,
        rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
    )
    .clamp(0.10, 2.0);
    p.engine_min_rpm = sanitize_f32(p.engine_min_rpm, 500.0).clamp(100.0, 2000.0);
    p.battery_health = sanitize_f32(p.battery_health, 1.0).clamp(0.0, 1.0);
    p.engine_cam_scale = sanitize_f32(p.engine_cam_scale, 0.0).clamp(0.0, 2.0);
    p.turbo_omega_rad_s = sanitize_f32(p.turbo_omega_rad_s, 0.0).clamp(0.0, 25_000.0);
    p.turbo_load = sanitize_f32(p.turbo_load, 0.0).max(0.0);
    p.trans_omega_in_rad_s = sanitize_f32(p.trans_omega_in_rad_s, 0.0).abs().clamp(0.0, 10_000.0);
    p.trans_omega_out_rad_s = sanitize_f32(p.trans_omega_out_rad_s, 0.0).abs().clamp(0.0, 10_000.0);
    p.trans_teeth_1 = p.trans_teeth_1.min(256);
    p.trans_teeth_2 = p.trans_teeth_2.clamp(1, 256);
    p.trans_torque_nm = sanitize_f32(p.trans_torque_nm, 0.0).abs().clamp(0.0, 10_000.0);
    const DEFAULT_WHEEL_PAN: [f32; 4] = [-0.55, 0.55, -0.55, 0.55];
    for (wi, &def_pan) in DEFAULT_WHEEL_PAN.iter().enumerate() {
        p.wheel_speeds_kmh[wi] = sanitize_f32(p.wheel_speeds_kmh[wi], 0.0)
            .abs()
            .clamp(0.0, 350.0);
        p.wheel_hub_speeds_mps[wi] = sanitize_f32(p.wheel_hub_speeds_mps[wi], 0.0)
            .abs()
            .clamp(0.0, 150.0);
        p.wheel_slips[wi] = sanitize_f32(p.wheel_slips[wi], 0.0).clamp(0.0, 4.0);
        p.wheel_normal_loads_n[wi] =
            sanitize_f32(p.wheel_normal_loads_n[wi], 3200.0).clamp(0.0, 30_000.0);
        p.wheel_slip_vels_mps[wi] =
            sanitize_f32(p.wheel_slip_vels_mps[wi], 0.0).clamp(0.0, 500.0);
        p.wheel_bump_vel_mps[wi] =
            sanitize_f32(p.wheel_bump_vel_mps[wi], 0.0).clamp(0.0, 50.0);
        p.wheel_pans[wi] = sanitize_f32(p.wheel_pans[wi], def_pan).clamp(-1.0, 1.0);
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage1b1_l2b_gravel_ping_uses_retail_1m_10m_envelope() {
        // Retail `RBR!0x004d7529..0x004d753c` (`CGravelSnd::Update`) hardcodes `MaxDistance = 10.0`
        // and `MinDistance = 1.0`, overriding `[SOUNDDEF::GRAVEL]`'s `MinDistance = 3.0`.
        let def_env = IngameDistanceEnvelopes::default();
        let gain_1m = def_env.gravel.eval(1.0, false);
        let gain_2m = def_env.gravel.eval(2.0, false);
        assert!(
            (gain_1m - 1.0).abs() < 1e-6 && gain_2m < 0.7,
            "L2b: gravel ping must attenuate at 2.0 m (MinDistance=1.0 m), got 1m={gain_1m:.4}, 2m={gain_2m:.4}"
        );
        let ini_str = "[SOUNDDEF::GRAVEL]\nVolume=1.0\nMinDistance=3.0\nMaxDistance=10.0\nOutsideVolume=0.0\n";
        let doc = rbr_formats::ini::IniDoc::parse_str(ini_str);
        let defs = IngameSoundDefs::from_ini(&doc);
        let from_ini = IngameDistanceEnvelopes::from_ini(&defs);
        let ini_2m = from_ini.gravel.eval(2.0, false);
        assert!(
            ini_2m < 0.7,
            "L2b: gravel ping must ignore SOUNDDEF::GRAVEL MinDistance=3.0 per 0x004d7535, got 2m={ini_2m:.4}"
        );
    }

    #[test]
    fn stage1d_b3_slider_gain_curve_and_osnd_incar_semantics() {
        // Exact `RBR!0x004d2740` / `0x004d2060`: <0.0001 -> 0.0, 1.0 -> 1.0, 0.5 -> 10^(-6/20).
        assert_eq!(rbr_slider_to_linear_gain(0.0), 0.0);
        assert_eq!(rbr_slider_to_linear_gain(0.00009), 0.0);
        assert_eq!(rbr_slider_to_linear_gain(f32::NAN), 0.0);
        assert_eq!(rbr_slider_to_linear_gain(1.0), 1.0);
        assert_eq!(rbr_slider_to_linear_gain(1.5), 1.0);
        let half = rbr_slider_to_linear_gain(0.5);
        let expected_half = 10.0f32.powf(-6.0 / 20.0);
        assert!(
            (half - expected_half).abs() < 1e-5,
            "0.5 slider must match -6.0 dB ({expected_half:.6}), got {half:.6}"
        );

        // `AudioMixerGains` INI roundtrip preserves all 6 channels + `OSND_INCAR`.
        let g = AudioMixerGains {
            engine: 0.75,
            codriver: 0.95,
            effects: 0.40,
            music: 0.20,
            tyres: 0.65,
            replay_music: 0.10,
            force_in_car_sound: true,
        };
        let ini_doc = rbr_formats::ini::IniDoc::parse_str(&g.format_ini_section());
        let parsed = AudioMixerGains::from_ini_section(
            ini_doc.section("AUDIO").unwrap(),
            AudioMixerGains::retail_default(),
        );
        assert_eq!(parsed, g);

        // `OSND_INCAR` mutes birds (interior) in live driving, ignored in Replay (`MusicMode::Replay`).
        let clip = Arc::new(AudioClip {
            sample_rate: 44_100,
            samples: vec![0.5; 4410],
        });
        let mut m = MixerState::new(
            44_100.0,
            EngineSynth::load_for_car(std::path::Path::new(""), "test"),
            [None, None, None],
            [None, None, None],
        );
        m.mixer_gains = AudioMixerGains {
            engine: 0.0,
            codriver: 1.0,
            effects: 0.0,
            music: 0.0,
            tyres: 0.0,
            replay_music: 0.0,
            force_in_car_sound: true,
        };
        m.params.interior_view = false;
        m.params.music_mode = MusicMode::Off;
        m.params.master_volume = 1.0;
        m.enqueue_codriver_clip(Arc::clone(&clip));
        let mut buf = vec![0.0f32; 512];
        m.mix_interleaved(&mut buf, 2);
        let cd_energy: f32 = buf.iter().map(|s| s * s).sum();
        assert!(cd_energy > 0.1, "codriver channel must remain audible when engine/effects muted");

        // Muting codriver channel silences it completely.
        m.mixer_gains.codriver = 0.0;
        let mut buf2 = vec![0.0f32; 512];
        m.mix_interleaved(&mut buf2, 2);
        let cd_muted: f32 = buf2.iter().map(|s| s * s).sum();
        assert!(cd_muted < 1e-8, "codriver=0.0 must silence codriver bus completely, got {cd_muted}");
    }

    #[test]
    fn outer_r4_a3_r4_mixer_stereo_pan_no_062_refl_ramp_and_exact_brush_bird_voices() {
        // 1. `A3-O4-2` / `A3-R4-BLK-2`: Engine mixer output preserves full stereo separation (`pan = +1.0`
        //    yields `L == 0.0`, no `0.72/0.28` collapse) AND unity center gain (`no 0.62` double attenuation).
        //    Keep DC small (`0.02` -> `0.08` after 4x pre-gain) so `soft_limit` (`tanh`) stays linear (`< 0.3%`).
        let dc_eng = EngineSynth::from_dc_pcm_for_test(0.02);
        let mut m_pan = MixerState::new(
            48_000.0,
            dc_eng.clone(),
            [None, None, None],
            [None, None, None],
        );
        m_pan.smooth_source_pan = 1.0;
        m_pan.params = AudioVehicleParams {
            engine_rpm: 4000.0,
            throttle: 1.0,
            interior_view: true,
            source_pan: 1.0,
            master_volume: 1.0,
            wind_ambient: 0.0,
            ..AudioVehicleParams::default()
        };
        let mut buf_pan = vec![0.0f32; 4096 * 2];
        m_pan.mix_interleaved(&mut buf_pan, 2);
        let last_l = buf_pan[buf_pan.len() - 2];
        let last_r = buf_pan[buf_pan.len() - 1];
        assert!(
            last_l.abs() < 1e-5 && last_r.abs() > 0.05,
            "A3-O4-2: source_pan=+1.0 must keep L==0 (no 0.72/0.28 collapse), got L={last_l}, R={last_r}"
        );
        // Center pan unity check (`no 0.62`): compare MixerState center sample vs raw `EngineSynth` sample.
        let mut m_ctr = MixerState::new(
            48_000.0,
            dc_eng.clone(),
            [None, None, None],
            [None, None, None],
        );
        m_ctr.smooth_vehicle_gate = 1.0;
        m_ctr.smooth_master_vol = 1.0;
        m_ctr.params = AudioVehicleParams {
            engine_rpm: 4000.0,
            throttle: 1.0,
            interior_view: true,
            source_pan: 0.0,
            master_volume: 1.0,
            wind_ambient: 0.0,
            ..AudioVehicleParams::default()
        };
        let mut raw_eng = dc_eng.clone();
        let mut raw_last = 0.0f32;
        for _ in 0..4096 {
            let (l, _, _) = raw_eng.next_stereo_sample_attenuated(
                &m_ctr.params,
                48_000.0,
                1.0,
                1.0,
                1.0,
                1.0,
                m_ctr.amp_sounds.engine,
                m_ctr.amp_sounds.turbo,
                m_ctr.amp_sounds.engine_transmission,
                m_ctr.amp_sounds.transmission_diff,
            );
            raw_last = l;
        }
        let mut buf_ctr = vec![0.0f32; 4096 * 2];
        m_ctr.mix_interleaved(&mut buf_ctr, 2);
        let mix_last = buf_ctr[buf_ctr.len() - 2];
        let ratio = mix_last / raw_last;
        assert!(
            (ratio - 1.0).abs() < 0.02,
            "A3-O4-2: center-panned engine must pass at unity (no 0.62 attenuation): mix={mix_last:.5}, raw={raw_last:.5}, ratio={ratio:.4}"
        );

        // 2. `A3-O4-4` / `A3-R4-BLK-1`: `refl_rpm_ramp == 1.0` in unpaused Replay (`in_replay=true`,
        //    `music_mode=MusicMode::Off`) vs `0.5 + 0.5*(100/4500) = 0.5111` in live driving at
        //    `engine_rpm = 100.0` (exact `1.9565x` reflection delta ratio).
        let measure_refl_delta = |in_replay: bool| -> f32 {
            let run_once = |wall_refl: f32| -> f32 {
                let mut m = MixerState::new(
                    48_000.0,
                    EngineSynth::from_dc_pcm_for_test(0.05),
                    [None, None, None],
                    [None, None, None],
                );
                m.smooth_vehicle_gate = 1.0;
                m.smooth_master_vol = 1.0;
                m.params = AudioVehicleParams {
                    engine_rpm: 100.0,
                    engine_min_rpm: 100.0,
                    engine_running: true,
                    interior_view: true,
                    in_replay,
                    music_mode: MusicMode::Off,
                    wall_reflection_l: wall_refl,
                    wall_reflection_r: wall_refl,
                    refl_dist_l_m: 1.0,
                    refl_dist_r_m: 1.0,
                    master_volume: 1.0,
                    wind_ambient: 0.0,
                    ..AudioVehicleParams::default()
                };
                let mut buf = vec![0.0f32; 16_384 * 2];
                m.mix_interleaved(&mut buf, 2);
                buf[buf.len() - 2]
            };
            (run_once(1.0) - run_once(0.0)).abs()
        };
        let refl_live = measure_refl_delta(false);
        let refl_replay = measure_refl_delta(true);
        let expected_ramp_ratio = 1.0 / (0.5 + 0.5 * (100.0 / 4500.0));
        assert!(
            refl_live > 1e-3 && ((refl_replay / refl_live) - expected_ramp_ratio).abs() < 0.08,
            "A3-R4-BLK-1/A3-O4-4: unpaused Replay (MusicMode::Off) must bypass refl_rpm_ramp (1.0 vs 0.5111 -> {expected_ramp_ratio:.3}x): replay={refl_replay:.5}, live={refl_live:.5}, ratio={:.3}",
            refl_replay / refl_live.max(1e-9)
        );

        // 3. `A3-O4-6` & `A3-O4-7`: exact unity pitch (`1.0`) and exact voice gains (`amp.offtrack * brush_atten`
        //    and `atten * amp.bird`), plus birds firing when `in_replay=true && music_mode=MusicMode::Off`.
        let tone = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5; 4800],
        });
        let mut cfg = rbr_formats::ini::AudioIniConfig::default();
        cfg.amp.offtrack = 0.8;
        cfg.amp.bird = 0.9;
        let mut m_v = MixerState::new(
            48_000.0,
            EngineSynth::load_for_car(std::path::Path::new(""), "test"),
            [None, None, None],
            [None, None, None],
        )
        .with_ambient_clips(AmbientAudioClips {
            offroad_brush: vec![Arc::clone(&tone)],
            birds: vec![Arc::clone(&tone)],
            ..AmbientAudioClips::default()
        })
        .with_audio_ini(&cfg, None);
        // 3a. Off-road brush at dist = 15 m exterior (10..20 m -> brush_atten = 0.5 -> gain = 0.8 * 0.5 = 0.4).
        m_v.params = AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            all_wheels_offroad: true,
            speed_mps: 10.0,
            camera_distance_m: 15.0,
            interior_view: false,
            wind_ambient: 0.0,
            ..AudioVehicleParams::default()
        };
        let mut scratch = vec![0.0f32; 64 * 2];
        m_v.mix_interleaved(&mut scratch, 2);
        let brush_v = m_v
            .offroad_brush_voices
            .iter()
            .flatten()
            .next()
            .expect("A3-O4-6: offroad_brush voice must spawn immediately");
        assert_eq!(brush_v.pitch, 1.0, "A3-O4-6: offroad_brush pitch must be exact unity 1.0");
        assert!(
            (brush_v.gain - 0.4).abs() < 1e-6,
            "A3-O4-6: offroad_brush gain must be exact amp.offtrack * brush_atten (0.4), got {}",
            brush_v.gain
        );
        // 3b. Replay forest bird at dist = 80 m (`atten = 0.8 -> gain = 0.8 * 0.9 = 0.72`) with `MusicMode::Off`
        //     AND `force_in_car_sound = true` (`OSND_INCAR` MUST be ignored when `in_replay=true`,
        //     even when `music_mode == MusicMode::Off`!).
        m_v.mixer_gains.force_in_car_sound = true;
        m_v.bird_countdown = 1;
        m_v.params = AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            in_replay: true,
            music_mode: MusicMode::Off,
            camera_distance_m: 80.0,
            interior_view: false,
            wind_ambient: 0.0,
            ..AudioVehicleParams::default()
        };
        m_v.mix_interleaved(&mut scratch, 2);
        let bird_v = m_v
            .bird_voices
            .iter()
            .flatten()
            .next()
            .expect("A3-R4-BLK-1/A3-O4-7: bird voice must spawn under unpaused Replay (in_replay=true, MusicMode::Off) even with OSND_INCAR=true");
        assert_eq!(bird_v.pitch, 1.0, "A3-O4-7: bird pitch must be exact unity 1.0");
        // `A3a-O3-5` (`RBR!0x004ab1fd..0x004ab2b9`): bird spawns in `[5.0, 23.09] m` with `5..30 m`
        // DirectSound3D rolloff applied on top of `atten * amp.bird` (`0.72`).
        let min_rolloff = DistanceEnvelope::new(5.0, 30.0, 0.0).eval(23.1, false);
        assert!(
            bird_v.gain >= 0.72 * min_rolloff && bird_v.gain < 0.72,
            "A3a-O3-5: bird gain must apply 5..30 m 3D rolloff to 0.72 (got {})",
            bird_v.gain
        );

        // `NGP.dll!0x100b3849..0x100b388a`: `sanitize_params` preserves reverse negative wheel
        // speeds via `.abs()` instead of clamping negative speeds to `0.0`.
        let sp = sanitize_params(AudioVehicleParams {
            wheel_speed_kmh: -24.5,
            wheel_speeds_kmh: [-12.0, -18.5, -24.0, -30.5],
            ..AudioVehicleParams::default()
        });
        assert!((sp.wheel_speed_kmh - 24.5).abs() < 1e-5);
        assert_eq!(sp.wheel_speeds_kmh, [12.0, 18.5, 24.0, 30.5]);
    }

    #[test]
    fn full_game_outer_r2_a3a_1_2_3_osnd_incar_door_bleed_and_non_ctiresnd_lp_bypass() {
        let mk_mixer = || {
            MixerState::new(
                48_000.0,
                EngineSynth::load_for_car(std::path::Path::new(""), "test"),
                [None, None, None],
                [None, None, None],
            )
        };
        // A3a-O2-1: `try_play_impact_reaction` honors `force_in_car_sound && !in_replay` even when
        // camera `interior_view == false`, and rejects during Replay (`in_replay == true`).
        let mut m = mk_mixer();
        let ugh = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5; 256],
        });
        m.params.interior_view = false;
        m.params.in_replay = false;
        m.mixer_gains.force_in_car_sound = true;
        assert!(m.try_play_impact_reaction(Arc::clone(&ugh), 0.8).is_ok());
        assert!(
            m.impact_reaction_voice.is_some(),
            "A3a-O2-1: OSND_INCAR during live exterior driving must allow ImpactReaction"
        );
        m.impact_reaction_voice = None;
        m.params.in_replay = true;
        assert!(m.try_play_impact_reaction(Arc::clone(&ugh), 0.8).is_ok());
        assert!(
            m.impact_reaction_voice.is_none(),
            "A3a-O2-1: OSND_INCAR must NOT force ImpactReaction during Replay"
        );

        // A3a-O2-2: Open-door bleed below 4500 RPM is NOT attenuated by `refl_rpm_ramp`
        // (`RBR!0x004b13a1..0x004b14dc`), so live vs replay open-door L/R delta at 1000 RPM is equal!
        let measure_door_delta = |in_replay: bool| -> f32 {
            let mut m_closed = mk_mixer();
            let mut m_open = mk_mixer();
            let base = AudioVehicleParams {
                engine_rpm: 1000.0,
                engine_running: true,
                interior_view: true,
                in_replay,
                music_mode: MusicMode::Off,
                wind_ambient: 0.0,
                wall_reflection_l: 0.0,
                wall_reflection_r: 0.0,
                ..AudioVehicleParams::default()
            };
            m_closed.params = base;
            m_open.params = AudioVehicleParams {
                door_detached_l: true,
                ..base
            };
            let mut b0 = vec![0.0f32; 4096 * 2];
            let mut b1 = vec![0.0f32; 4096 * 2];
            m_closed.mix_interleaved(&mut b0, 2);
            m_open.mix_interleaved(&mut b1, 2);
            let mut diff_sq = 0.0f64;
            for i in (2048..4096).map(|f| f * 2) {
                let d = f64::from(b1[i] - b0[i]);
                diff_sq += d * d;
            }
            (diff_sq / 2048.0).sqrt() as f32
        };
        let door_live = measure_door_delta(false);
        let door_replay = measure_door_delta(true);
        assert!(
            door_live > 1e-4 && (door_live / door_replay.max(1e-9) - 1.0).abs() < 0.05,
            "A3a-O2-2: open-door bleed at 1000 RPM must match replay unramped (live={door_live:.5}, replay={door_replay:.5})"
        );

        // A3a-O2-3: `offroad_brush_voices` and `exhaust_seq_voice` bypass the 1000 Hz `interior_lp`
        // (preserving 6 kHz HF energy inside cabin), whereas `gravel_voices` (`CTireSnd`) remain LP-filtered!
        let sr = 48_000.0f32;
        let tone_6k: Vec<f32> = (0..2048)
            .map(|i| (std::f32::consts::TAU * 6_000.0 * i as f32 / sr).sin())
            .collect();
        let clip_6k = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: tone_6k,
        });
        let measure_interior_rms = |is_brush: bool| -> f32 {
            let mut mx = mk_mixer();
            mx.params.interior_view = true;
            mx.params.engine_running = false;
            mx.params.wind_ambient = 0.0;
            mx.mixer_gains.effects = 1.0;
            mx.mixer_gains.tyres = 1.0;
            if is_brush {
                mx.offroad_brush_clips = vec![Arc::clone(&clip_6k)];
                mx.offroad_brush_voices[0] = Some(GravelPingVoice {
                    clip_idx: 0,
                    phase: 0.0,
                    gain: 0.5,
                    pitch: 1.0,
                    pan: 0.0,
                });
            } else {
                mx.gravel_pings = vec![Arc::clone(&clip_6k)];
                mx.gravel_voices[0] = Some(GravelPingVoice {
                    clip_idx: 0,
                    phase: 0.0,
                    gain: 0.5,
                    pitch: 1.0,
                    pan: 0.0,
                });
            }
            let mut buf = vec![0.0f32; 1024 * 2];
            mx.mix_interleaved(&mut buf, 2);
            let e: f32 = buf[512..].iter().map(|s| s * s).sum();
            (e / (buf.len() - 512) as f32).sqrt()
        };
        let rms_brush = measure_interior_rms(true);
        let rms_gravel = measure_interior_rms(false);
        assert!(
            rms_brush > rms_gravel * 3.0,
            "A3a-O2-3: COffroad brush 6 kHz must bypass 1000 Hz interior LP (brush={rms_brush:.4}, gravel={rms_gravel:.4})"
        );
    }

    #[test]
    fn full_game_outer_r3_a3a_3_to_9_mixer_and_engine_parity() {
        let dc_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.8; 4096],
        });
        let measure_rms = |buf: &[f32]| -> f32 {
            let half = buf.len() / 2;
            let e: f32 = buf[half..].iter().map(|s| s * s).sum();
            (e / (buf.len() - half) as f32).sqrt()
        };

        // A3a-O3-3 + R1-A3a-2 (`RBR!0x004d7678`): broken driveshaft clicks obey `1..10 m` 3D rolloff
        // end-to-end through `MixerState::mix_interleaved` (audible at 2 m, strictly silent at 15 m).
        let env = IngameDistanceEnvelopes::default();
        assert_eq!(env.driveshaft_broken.min_distance, 1.0);
        assert_eq!(env.driveshaft_broken.max_distance, 10.0);
        let measure_driveshaft = |cam_dist_m: f32| -> f32 {
            let mut mx = MixerState::new(
                48_000.0,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            );
            mx.prepare(48_000.0);
            mx.driveshaft_clips = vec![Arc::clone(&dc_clip)];
            mx.amp_sounds.driveshaft_broken = 1.0;
            mx.car_extras.wheel_broken_omega = [200.0, 0.0, 0.0, 0.0];
            mx.params = AudioVehicleParams {
                engine_running: false,
                interior_view: false,
                camera_distance_m: cam_dist_m,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 4096 * 2];
            mx.mix_interleaved(&mut buf, 2);
            measure_rms(&buf)
        };
        let ds_near = measure_driveshaft(2.0);
        let ds_far = measure_driveshaft(15.0);
        assert!(
            ds_near > 0.05 && ds_far == 0.0,
            "A3a-O3-3 / R1-A3a-2: broken driveshaft in mix_interleaved must be audible at 2 m ({ds_near:.4}) and 0.0 at 15 m ({ds_far:.4})"
        );

        // A3a-O3-6 + R1-A3a-2 (`RBR!0x004b2ca2..0x004b2cb5`): `DistanceBus::Birdstrike` one-shots obey
        // `3..5 m` 3D rolloff end-to-end through `MixerState::mix_interleaved` (audible at 3 m, 0 at 6 m).
        assert_eq!(env.birdstrike.min_distance, 3.0);
        assert_eq!(env.birdstrike.max_distance, 5.0);
        let measure_birdstrike = |cam_dist_m: f32| -> f32 {
            let mut mx = MixerState::new(
                48_000.0,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            );
            mx.prepare(48_000.0);
            mx.params = AudioVehicleParams {
                engine_running: false,
                interior_view: false,
                camera_distance_m: cam_dist_m,
                ..AudioVehicleParams::default()
            };
            let _ = mx.try_play_one_shot_full(
                Arc::clone(&dc_clip),
                0.8,
                1.0,
                0.0,
                VoiceBus::Stage,
                false,
                DistanceBus::Birdstrike,
            );
            let mut buf = vec![0.0f32; 2048 * 2];
            mx.mix_interleaved(&mut buf, 2);
            measure_rms(&buf)
        };
        let bs_near = measure_birdstrike(3.0);
        let bs_far = measure_birdstrike(6.0);
        assert!(
            bs_near > 0.05 && bs_far == 0.0,
            "A3a-O3-6 / R1-A3a-2: Birdstrike one-shot in mix_interleaved must be audible at 3 m ({bs_near:.4}) and 0.0 at 6 m ({bs_far:.4})"
        );

        // A3a-O3-4 (`RBR!0x004d3040..0x004d3209`): `trans.wav` plays strictly inside cabin.
        let mut eng_int = EngineSynth::from_dc_pcm_for_test(0.0);
        eng_int.attach_trans_loop_for_test((*dc_clip).clone());
        let mut eng_ext = EngineSynth::from_dc_pcm_for_test(0.0);
        eng_ext.attach_trans_loop_for_test((*dc_clip).clone());
        let p_trans = AudioVehicleParams {
            engine_rpm: 3000.0,
            engine_running: true,
            throttle: 0.7,
            speed_mps: 30.0,
            gear_idx: 3,
            interior_view: true,
            ..AudioVehicleParams::default()
        };
        let mut s_int = 0.0f32;
        let mut s_ext = 0.0f32;
        for _ in 0..256 {
            let (l, _, _) = eng_int.next_stereo_sample_attenuated(
                &p_trans, 48_000.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
            );
            s_int = s_int.max(l.abs());
            let (le, _, _) = eng_ext.next_stereo_sample_attenuated(
                &AudioVehicleParams {
                    interior_view: false,
                    ..p_trans
                },
                48_000.0,
                1.0,
                1.0,
                1.0,
                1.0,
                0.0,
                0.0,
                1.0,
                1.0,
            );
            s_ext = s_ext.max(le.abs());
        }
        assert!(
            s_int > 0.01 && s_ext == 0.0,
            "A3a-O3-4: trans_loop must be audible in interior ({s_int}) and strictly 0.0 in exterior ({s_ext})"
        );

        // A3a-O3-7 (`RBR!0x004ab070..0x004ab13a`): 4-way live/replay interior/exterior wind matrix.
        let measure_wind = |interior_view: bool, in_replay: bool, speed_mps: f32, wind_ambient: f32| -> f32 {
            let mut mx = MixerState::new(
                48_000.0,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                wind: Some(Arc::clone(&dc_clip)),
                crowd: Some(Arc::clone(&dc_clip)),
                ..AmbientAudioClips::default()
            });
            mx.prepare(48_000.0);
            mx.params = AudioVehicleParams {
                engine_running: false,
                speed_mps,
                wind_ambient,
                crowd_level: 1.0, // A3a-O3-9: crowd must remain 0.0 regardless!
                interior_view,
                in_replay,
                camera_distance_m: 120.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 4096 * 2];
            mx.mix_interleaved(&mut buf, 2);
            measure_rms(&buf)
        };
        assert_eq!(
            measure_wind(false, false, 40.0, 1.0),
            0.0,
            "A3a-O3-7/9: live exterior wind AND crowd must both be silent"
        );
        assert_eq!(
            measure_wind(true, false, 0.0, 1.0),
            0.0,
            "R1-A3a-1: stationary live interior wind (speed == 0.0) must stop (0.0)"
        );
        assert_eq!(
            measure_wind(true, false, 20.0, 1.0),
            0.0,
            "R1-A3a-4: live interior wind must be silent (CAmbientSounds::Update gated on game_mode == 8 Replay)"
        );
        assert!(
            measure_wind(false, true, 0.0, 1.0) > 0.05,
            "A3a-O3-7: replay exterior wind must play weather wind_ambient"
        );
        assert_eq!(
            measure_wind(true, true, 40.0, 1.0),
            0.0,
            "A3a-O3-7: replay interior wind must be silent"
        );

        // A3a-O3-8 (`RBR!0x004b12eb..0x004b1509`): trackside wall reflection & detached-door bleed
        // tap MixScale PCM BEFORE `AMP::Engine`, so setting `amp.engine = 0.0` leaves them active!
        let mut mx = MixerState::new(
            48_000.0,
            EngineSynth::from_dc_pcm_for_test(0.5),
            [None, None, None],
            [None, None, None],
        );
        mx.prepare(48_000.0);
        mx.amp_sounds.engine = 0.0;
        mx.amp_sounds.environmental_reflections = 1.0;
        mx.params = AudioVehicleParams {
            engine_rpm: 4000.0,
            engine_running: true,
            throttle: 0.5,
            interior_view: true,
            wall_reflection_l: 1.0,
            door_detached_l: true,
            ..AudioVehicleParams::default()
        };
        let mut buf = vec![0.0f32; 4096 * 2];
        mx.mix_interleaved(&mut buf, 2);
        assert!(
            measure_rms(&buf) > 0.02,
            "A3a-O3-8: reflections & open-door bleed must remain audible when AMP::Engine == 0.0"
        );
    }

    #[test]
    fn full_game_outer_r4_a3a_1_through_8_invariants() {
        let sr = 48_000.0f32;
        let measure_rms = |buf: &[f32]| -> f32 {
            let sum_sq: f32 = buf.iter().map(|s| s * s).sum();
            (sum_sq / buf.len().max(1) as f32).sqrt()
        };
        let dc_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![1.0f32; 2048],
        });
        let sine_6k = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: (0..4096)
                .map(|i| ((i as f32 / sr) * 6000.0 * std::f32::consts::TAU).sin())
                .collect(),
        });
        let ramp_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: (0..4096).map(|i| (i as f32) / 4096.0).collect(),
        });

        // A3a-O4-1 (`NGP!0x10185280..0x101852dd`): 93-ID NGP 7.5 on-road table!
        for onroad_id in [33, 34, 35, 73, 89, 90, 91, 92, 93, 94, 116, 161, 162, 163, 254] {
            assert!(
                !crate::is_offroad_material_id(onroad_id, SurfaceType::Gravel),
                "A3a-O4-1: NGP 7.5 material ID {onroad_id} must be ON-ROAD"
            );
        }
        for offroad_id in [72, 156] {
            assert!(
                crate::is_offroad_material_id(offroad_id, SurfaceType::Tarmac),
                "A3a-O4-1: material ID {offroad_id} is OFF-ROAD under NGP 7.5"
            );
        }

        // A3a-O4-2 (`RBR!0x004d4870` & `0x004d6453..0x004d6486`):
        // (a) Cabin 1000 Hz LP applies to rolling tyre ONLY — tyre skid bypasses cabin LP!
        let measure_tyre_6k = |interior: bool, skidding: bool| -> f32 {
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [Some(Arc::clone(&sine_6k)), None, None],
                [Some(Arc::clone(&sine_6k)), None, None],
            );
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                speed_mps: 30.0,
                surface_class: SurfaceAudioClass::Tarmac,
                interior_view: interior,
                has_per_wheel_state: true,
                wheel_speeds_kmh: [108.0; 4],
                wheel_grounded: [true; 4],
                wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
                wheel_slips: [if skidding { 2.5 } else { 0.2 }; 4],
                wheel_normal_loads_n: [4000.0; 4],
                wheel_slip_vels_mps: [if skidding { 20.0 } else { 0.5 }; 4],
                wind_ambient: 0.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 4096 * 2];
            mx.mix_interleaved(&mut buf, 2);
            measure_rms(&buf[2048..])
        };
        let roll_ext = measure_tyre_6k(false, false);
        let roll_int = measure_tyre_6k(true, false);
        let skid_ext = measure_tyre_6k(false, true);
        let skid_int = measure_tyre_6k(true, true);
        assert!(
            roll_int < roll_ext * 0.45,
            "A3a-O4-2: rolling 6 kHz tyre must be attenuated by 1 kHz cabin LP (ext={roll_ext:.4}, int={roll_int:.4})"
        );
        assert!(
            skid_int > skid_ext * 0.90,
            "A3a-O4-2: skidding 6 kHz tyre must BYPASS 1 kHz cabin LP (ext={skid_ext:.4}, int={skid_int:.4})"
        );
        // (b) Retail `0x735c80[sid].d3 / 65536.0` tyre pitch lookup (`R1-A3a-6`: ID 116 freezes at 0.0):
        assert!((retail_surface_tyre_pitch_factor(17) - 1.25).abs() < 1e-6);
        assert!((retail_surface_tyre_pitch_factor(97) - 0.50).abs() < 1e-6);
        assert!((retail_surface_tyre_pitch_factor(113) - 0.125).abs() < 1e-6);
        assert_eq!(
            retail_surface_tyre_pitch_factor(116),
            0.0,
            "R1-A3a-6: surface_id 116 (d3 == 0) must return 0.0, not 1.0"
        );
        {
            let mut v116 = LoopingVoice::new(Arc::clone(&ramp_clip)).expect("ramp_clip voice");
            let ph0 = v116.phase;
            let s0 = v116.next_sample(sr, retail_surface_tyre_pitch_factor(116));
            assert_eq!(s0, 0.0, "R1-A3a-6: pitch == 0.0 must output 0.0");
            assert_eq!(
                v116.phase, ph0,
                "R1-A3a-6: pitch == 0.0 must freeze resampler phase instead of clamping to 0.01"
            );
        }

        // A3a-O4-3 (`RBR!0x004d6750..0x004d685f`): CAR::RUMBLE treats Snow == Gravel identically,
        // saturates speed_term at 10 m/s, scales with bump_vel & Fz, and ignores Doppler on pitch!
        let measure_rumble = |surf: SurfaceAudioClass, sid: u8, spd: f32, bump: f32, fz: f32| -> f32 {
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                rumble: Some(Arc::clone(&dc_clip)),
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                speed_mps: spd,
                surface_class: surf,
                interior_view: true,
                has_per_wheel_state: true,
                wheel_speeds_kmh: [spd * 3.6; 4],
                wheel_grounded: [true; 4],
                wheel_surfaces: [surf; 4],
                wheel_surface_ids: [sid; 4],
                wheel_normal_loads_n: [fz; 4],
                wheel_bump_vel_mps: [bump; 4],
                wind_ambient: 0.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 8192 * 2];
            mx.mix_interleaved(&mut buf, 2);
            measure_rms(&buf[4096..])
        };
        let r_gravel = measure_rumble(SurfaceAudioClass::Gravel, 1, 10.0, 0.0, 3200.0);
        let r_snow = measure_rumble(SurfaceAudioClass::Snow, 101, 10.0, 0.0, 3200.0);
        let r_tarmac = measure_rumble(SurfaceAudioClass::Tarmac, 65, 10.0, 0.0, 3200.0);
        assert!(
            (r_gravel - r_snow).abs() < 1e-4 && r_gravel > 0.1 && r_tarmac < 1e-6,
            "A3a-O4-3: Snow ({r_snow:.4}) and Gravel ({r_gravel:.4}) rumble must match identically, Tarmac ({r_tarmac:.4}) silent"
        );
        let r_bump_lo = measure_rumble(SurfaceAudioClass::Gravel, 1, 4.0, 0.0, 0.0);
        let r_bump_hi = measure_rumble(SurfaceAudioClass::Gravel, 1, 4.0, 1.5, 0.0);
        assert!(
            r_bump_hi > r_bump_lo * 1.8,
            "A3a-O4-3: wheel bump_vel must increase CAR::RUMBLE gain (lo={r_bump_lo:.4}, hi={r_bump_hi:.4})"
        );

        // A3a-O4-4 (`RBR!0x004aaf50..0x004ab42e`):
        // (a) Replay ambient ducking applies even when `tv_cam_active == true`, skipped ONLY on `is_rally_school == true`.
        let measure_replay_wind_duck = |tv_cam: bool, rally_school: bool| -> f32 {
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                wind: Some(Arc::clone(&dc_clip)),
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                in_replay: true,
                interior_view: false,
                tv_cam_active: tv_cam,
                is_rally_school: rally_school,
                camera_distance_m: 10.0, // 10 m -> 0.10 duck unless Rally School!
                wind_ambient: 1.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 8192 * 2];
            mx.mix_interleaved(&mut buf, 2);
            measure_rms(&buf[6144..])
        };
        let w_tv_ducked = measure_replay_wind_duck(true, false);
        let w_school_full = measure_replay_wind_duck(true, true);
        assert!(
            w_tv_ducked < w_school_full * 0.25,
            "A3a-O4-4: Replay TV cam at 10 m must duck ambient wind ({w_tv_ducked:.4}), skipped only in Rally School ({w_school_full:.4})"
        );
        // (b) `R1-A3a-4`: `wind.wav` is strictly silent during Live Driving (`!in_replay`);
        //     Replay exterior uses `wind_ambient` enum `* 0.25` (speed-independent).
        let measure_wind_phase_advance = |in_replay: bool, interior: bool, spd: f32, wind_amb: f32| -> f64 {
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                wind: Some(Arc::clone(&ramp_clip)),
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                in_replay,
                interior_view: interior,
                speed_mps: spd,
                camera_distance_m: 120.0,
                wind_ambient: wind_amb,
                ..AudioVehicleParams::default()
            };
            let mut warm = vec![0.0f32; 512 * 2];
            mx.mix_interleaved(&mut warm, 2);
            let ph0 = mx.ambient_wind.as_ref().unwrap().phase;
            let mut step = vec![0.0f32; 200 * 2];
            mx.mix_interleaved(&mut step, 2);
            mx.ambient_wind.as_ref().unwrap().phase - ph0
        };
        let adv_live_int = measure_wind_phase_advance(false, true, 40.0, 1.0);
        assert_eq!(
            adv_live_int, 0.0,
            "R1-A3a-4: live interior wind must NOT advance or play (game_mode != 8 Replay), got {adv_live_int:.3}"
        );
        let adv_rep_0 = measure_wind_phase_advance(true, false, 0.0, 1.0);
        let adv_rep_50 = measure_wind_phase_advance(true, false, 50.0, 1.0);
        assert!(
            (adv_rep_0 - 200.0).abs() < 1e-3 && (adv_rep_50 - 200.0).abs() < 1e-3,
            "A3a-O4-4: replay exterior wind pitch must be independent of car speed (got {adv_rep_0:.3} vs {adv_rep_50:.3})"
        );

        // A3a-O4-5 (`RBR!0x004d73d4..0x004d742e`): gravel ping pitch uses `0x735c80[sid].d0 ± 0.1`!
        assert!((retail_surface_gravel_base_pitch(1) - 0.60).abs() < 1e-6);
        assert!((retail_surface_gravel_base_pitch(5) - 0.40).abs() < 1e-6);
        assert!((retail_surface_gravel_base_pitch(24) - 0.25).abs() < 1e-6);
        {
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                gravel_pings: vec![Arc::clone(&dc_clip)],
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.gravel_ping_countdown = 1;
            mx.params = AudioVehicleParams {
                engine_running: false,
                speed_mps: 20.0,
                gravel_debris_rate: 1.0,
                wheel_surface_ids: [5; 4], // d0 = 0.40 -> pitch in [0.30, 0.48]
                wheel_surfaces: [SurfaceAudioClass::Gravel; 4],
                has_per_wheel_state: true,
                wind_ambient: 0.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 64 * 2];
            mx.mix_interleaved(&mut buf, 2);
            let p_spawned = mx
                .gravel_voices
                .iter()
                .flatten()
                .next()
                .expect("A3a-O4-5: gravel voice must spawn")
                .pitch;
            assert!(
                (0.299..=0.481).contains(&p_spawned),
                "A3a-O4-5: surface 5 (d0=0.40) gravel ping pitch must lie in [0.30, 0.48], got {p_spawned:.4}"
            );
        }

        // A3a-O4-6 + R1-A3a-2 + R1-A3a-3 (`RBR!0x004ae58e`, `0x004b0f20..0x004b103d`, `0x00517e51`):
        // (a) CDXTransmission: 2 independent channels with `< 0.001` mute; live & replay producers
        //     transmit `0.0` torque in Neutral (`gear_idx == 1`) / disengaged clutch!
        {
            let mut eng_ch1 = EngineSynth::from_dc_pcm_for_test(0.0);
            eng_ch1.attach_trans_loop_for_test((*dc_clip).clone());
            let mut eng_ch2 = eng_ch1.clone();
            let p_in_gear = AudioVehicleParams {
                engine_running: true,
                engine_rpm: 4000.0,
                gear_idx: 2, // 1st gear
                speed_mps: 0.0, // Standstill slipping clutch (transmitted torque > 0)
                interior_view: true,
                has_trans_telemetry: true,
                trans_omega_in_rad_s: 400.0,
                trans_omega_out_rad_s: 0.0,
                trans_teeth_1: 24,
                trans_teeth_2: 13,
                trans_torque_nm: 300.0, // norm_torque = 0.5
                ..AudioVehicleParams::default()
            };
            let (l_only_ch1, _, _) = eng_ch1.next_stereo_sample_attenuated(
                &p_in_gear, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.8, 0.0,
            );
            let (l_only_ch2, _, _) = eng_ch2.next_stereo_sample_attenuated(
                &p_in_gear, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.4,
            );
            assert!(
                (l_only_ch1 - 0.4).abs() < 1e-4 && (l_only_ch2 - 0.2).abs() < 1e-4,
                "A3a-O4-6: in-gear trans must stay audible with independent Ch1/Ch2 amps (got ch1={l_only_ch1:.5}, ch2={l_only_ch2:.5})"
            );
            // `< 0.001` gain threshold mutes to exact 0.0!
            let p_tiny = AudioVehicleParams { trans_torque_nm: 0.5, ..p_in_gear };
            let (l_muted, _, _) = eng_ch1.next_stereo_sample_attenuated(
                &p_tiny, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
            );
            assert_eq!(l_muted, 0.0, "A3a-O4-6: norm_torque * amp < 0.001 must mute to 0.0");
            // `R1-A3a-2`: Live & Replay producers emit `trans_torque_nm == 0.0` in Neutral / disengaged clutch!
            let mut ae = crate::AudioEngine::new(std::path::Path::new("/nonexistent_rbr"), "synthetic", true);
            let st_neutral = rbr_physics::vehicle::VehicleState {
                engine_rpm: 5000.0,
                gear_idx: 1,
                engine_torque_nm: 380.0,
                transmitted_clutch_torque_nm: 0.0,
                has_turbo: true,
                turbo_rpm: 62_070.0,
                turbo_spool: 0.44,
                intake_pressure_pa: 202_600.0,
                ..Default::default()
            };
            ae.update_vehicle_spatial(
                &st_neutral,
                &rbr_physics::CarInputs::default(),
                [SurfaceType::Tarmac; 4],
                true,
                0.0,
                0.0,
                0.0,
                [0.0; 4],
            );
            let p_live = ae.shared_params.load_with_gen().0;
            assert_eq!(
                p_live.trans_torque_nm, 0.0,
                "R1-A3a-2: live Neutral / disengaged clutch must publish trans_torque_nm == 0.0"
            );
            assert!(
                (p_live.turbo_load - 2.0).abs() < 1e-4,
                "R1-A3a-3: live turbo_load must equal intake_pressure_pa / 101300.0 (2.0), got {}",
                p_live.turbo_load
            );
            ae.update_replay_frame(&crate::ReplayAudioFrame {
                engine_rpm: 5000.0,
                throttle: 1.0,
                speed_mps: 20.0,
                gear_idx: 1, // Neutral!
                wheel_surface_ids: [17, 17, 97, 97],
                wheel_bump_vel_mps: [0.15; 4],
                ..Default::default()
            });
            let p_rep = ae.shared_params.load_with_gen().0;
            assert_eq!(
                p_rep.trans_torque_nm, 0.0,
                "R1-A3a-2: replay Neutral (gear_idx == 1) must publish trans_torque_nm == 0.0"
            );
            assert_eq!(
                p_rep.wheel_surface_ids,
                [17, 17, 97, 97],
                "R1-A3a-5: replay must forward wheel_surface_ids"
            );
            assert!(
                (p_rep.wheel_bump_vel_mps[0] - 0.15).abs() < 1e-5,
                "R1-A3a-5: replay must forward wheel_bump_vel_mps"
            );
        }
        // (b) CDXTurbo: exact `(turbo_omega / 13000) * (intake_pa / 101300)` (`> 1.0 -> 1.0`, `< 0.01 -> 0.0`)
        //     AND mixer multiplies BOTH `ENG_VOL` (`g_engine`) and `SFX_VOL` (`g_effects`) (`R1-A3a-3`)!
        {
            let mut eng_tb = EngineSynth::from_dc_pcm_for_test(0.0);
            eng_tb.attach_turbo_loop_for_test((*dc_clip).clone());
            let p_below = AudioVehicleParams {
                interior_view: true,
                has_turbo_telemetry: true,
                turbo_omega_rad_s: 120.0, // 120/13000 = 0.00923 < 0.01 -> 0.0!
                turbo_load: 1.0,
                ..AudioVehicleParams::default()
            };
            let (_, _, t_lo) = eng_tb.next_stereo_sample_attenuated(
                &p_below, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0,
            );
            assert_eq!(t_lo, 0.0, "A3a-O4-6: turbo raw gain < 0.01 must mute to 0.0");
            // `R1-A3a-3` + `A3a-O5-1`: Under 1 bar boost (`turbo_load = 2.0`), `6500/13000 * 2.0 = 1.0`,
            // yielding full `1.0 * cam_scale (1.0) = 1.0` (NOT clamped `turbo_load = 1.0 -> 0.5`)!
            let p_boost = AudioVehicleParams {
                turbo_omega_rad_s: 6500.0,
                turbo_load: 2.0,
                ..p_below
            };
            let (_, _, t_boost) = eng_tb.next_stereo_sample_attenuated(
                &p_boost, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0,
            );
            assert!(
                (t_boost - 1.0).abs() < 1e-4,
                "R1-A3a-3+A3a-O5-1: turbo_load=2.0 must multiply before [0,1] clamp -> 1.0, got {t_boost:.5}"
            );
            // `R1-A3a-3` / `R2-A3a-2`: Through `MixerState::mix_interleaved` (including `sanitize_params`),
            // `turbo_load = 2.0` must yield `2x` RMS vs `turbo_load = 1.0` at `turbo_omega = 2600`,
            // AND setting `ENG_VOL == 0.0` must mute `turbo.wav` (`g_engine * g_effects`)!
            let mut mx_tb = MixerState::new(
                sr,
                eng_tb,
                [None, None, None],
                [None, None, None],
            );
            mx_tb.prepare(sr);
            mx_tb.mixer_gains.engine = 1.0;
            mx_tb.mixer_gains.effects = 1.0;
            // Use `turbo_omega = 1300` (`raw = 0.10` at `load=1.0`, `0.20` at `load=2.0`) so both
            // outputs stay in the strictly linear region below the master soft-clipper knee.
            mx_tb.params = AudioVehicleParams {
                turbo_omega_rad_s: 1300.0,
                turbo_load: 1.0,
                ..p_boost
            };
            let mut buf_1x = vec![0.0f32; 1024 * 2];
            mx_tb.mix_interleaved(&mut buf_1x, 2);
            let rms_1x = measure_rms(&buf_1x);
            mx_tb.params = AudioVehicleParams {
                turbo_omega_rad_s: 1300.0,
                turbo_load: 2.0,
                ..p_boost
            };
            let mut buf_2x = vec![0.0f32; 1024 * 2];
            mx_tb.mix_interleaved(&mut buf_2x, 2);
            let rms_2x = measure_rms(&buf_2x);
            assert!(
                rms_1x > 0.05 && (rms_2x / rms_1x - 2.0).abs() < 0.05,
                "R2-A3a-2: MixerState::mix_interleaved must NOT clamp turbo_load=2.0 to 1.0 (rms_1x={rms_1x:.4}, rms_2x={rms_2x:.4})"
            );
            mx_tb.mixer_gains.engine = 0.0;
            mx_tb.mixer_gains.effects = 1.0;
            let mut buf_mute = vec![0.0f32; 1024 * 2];
            mx_tb.mix_interleaved(&mut buf_mute, 2);
            assert_eq!(
                measure_rms(&buf_mute),
                0.0,
                "R1-A3a-3: ENG_VOL == 0.0 must mute legacy turbo.wav"
            );
        }

        // A3a-O4-7 (`RBR!0x004b4760` / `0x004b4b20`): CMusic restarts at sample 0 on Frontend,
        // ServicePark, and same-index Replay re-entry!
        {
            let fe_clip = Arc::new(StereoAudioClip {
                sample_rate: 48_000,
                frames: (0..8192).map(|i| [i as f32 / 8192.0, i as f32 / 8192.0]).collect(),
            });
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                music_frontend_stereo: Some(Arc::clone(&fe_clip)),
                music_service_park: Some(Arc::clone(&ramp_clip)),
                music_replay_tracks: vec![Arc::clone(&fe_clip)],
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            let mut buf = vec![0.0f32; 2048 * 2];
            mx.params.music_mode = MusicMode::Frontend;
            mx.mix_interleaved(&mut buf, 2);
            assert!(
                mx.music_frontend.as_ref().unwrap().phase > 1000.0,
                "A3a-O4-7 precondition: Frontend music must advance past sample 1000"
            );
            mx.params.music_mode = MusicMode::Off;
            mx.mix_interleaved(&mut buf[..64], 2);
            mx.params.music_mode = MusicMode::Frontend;
            mx.mix_interleaved(&mut buf[..16], 2);
            assert!(
                mx.music_frontend.as_ref().unwrap().phase < 64.0,
                "A3a-O4-7: re-entering Frontend must restart music from sample 0 (phase={})",
                mx.music_frontend.as_ref().unwrap().phase
            );
            // ServicePark re-entry:
            mx.params.music_mode = MusicMode::ServicePark;
            mx.mix_interleaved(&mut buf, 2);
            assert!(mx.music_service_park.as_ref().unwrap().phase > 1000.0);
            mx.params.music_mode = MusicMode::Off;
            mx.mix_interleaved(&mut buf[..64], 2);
            mx.params.music_mode = MusicMode::ServicePark;
            mx.mix_interleaved(&mut buf[..16], 2);
            assert!(
                mx.music_service_park.as_ref().unwrap().phase < 64.0,
                "A3a-O4-7: re-entering ServicePark must restart music from sample 0 (phase={})",
                mx.music_service_park.as_ref().unwrap().phase
            );
            // Same-index Replay re-entry (single track index 0):
            mx.params.music_mode = MusicMode::Replay;
            mx.params.replay_track_idx = 0;
            mx.mix_interleaved(&mut buf, 2);
            assert!(mx.music_replay_tracks[0].phase > 1000.0);
            mx.params.music_mode = MusicMode::Frontend;
            mx.mix_interleaved(&mut buf[..64], 2);
            mx.params.music_mode = MusicMode::Replay;
            mx.params.replay_track_idx = 0;
            mx.mix_interleaved(&mut buf[..16], 2);
            assert!(
                mx.music_replay_tracks[0].phase < 64.0,
                "A3a-O4-7: re-entering Replay onto same track index 0 must restart from sample 0 (phase={})",
                mx.music_replay_tracks[0].phase
            );
        }

        // A3a-O4-8 + R1-A3a-7 (`RBR!0x004d69a0`): only `SkidWater` exists (no `normwater.wav`);
        // even when `Audio/Surfaces/Normal/normwater.wav` is present on disk, `load_ambient_clips`
        // MUST ignore it and `MixerState` water immersion emits strictly 0.0!
        {
            let tmp_root = std::env::temp_dir()
                .join(format!("rbr_a3a_o4_8_normwater_{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&tmp_root);
            let norm_dir = tmp_root.join("Audio/Surfaces/Normal");
            std::fs::create_dir_all(&norm_dir).unwrap();
            // Write a valid 16-bit mono 44.1 kHz PCM WAV filled with non-zero DC samples.
            let num_samples: u32 = 256;
            let data_bytes: u32 = num_samples * 2;
            let mut wav = Vec::with_capacity(44 + data_bytes as usize);
            wav.extend_from_slice(b"RIFF");
            wav.extend_from_slice(&(36 + data_bytes).to_le_bytes());
            wav.extend_from_slice(b"WAVEfmt ");
            wav.extend_from_slice(&16u32.to_le_bytes());
            wav.extend_from_slice(&1u16.to_le_bytes()); // PCM
            wav.extend_from_slice(&1u16.to_le_bytes()); // mono
            wav.extend_from_slice(&44_100u32.to_le_bytes());
            wav.extend_from_slice(&88_200u32.to_le_bytes());
            wav.extend_from_slice(&2u16.to_le_bytes());
            wav.extend_from_slice(&16u16.to_le_bytes());
            wav.extend_from_slice(b"data");
            wav.extend_from_slice(&data_bytes.to_le_bytes());
            for _ in 0..num_samples {
                wav.extend_from_slice(&16_000i16.to_le_bytes());
            }
            std::fs::write(norm_dir.join("normwater.wav"), &wav).unwrap();
            let (amb, _, _, _) = crate::load_ambient_clips(&tmp_root, None, None);
            let _ = std::fs::remove_dir_all(&tmp_root);

            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(amb);
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                speed_mps: 20.0,
                water_depth: 1.0,
                road_wetness: 1.0,
                wind_ambient: 0.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 1024 * 2];
            mx.mix_interleaved(&mut buf, 2);
            assert_eq!(
                measure_rms(&buf),
                0.0,
                "R1-A3a-7: normwater.wav on disk must NOT be loaded or played"
            );
        }
    }

    #[test]
    fn full_game_outer_r5_a3a_2_3_4_5_6_7_parity_invariants() {
        let sr = 48_000.0f32;
        let dc_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![1.0; 2048],
        });
        let ramp_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: (0..2048).map(|i| (i as f32) / 2048.0).collect(),
        });

        // `A3a-O5-3`: `!has_trans_telemetry` fallback must emit 0.0 in Neutral (`gear_idx == 1`).
        {
            let mut eng = EngineSynth::from_dc_pcm_for_test(0.0);
            eng.attach_trans_loop_for_test((*dc_clip).clone());
            let p_neut = AudioVehicleParams {
                engine_running: true,
                engine_rpm: 4000.0,
                throttle: 0.8,
                speed_mps: 20.0,
                gear_idx: 1,
                interior_view: true,
                has_trans_telemetry: false,
                ..AudioVehicleParams::default()
            };
            let (l_neut, _, _) = eng.next_stereo_sample_attenuated(
                &p_neut, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
            );
            assert_eq!(l_neut, 0.0, "A3a-O5-3: Neutral fallback trans must be silent");
        }

        // `A3a-O5-2` / `R1-A3a-4`: Neutral `trans_teeth_1 == 0` is preserved (NOT clamped to 1),
        // driving `EngineSynth` Ch1 at minimum `0.125` pitch (`raw_hz1 = 0 -> 1 -> 0.125`), and
        // Ch2 uses raw `wheel_avg_omega * FinalDrive.Pinion` (NOT `* 4.1` * `13`, so high speeds
        // do not prematurely saturate to `4.0`!).
        {
            let p_san = sanitize_params(AudioVehicleParams {
                trans_teeth_1: 0,
                trans_teeth_2: 9,
                ..AudioVehicleParams::default()
            });
            assert_eq!(p_san.trans_teeth_1, 0, "A3a-O5-2: trans_teeth_1=0 must survive sanitize_params");
            assert_eq!(default_retail_gear_pinion(1), 0);
            assert_eq!(default_retail_gear_pinion(2), 13);

            // Use a 1-cycle ramp clip so step-to-step phase advance directly reveals playback pitch ratio!
            // `R2-A3a-2`: Drive Ch1 at `trans_omega_in_rad_s = 4000.0 rad/s` (Ch2 stays at min `0.125`):
            // - With `trans_teeth_1 = 0`: Ch1 `0.125` + Ch2 `0.125` = `0.250` combined slope.
            // - With `trans_teeth_1 = 1` (pre-599a975 `.clamp(1, 256)` bug): Ch1 `4000/(2*pi)*0.00067476 = 0.430`
            //   + Ch2 `0.125` = `0.555` (~`2.22x` vs pre-fix `1.00x`), directly killing `.clamp(1, 256)`!
            let trans_clip = AudioClip {
                sample_rate: 48_000,
                samples: (0..1024).map(|i| i as f32 / 1024.0).collect(),
            };
            let mut synth_t0 = EngineSynth::from_dc_pcm_for_test(0.0);
            synth_t0.attach_trans_loop_for_test(trans_clip.clone());
            let mut synth_t1 = EngineSynth::from_dc_pcm_for_test(0.0);
            synth_t1.attach_trans_loop_for_test(trans_clip.clone());
            let p_base = AudioVehicleParams {
                engine_rpm: 6000.0,
                interior_view: true,
                has_trans_telemetry: true,
                trans_torque_nm: 300.0,
                trans_omega_in_rad_s: 4000.0,
                trans_omega_out_rad_s: 0.0, // Ch2 sits at min 0.125 pitch
                trans_teeth_1: 0,
                trans_teeth_2: 0,
                ..AudioVehicleParams::default()
            };
            let mut p_1 = p_base;
            p_1.trans_teeth_1 = 1;
            let mut prev0 = 0.0f32;
            let mut prev1 = 0.0f32;
            let mut sum_d0 = 0.0f32;
            let mut sum_d1 = 0.0f32;
            for i in 0..64 {
                let (s0, _, _) = synth_t0.next_stereo_sample_attenuated(
                    &p_base, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
                );
                let (s1, _, _) = synth_t1.next_stereo_sample_attenuated(
                    &p_1, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
                );
                if i > 4 {
                    sum_d0 += (s0 - prev0).abs();
                    sum_d1 += (s1 - prev1).abs();
                }
                prev0 = s0;
                prev1 = s1;
            }
            assert!(
                sum_d1 > sum_d0 * 1.8,
                "R2-A3a-2: trans_teeth_1=0 must step Ch1 at 0.125x pitch vs trans_teeth_1=1 at 0.430x (d0={sum_d0:.5}, d1={sum_d1:.5})"
            );
            // `R2-A3a-2` Ch2 (`!has_trans_telemetry` fallback in `engine_synth.rs`):
            // At `engine_rpm = 600, gear_idx = 2, throttle = 0.8` (isolating Ch2 while Ch1 sits at 0.125),
            // sweep `speed_mps = 100 -> 200 m/s`:
            // - Post-fix (`wheel_omega = speed/0.315`, `FinalDrive = 9`): Ch2 pitch `0.614 -> 1.227` (2x!).
            // - Pre-fix (`* 4.1` & `teeth = 13`): Ch2 pitch `3.633 -> 4.0` (clamped, only ~1.10x!).
            let mut synth_d_lo = EngineSynth::from_dc_pcm_for_test(0.0);
            synth_d_lo.attach_trans_loop_for_test(trans_clip.clone());
            let mut synth_d_hi = EngineSynth::from_dc_pcm_for_test(0.0);
            synth_d_hi.attach_trans_loop_for_test(trans_clip);
            let p_d_lo = AudioVehicleParams {
                engine_running: true,
                engine_rpm: 600.0, // >= engine_min_rpm=500 while keeping Ch1 pinned at 0.125
                throttle: 0.8,
                gear_idx: 2,
                speed_mps: 100.0,
                interior_view: true,
                has_trans_telemetry: false,
                ..AudioVehicleParams::default()
            };
            let p_d_hi = AudioVehicleParams {
                speed_mps: 200.0,
                ..p_d_lo
            };
            let mut d_lo = 0.0f32;
            let mut d_hi = 0.0f32;
            let (mut pl, mut ph) = (0.0f32, 0.0f32);
            for i in 0..64 {
                let (sl, _, _) = synth_d_lo.next_stereo_sample_attenuated(
                    &p_d_lo, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
                );
                let (sh, _, _) = synth_d_hi.next_stereo_sample_attenuated(
                    &p_d_hi, sr, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0,
                );
                if i > 4 {
                    d_lo += (sl - pl).abs();
                    d_hi += (sh - ph).abs();
                }
                pl = sl;
                ph = sh;
            }
            assert!(
                d_hi > d_lo * 1.55,
                "R2-A3a-2: !has_trans_telemetry Ch2 fallback pitch must double 100->200 m/s (not saturate at 4.0 via *4.1*13): lo={d_lo:.5}, hi={d_hi:.5}"
            );
        }

        let measure_rms = |s: &[f32]| -> f32 {
            if s.is_empty() {
                0.0
            } else {
                (s.iter().map(|&v| v * v).sum::<f32>() / s.len() as f32).sqrt()
            }
        };
        // `A3a-O5-4`: `compute_retail_tyre_sound_gain` uses `spd_t = min(1, sv/40)` &
        // `atten = min(1, v*0.05 + sv*0.10)`, and locked-wheel `CAR::RUMBLE` uses `hub_speed_mps`.
        {
            // At `v = 0, sv = 40`: `spd_t = 1.0, atten = 1.0, load_t = 0.0, slip_t = 0.0 -> gain = 0.5`.
            let (_, g_spin) = compute_retail_tyre_sound_gain(0.0, 0.5, 0.0, 40.0, false, 1.25, 1.25);
            assert!(
                (g_spin - 0.5).abs() < 1e-4,
                "A3a-O5-4: v=0, sv=40 must yield spd_t=1.0, atten=1.0 -> gain=0.5, got {g_spin:.5}"
            );
            // At `v = 10, sv = 0`: `atten = 0.5` (NOT `1.0`), `spd_t = 0.0` (NOT `0.25`), `load_t = 1.0 -> gain = 0.25`.
            let (_, g_roll) = compute_retail_tyre_sound_gain(5000.0, 0.5, 10.0, 0.0, false, 1.25, 1.25);
            assert!(
                (g_roll - 0.25).abs() < 1e-4,
                "A3a-O5-4: v=10, sv=0, fz=5000 must yield atten=0.5, spd_t=0.0 -> gain=0.25, got {g_roll:.5}"
            );
            // Locked wheel (`wheel_speeds_kmh = 0`) at `hub_speed_mps = 20`: `CAR::RUMBLE` stays full!
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                rumble: Some(Arc::clone(&dc_clip)),
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                interior_view: true,
                has_per_wheel_state: true,
                wheel_speeds_kmh: [0.0; 4], // locked wheels!
                has_wheel_hub_speeds: true,
                wheel_hub_speeds_mps: [20.0; 4],
                wheel_grounded: [true; 4],
                wheel_surfaces: [SurfaceAudioClass::Gravel; 4],
                wind_ambient: 0.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 4096 * 2];
            mx.mix_interleaved(&mut buf, 2);
            let r_locked = measure_rms(&buf[2048..]);
            assert!(
                r_locked > 0.10,
                "A3a-O5-4: locked-wheel CAR::RUMBLE at hub=20 m/s must remain audible, got rms={r_locked:.5}"
            );
        }

        // `A3a-O5-5`: Dual-surface `d4` crossfade on `sid = 101` (`87.5%` Gravel + `12.5%` Snow)
        // must emit both Gravel and Snow loops simultaneously!
        {
            let (m1, w1, m2, w2) = retail_surface_dual_blend(101, SurfaceAudioClass::Snow);
            assert_eq!(m1, SurfaceAudioClass::Snow.idx());
            assert_eq!(m2, SurfaceAudioClass::Gravel.idx());
            assert!((w1 - 0.125).abs() < 1e-6 && (w2 - 0.875).abs() < 1e-6);
            // Give ONLY Gravel a DC clip while on `sid = 101` (Snow primary): Gravel must still play at 87.5%!
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, Some(Arc::clone(&dc_clip)), None],
                [None, None, None],
            );
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                interior_view: false,
                has_per_wheel_state: true,
                speed_mps: 20.0,
                has_wheel_hub_speeds: true,
                wheel_hub_speeds_mps: [20.0; 4],
                wheel_grounded: [true; 4],
                wheel_surfaces: [SurfaceAudioClass::Snow; 4],
                wheel_surface_ids: [101; 4],
                wheel_normal_loads_n: [4000.0; 4],
                wind_ambient: 0.0,
                ..AudioVehicleParams::default()
            };
            let mut buf = vec![0.0f32; 4096 * 2];
            mx.mix_interleaved(&mut buf, 2);
            assert!(
                measure_rms(&buf[2048..]) > 0.02,
                "A3a-O5-5: sid=101 must crossfade 87.5% Gravel into wheel roll targets"
            );
        }

        // `A3a-O5-6` / `R1-A3a-3` / `R1-A3a-4`: Fractional steady RPM (`4000.6`) across repeated RT
        // blocks must NOT self-cancel, NGP `engine_min_rpm = 900.0` trigger at `750.0` must NOT
        // self-cancel (`R1-A3a-3`), and gradual `+8 RPM/block` acceleration (`< 25 RPM`) MUST cancel!
        {
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                exhaust_pops_new: vec![Arc::clone(&ramp_clip)],
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.params.engine_min_rpm = 900.0; // NGP 1200 RPM idle -> 0.75 * 1200 = 900
            mx.params.engine_rpm = 750.0;
            mx.trigger_exhaust_pop_sequence(0);
            assert!(mx.exhaust_seq_active);
            let mut blk = vec![0.0f32; 256 * 2];
            mx.mix_interleaved(&mut blk, 2);
            assert!(
                mx.exhaust_seq_active,
                "R1-A3a-3: triggering below engine_min_rpm=900 must clamp rpm_init to engine_min_rpm and not self-cancel"
            );

            mx.exhaust_seq_active = false;
            mx.params.engine_rpm = 4000.6;
            mx.trigger_exhaust_pop_sequence(0);
            assert!(mx.exhaust_seq_active);
            // Repeating fractional `4000.6` (`> 4000`) across multiple RT blocks keeps pop sequence alive
            // (`R1-A3a-4`: discriminates `exhaust_seq_last_raw_rpm` RT-repeat guard!).
            mx.mix_interleaved(&mut blk, 2);
            mx.mix_interleaved(&mut blk, 2);
            assert!(mx.exhaust_seq_active, "A3a-O5-6/R1-A3a-4: repeated fractional 4000.6 RPM must not cancel pop sequence");
            // Gradual +8 RPM rise must immediately cancel `exhaust_seq_active` (`RBR!0x004b086f`).
            mx.params.engine_rpm = 4008.6;
            mx.mix_interleaved(&mut blk, 2);
            assert!(
                !mx.exhaust_seq_active,
                "A3a-O5-6: gradual +8 RPM rise must immediately cancel active ExhaustPop sequence"
            );
        }

        // `A3a-O5-7`: Replay exterior `wind.wav` gain uses full `amp.wind * duck * sfx_vol`
        // (independent of `wind_ambient` strength and without `* 0.22` attenuation).
        {
            let measure_replay_wind = |wind_amb: f32| -> f32 {
                let mut mx = MixerState::new(
                    sr,
                    EngineSynth::from_dc_pcm_for_test(0.0),
                    [None, None, None],
                    [None, None, None],
                )
                .with_ambient_clips(AmbientAudioClips {
                    wind: Some(Arc::clone(&dc_clip)),
                    ..AmbientAudioClips::default()
                });
                mx.prepare(sr);
                mx.params = AudioVehicleParams {
                    engine_running: false,
                    in_replay: true,
                    interior_view: false,
                    camera_distance_m: 120.0,
                    wind_ambient: wind_amb,
                    ..AudioVehicleParams::default()
                };
                let mut buf = vec![0.0f32; 8192 * 2];
                mx.mix_interleaved(&mut buf, 2);
                measure_rms(&buf[6144..])
            };
            let w_low = measure_replay_wind(0.25);
            let w_hi = measure_replay_wind(1.0);
            assert!(
                w_low > 0.40 && (w_low - w_hi).abs() < 0.02,
                "A3a-O5-7: replay exterior wind gain must be full amp.wind regardless of wind_ambient (0.25->{w_low:.4}, 1.0->{w_hi:.4})"
            );
        }

        // `A3a-O6-2`: `reset_stage_state_with_gear` must preserve `prev_music_mode` so active
        // Replay/Frontend/ServicePark music does NOT rewind to sample 0 on paused replay seeks.
        {
            let mut ramp_music = Vec::with_capacity(4096);
            for i in 0..4096 {
                ramp_music.push((i as f32) / 4096.0);
            }
            let music_clip = Arc::new(AudioClip {
                sample_rate: 48_000,
                samples: ramp_music,
            });
            let mut mx = MixerState::new(
                sr,
                EngineSynth::from_dc_pcm_for_test(0.0),
                [None, None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                music_replay: Some(music_clip),
                ..AmbientAudioClips::default()
            });
            mx.prepare(sr);
            mx.params = AudioVehicleParams {
                engine_running: false,
                music_mode: MusicMode::Replay,
                master_volume: 1.0,
                ..AudioVehicleParams::default()
            };
            let mut b1 = vec![0.0f32; 1024 * 2];
            mx.mix_interleaved(&mut b1, 2);
            let before_reset_pos = mx.music_replay_tracks[0].phase;
            assert!(before_reset_pos > 500.0, "music must advance during replay");
            mx.reset_stage_state_with_gear(1);
            let mut b2 = vec![0.0f32; 64 * 2];
            mx.mix_interleaved(&mut b2, 2);
            assert!(
                mx.music_replay_tracks[0].phase > before_reset_pos,
                "A3a-O6-2: stage reset while MusicMode::Replay is active must not rewind music cursor (before={before_reset_pos}, after={})",
                mx.music_replay_tracks[0].phase
            );
        }
    }
}
