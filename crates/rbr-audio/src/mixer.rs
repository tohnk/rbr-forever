//! Lock-friendly real-time stereo PCM mixer combining engine `.eng`, surface normal/skid `.wav`
//! loops, sequential co-driver `.ogg` voice clips, and one-shot mechanical/countdown SFX.

use std::collections::VecDeque;
use std::sync::Arc;

use rbr_physics::SurfaceType;

use crate::decoder::AudioClip;
use crate::dsp::ProceduralRainSynth;
use crate::engine_synth::EngineSynth;

const MAX_ONE_SHOTS: usize = 24;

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

/// Continuous vehicle & environment telemetry parameters fed to the mixer each frame.
#[derive(Debug, Clone, Copy)]
pub struct AudioVehicleParams {
    pub engine_rpm: f32,
    pub throttle: f32,
    /// Foot brake pedal (`0.0..=1.0`, drives FMOD `event:/wheel` brake squeal).
    pub brake: f32,
    pub speed_mps: f32,
    /// Normalized turbocharger boost (`0.0..=1.0`, drives `event:/turbo` `boost`).
    pub boost_norm: f32,
    /// Average wheel linear speed (km/h, drives `event:/transmission` & `event:/wheel` `wheel_speed`).
    pub wheel_speed_kmh: f32,
    /// Active gear index (`0` = Reverse, `1` = Neutral, `2` = 1st, ...; drives shift `fluctuation`).
    pub gear_idx: i32,
    /// Listener distance from car origin (meters; drives 3D `Distance` parameter curves).
    pub camera_distance_m: f32,
    /// Listener angle relative to car forward axis (`0..=180` deg; drives `Event Cone Angle` mic blend).
    pub camera_cone_deg: f32,
    /// Aggregate tyre slip intensity `0.0..=1.0` across grounded wheels.
    pub tyre_slip: f32,
    /// Fraction of wheels currently grounded (`0.0..=1.0`).
    pub grounded_ratio: f32,
    /// Continuous chassis wall-scrape intensity (`0.0..=1.0`, drives `Impact/Addon/skrynkel.wav`).
    pub scrape_intensity: f32,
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
    /// Trackside TV camera Doppler pitch multiplier (`0.78..=1.28`, `1.0` = no shift).
    pub doppler_ratio: f32,
    pub surface_class: SurfaceAudioClass,
    pub interior_view: bool,
    /// Active menu/Service Park/replay music routing (`RBR!0x004b4760`).
    pub music_mode: MusicMode,
    /// Silences continuous vehicle & stage ambience while paused without blocking UI SFX or music.
    pub vehicle_paused: bool,
    pub master_volume: f32,
}

impl Default for AudioVehicleParams {
    fn default() -> Self {
        Self {
            engine_rpm: 1100.0,
            throttle: 0.0,
            brake: 0.0,
            speed_mps: 0.0,
            boost_norm: 0.0,
            wheel_speed_kmh: 0.0,
            gear_idx: 1,
            camera_distance_m: 4.5,
            camera_cone_deg: 165.0,
            tyre_slip: 0.0,
            grounded_ratio: 1.0,
            scrape_intensity: 0.0,
            water_depth: 0.0,
            road_wetness: 0.0,
            rain_intensity: 0.0,
            wind_ambient: 0.15,
            crowd_level: 0.0,
            gravel_debris_rate: 0.0,
            wall_reflection_l: 0.0,
            wall_reflection_r: 0.0,
            doppler_ratio: 1.0,
            surface_class: SurfaceAudioClass::Gravel,
            interior_view: false,
            music_mode: MusicMode::Off,
            vehicle_paused: false,
            master_volume: 0.85,
        }
    }
}

/// Optional ambient, music & spatial environment audio clips loaded from `audio.dat` / `Audio/`.
#[derive(Debug, Clone, Default)]
pub struct AmbientAudioClips {
    pub water_normal: Option<Arc<AudioClip>>,
    pub water_skid: Option<Arc<AudioClip>>,
    pub wall_scrape: Option<Arc<AudioClip>>,
    pub wind: Option<Arc<AudioClip>>,
    pub crowd: Option<Arc<AudioClip>>,
    pub gravel_pings: Vec<Arc<AudioClip>>,
    pub music_frontend: Option<Arc<AudioClip>>,
    pub music_service_park: Option<Arc<AudioClip>>,
}

/// Bucketed road audio material matching RBR's `Audio/Surfaces/{Normal,Skid}/*.wav`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceAudioClass {
    Tarmac = 0,
    Gravel = 1,
    Snow = 2,
}

impl SurfaceAudioClass {
    #[must_use]
    pub const fn from_surface_type(s: SurfaceType) -> Self {
        match s {
            SurfaceType::Tarmac => Self::Tarmac,
            SurfaceType::Snow => Self::Snow,
            _ => Self::Gravel,
        }
    }
}

#[derive(Debug, Clone)]
struct LoopingVoice {
    clip: Arc<AudioClip>,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
    phase: f64,
}

impl LoopingVoice {
    fn new(clip: Arc<AudioClip>) -> Self {
        let max_pos = clip.samples.len().saturating_sub(2) as f64;
        let fade = 128.0f64.min(max_pos * 0.2);
        let loop_start = fade;
        let loop_end = max_pos.max(loop_start + 1.0);
        Self {
            clip,
            loop_start,
            loop_end,
            fade_len: fade,
            phase: loop_start,
        }
    }

    #[inline]
    fn sample_linear(&self, pos: f64) -> f32 {
        let last = self.clip.samples.len() - 1;
        let clamped = pos.clamp(0.0, last as f64);
        let idx = clamped.floor() as usize;
        let next = (idx + 1).min(last);
        let frac = (clamped - idx as f64) as f32;
        self.clip.samples[idx] * (1.0 - frac) + self.clip.samples[next] * frac
    }

    fn next_sample(&mut self, pitch: f32, out_rate: f32) -> f32 {
        let len = self.clip.samples.len();
        if len < 4 {
            return 0.0;
        }
        let inc = f64::from(pitch.clamp(0.4, 2.2) * (self.clip.sample_rate as f32 / out_rate));
        let span = (self.loop_end - self.loop_start).max(1.0);
        self.phase += inc;
        if self.phase >= self.loop_end {
            self.phase = self.loop_start + (self.phase - self.loop_start).rem_euclid(span);
        }
        let mut s = self.sample_linear(self.phase);
        let dist_to_end = self.loop_end - self.phase;
        if self.fade_len >= 8.0 && dist_to_end < self.fade_len {
            let t = ((self.fade_len - dist_to_end) / self.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let lead_in = self.sample_linear(self.loop_start - dist_to_end);
            s = s * (1.0 - w) + lead_in * w;
        }
        s
    }
}

#[derive(Debug, Clone)]
struct OneShotVoice {
    clip: Arc<AudioClip>,
    phase: f64,
    gain: f32,
    pitch: f32,
    /// Stereo pan in `[-1.0, +1.0]` (`-1.0` = hard left, `0.0` = center, `+1.0` = hard right).
    pan: f32,
}

impl OneShotVoice {
    fn next_sample(&mut self, out_rate: f32) -> Option<(f32, f32)> {
        let len = self.clip.samples.len();
        if len == 0 {
            return None;
        }
        let idx = self.phase.floor() as usize;
        if idx >= len {
            return None;
        }
        let next = (idx + 1).min(len - 1);
        let frac = (self.phase - idx as f64) as f32;
        let s = (self.clip.samples[idx] * (1.0 - frac) + self.clip.samples[next] * frac) * self.gain;
        self.phase += f64::from(self.pitch * (self.clip.sample_rate as f32 / out_rate));
        let angle = (self.pan.clamp(-1.0, 1.0) * 0.5 + 0.5) * std::f32::consts::FRAC_PI_2;
        // Equal-power pan normalized so pan=0 gives (1.0, 1.0).
        let lg = angle.cos() * std::f32::consts::SQRT_2;
        let rg = angle.sin() * std::f32::consts::SQRT_2;
        Some((s * lg, s * rg))
    }
}

/// Real-time audio mixer state invoked inside the `cpal` callback (or offline test harness).
pub struct MixerState {
    pub sample_rate: f32,
    pub params: AudioVehicleParams,
    pub engine: EngineSynth,
    surface_normal: [Option<LoopingVoice>; 3],
    surface_skid: [Option<LoopingVoice>; 3],
    water_normal: Option<LoopingVoice>,
    water_skid: Option<LoopingVoice>,
    wall_scrape: Option<LoopingVoice>,
    ambient_wind: Option<LoopingVoice>,
    ambient_crowd: Option<LoopingVoice>,
    music_frontend: Option<LoopingVoice>,
    music_service_park: Option<LoopingVoice>,
    gravel_pings: Vec<Arc<AudioClip>>,
    rain_synth: ProceduralRainSynth,
    gravel_ping_countdown: i32,
    gravel_rng: u32,
    /// Stereo early-reflection tapped delay buffer (`Reflection L` / `Reflection R`, `RBR!0x004b1bc0`).
    wall_refl_buf: Vec<f32>,
    wall_refl_write: usize,
    wall_refl_lp_l: f32,
    wall_refl_lp_r: f32,
    one_shots: Vec<OneShotVoice>,
    codriver_queue: VecDeque<Arc<AudioClip>>,
    active_codriver: Option<OneShotVoice>,
    codriver_gap_samples: usize,
    // Per-sample smoothed parameters to avoid clicks/zipper artifacts.
    smooth_rpm: f32,
    smooth_throttle: f32,
    smooth_doppler: f32,
    smooth_roll_gain: [f32; 3],
    smooth_skid_gain: [f32; 3],
    smooth_water_gain: f32,
    smooth_scrape_gain: f32,
    smooth_wind_gain: f32,
    smooth_crowd_gain: f32,
    smooth_refl_l: f32,
    smooth_refl_r: f32,
    smooth_music_fe: f32,
    smooth_music_sp: f32,
    smooth_vehicle_gate: f32,
    smooth_duck: f32,
    smooth_master_vol: f32,
}

impl MixerState {
    #[must_use]
    pub fn new(
        sample_rate: f32,
        engine: EngineSynth,
        normal_clips: [Option<Arc<AudioClip>>; 3],
        skid_clips: [Option<Arc<AudioClip>>; 3],
    ) -> Self {
        Self {
            sample_rate: sample_rate.max(8000.0),
            params: AudioVehicleParams::default(),
            engine,
            surface_normal: normal_clips.map(|c| c.map(LoopingVoice::new)),
            surface_skid: skid_clips.map(|c| c.map(LoopingVoice::new)),
            water_normal: None,
            water_skid: None,
            wall_scrape: None,
            ambient_wind: None,
            ambient_crowd: None,
            music_frontend: None,
            music_service_park: None,
            gravel_pings: Vec::new(),
            rain_synth: ProceduralRainSynth::default(),
            gravel_ping_countdown: 2400,
            gravel_rng: 0xA341_316C,
            wall_refl_buf: vec![0.0; 2048],
            wall_refl_write: 0,
            wall_refl_lp_l: 0.0,
            wall_refl_lp_r: 0.0,
            one_shots: Vec::with_capacity(MAX_ONE_SHOTS),
            codriver_queue: VecDeque::with_capacity(16),
            active_codriver: None,
            codriver_gap_samples: 0,
            smooth_rpm: 1100.0,
            smooth_throttle: 0.0,
            smooth_doppler: 1.0,
            smooth_roll_gain: [0.0; 3],
            smooth_skid_gain: [0.0; 3],
            smooth_water_gain: 0.0,
            smooth_scrape_gain: 0.0,
            smooth_wind_gain: 0.0,
            smooth_crowd_gain: 0.0,
            smooth_refl_l: 0.0,
            smooth_refl_r: 0.0,
            smooth_music_fe: 0.0,
            smooth_music_sp: 0.0,
            smooth_vehicle_gate: 1.0,
            smooth_duck: 1.0,
            smooth_master_vol: 0.85,
        }
    }

    /// Attaches spatial ambient, water, wall-scrape, music, and `IMPACT::GRUS` wheelhouse stone ping pools.
    #[must_use]
    pub fn with_ambient_clips(mut self, clips: AmbientAudioClips) -> Self {
        self.water_normal = clips.water_normal.map(LoopingVoice::new);
        self.water_skid = clips.water_skid.map(LoopingVoice::new);
        self.wall_scrape = clips.wall_scrape.map(LoopingVoice::new);
        self.ambient_wind = clips.wind.map(LoopingVoice::new);
        self.ambient_crowd = clips.crowd.map(LoopingVoice::new);
        self.music_frontend = clips.music_frontend.map(LoopingVoice::new);
        self.music_service_park = clips.music_service_park.map(LoopingVoice::new);
        self.gravel_pings = clips.gravel_pings;
        self
    }

    pub fn set_params(&mut self, params: AudioVehicleParams) {
        self.params = params;
    }

    pub fn play_one_shot(&mut self, clip: Arc<AudioClip>, gain: f32, pitch: f32) {
        self.play_one_shot_panned(clip, gain, pitch, 0.0);
    }

    pub fn play_one_shot_panned(&mut self, clip: Arc<AudioClip>, gain: f32, pitch: f32, pan: f32) {
        if self.one_shots.len() >= MAX_ONE_SHOTS {
            self.one_shots.remove(0);
        }
        self.one_shots.push(OneShotVoice {
            clip,
            phase: 0.0,
            gain: gain.clamp(0.0, 2.0),
            pitch: pitch.clamp(0.5, 2.0),
            pan: pan.clamp(-1.0, 1.0),
        });
    }

    pub fn enqueue_codriver_clips(&mut self, clips: impl IntoIterator<Item = Arc<AudioClip>>) {
        // Keep queue bounded so rapid resets never backlog stale notes.
        if self.codriver_queue.len() > 12 {
            self.codriver_queue.clear();
        }
        for c in clips {
            self.codriver_queue.push_back(c);
        }
    }

    pub fn clear_codriver_queue(&mut self) {
        self.codriver_queue.clear();
        self.active_codriver = None;
        self.codriver_gap_samples = 0;
    }

    /// Mixes `out.len() / channels` frames into interleaved `out` (`channels >= 1`).
    pub fn mix_interleaved(&mut self, out: &mut [f32], channels: usize) {
        let ch = channels.max(1);
        let frames = out.len() / ch;
        let sr = self.sample_rate;
        let alpha_fast = (1.0 / (0.025 * sr)).clamp(1e-5, 0.05);
        let alpha_surf = (1.0 / (0.060 * sr)).clamp(1e-5, 0.03);

        let speed_norm = (self.params.speed_mps / 38.0).clamp(0.0, 1.0);
        let target_roll = speed_norm * self.params.grounded_ratio * 0.28;
        let target_skid =
            self.params.tyre_slip.clamp(0.0, 1.0) * self.params.grounded_ratio * 0.34;
        let active_surf = self.params.surface_class as usize;

        let wet_spray = self.params.road_wetness.clamp(0.0, 1.0)
            * speed_norm
            * self.params.grounded_ratio
            * 0.24;
        let target_water = (self.params.water_depth.clamp(0.0, 1.0) * (0.18 + speed_norm * 0.52))
            .max(wet_spray);
        let target_scrape = self.params.scrape_intensity.clamp(0.0, 1.0) * 0.42;
        let target_wind =
            (self.params.wind_ambient.clamp(0.0, 1.0) * 0.14 + speed_norm * speed_norm * 0.16)
                * if self.params.interior_view { 0.65 } else { 1.0 };
        let target_crowd = self.params.crowd_level.clamp(0.0, 1.0) * 0.24;
        let gravel_rate = self.params.gravel_debris_rate.clamp(0.0, 1.0);
        let target_doppler = self.params.doppler_ratio.clamp(0.78, 1.28);
        let target_refl_l = self.params.wall_reflection_l.clamp(0.0, 1.0);
        let target_refl_r = self.params.wall_reflection_r.clamp(0.0, 1.0);
        let target_music_fe = match self.params.music_mode {
            MusicMode::Frontend | MusicMode::Replay => 0.36,
            _ => 0.0,
        };
        let target_music_sp = match self.params.music_mode {
            MusicMode::ServicePark => 0.42,
            _ => 0.0,
        };
        let target_veh_gate = if self.params.vehicle_paused { 0.0 } else { 1.0 };

        let refl_len = self.wall_refl_buf.len().max(1);
        let tap_l = ((sr * 0.017) as usize).clamp(32, refl_len - 1);
        let tap_r = ((sr * 0.023) as usize).clamp(32, refl_len - 1);

        for f in 0..frames {
            self.smooth_rpm += (self.params.engine_rpm - self.smooth_rpm) * alpha_fast;
            self.smooth_throttle += (self.params.throttle - self.smooth_throttle) * alpha_fast;
            self.smooth_doppler += (target_doppler - self.smooth_doppler) * alpha_fast;
            self.smooth_water_gain += (target_water - self.smooth_water_gain) * alpha_surf;
            self.smooth_scrape_gain += (target_scrape - self.smooth_scrape_gain) * alpha_fast;
            self.smooth_wind_gain += (target_wind - self.smooth_wind_gain) * alpha_surf;
            self.smooth_crowd_gain += (target_crowd - self.smooth_crowd_gain) * alpha_surf;
            self.smooth_refl_l += (target_refl_l - self.smooth_refl_l) * alpha_surf;
            self.smooth_refl_r += (target_refl_r - self.smooth_refl_r) * alpha_surf;
            self.smooth_music_fe += (target_music_fe - self.smooth_music_fe) * alpha_surf;
            self.smooth_music_sp += (target_music_sp - self.smooth_music_sp) * alpha_surf;
            self.smooth_vehicle_gate += (target_veh_gate - self.smooth_vehicle_gate) * alpha_fast;

            // 1. Engine voice with live TV camera Doppler pitch shift (`doppler_ratio`).
            let doppler = self.smooth_doppler;
            let smoothed = AudioVehicleParams {
                engine_rpm: (self.smooth_rpm * doppler).clamp(400.0, 12_000.0),
                wheel_speed_kmh: (self.params.wheel_speed_kmh * doppler).clamp(0.0, 420.0),
                throttle: self.smooth_throttle,
                ..self.params
            };
            let mut mono = if self.smooth_vehicle_gate > 1e-4 {
                self.engine.next_sample_full(&smoothed, sr) * 0.62
            } else {
                0.0
            };

            // 2. Road rolling & tyre skid loops (Doppler-shifted on TV cameras)
            let roll_pitch = (0.72 + speed_norm * 0.65) * doppler;
            let skid_pitch = (0.85 + self.params.tyre_slip * 0.35) * doppler;
            for i in 0..3 {
                let want_r = if i == active_surf { target_roll } else { 0.0 };
                let want_s = if i == active_surf { target_skid } else { 0.0 };
                self.smooth_roll_gain[i] += (want_r - self.smooth_roll_gain[i]) * alpha_surf;
                self.smooth_skid_gain[i] += (want_s - self.smooth_skid_gain[i]) * alpha_surf;

                if self.smooth_roll_gain[i] > 1e-4
                    && let Some(v) = &mut self.surface_normal[i]
                {
                    mono += v.next_sample(roll_pitch, sr) * self.smooth_roll_gain[i];
                }
                if self.smooth_skid_gain[i] > 1e-4
                    && let Some(v) = &mut self.surface_skid[i]
                {
                    mono += v.next_sample(skid_pitch, sr) * self.smooth_skid_gain[i];
                }
            }

            // 2b. Water wading/splash, wall scraping, wind, crowd, and procedural rain (`RBR!0x004d17e0`).
            if self.smooth_water_gain > 1e-4 {
                if let Some(v) = &mut self.water_normal {
                    mono += v.next_sample(0.85 + speed_norm * 0.45, sr) * self.smooth_water_gain;
                }
                if let Some(v) = &mut self.water_skid {
                    mono += v.next_sample(0.9 + speed_norm * 0.35, sr)
                        * self.smooth_water_gain
                        * (0.35 + speed_norm * 0.65);
                }
            }
            if self.smooth_scrape_gain > 1e-4
                && let Some(v) = &mut self.wall_scrape
            {
                mono += v.next_sample(0.8 + speed_norm * 0.55, sr) * self.smooth_scrape_gain;
            }
            if self.smooth_wind_gain > 1e-4
                && let Some(v) = &mut self.ambient_wind
            {
                mono += v.next_sample(0.82 + speed_norm * 0.40, sr) * self.smooth_wind_gain;
            }
            if self.smooth_crowd_gain > 1e-4
                && let Some(v) = &mut self.ambient_crowd
            {
                mono += v.next_sample(1.0, sr) * self.smooth_crowd_gain;
            }
            if self.params.rain_intensity > 1e-4 {
                mono += self.rain_synth.next_sample(
                    self.params.rain_intensity,
                    self.params.interior_view,
                    sr,
                );
            }

            // 2c. Stochastic `IMPACT::GRUS` wheelhouse gravel/stone pings (`RBR!0x004d7330`).
            if gravel_rate > 0.04 && !self.gravel_pings.is_empty() {
                self.gravel_ping_countdown -= 1;
                if self.gravel_ping_countdown <= 0 {
                    // Xorshift32 for deterministic lock-free ping scheduling & L/R wheelhouse pan.
                    let mut x = self.gravel_rng;
                    x ^= x << 13;
                    x ^= x >> 17;
                    x ^= x << 5;
                    self.gravel_rng = x;

                    let hits_per_sec = 2.0 + gravel_rate * 18.0;
                    let mean_gap = (sr / hits_per_sec).max(1600.0);
                    let jitter = 0.4 + ((x & 0xFF) as f32 / 255.0) * 1.2;
                    self.gravel_ping_countdown = (mean_gap * jitter) as i32;

                    let idx = ((x >> 8) as usize) % self.gravel_pings.len();
                    let pan = (((x >> 16) & 0xFF) as f32 / 127.5 - 1.0) * 0.65;
                    let pitch = 0.84 + (((x >> 24) & 0xFF) as f32 / 255.0) * 0.34;
                    let gain = (0.14 + gravel_rate * 0.26)
                        * if self.params.interior_view { 1.0 } else { 0.72 };
                    let clip = Arc::clone(&self.gravel_pings[idx]);
                    self.play_one_shot_panned(clip, gain, pitch, pan);
                }
            }

            mono *= self.smooth_vehicle_gate;

            // 2d. Stereo trackside wall/bank early reflections (`RBR!0x004b1bc0`: "Reflection L"/"R").
            self.wall_refl_buf[self.wall_refl_write] = mono;
            let idx_l = (self.wall_refl_write + refl_len - tap_l) % refl_len;
            let idx_r = (self.wall_refl_write + refl_len - tap_r) % refl_len;
            self.wall_refl_write = (self.wall_refl_write + 1) % refl_len;
            self.wall_refl_lp_l += (self.wall_refl_buf[idx_l] - self.wall_refl_lp_l) * 0.32;
            self.wall_refl_lp_r += (self.wall_refl_buf[idx_r] - self.wall_refl_lp_r) * 0.32;

            let mut left = mono + self.wall_refl_lp_l * (self.smooth_refl_l * 0.34);
            let mut right = mono + self.wall_refl_lp_r * (self.smooth_refl_r * 0.34);

            // 2e. Frontend / Service Park / Replay music (`Audio/Sound.ini`, `RBR!0x004b4760`).
            let mut music_s = 0.0f32;
            if self.smooth_music_fe > 1e-4
                && let Some(v) = &mut self.music_frontend
            {
                music_s += v.next_sample(1.0, sr) * self.smooth_music_fe;
            }
            if self.smooth_music_sp > 1e-4
                && let Some(v) = &mut self.music_service_park
            {
                music_s += v.next_sample(1.0, sr) * self.smooth_music_sp;
            }
            left += music_s;
            right += music_s;

            // 3. Stereo-panned one-shot SFX (countdown, shifts, BOV, bangs, impacts, wipers, gravel pings, chimes)
            let mut i = 0;
            while i < self.one_shots.len() {
                if let Some((ls, rs)) = self.one_shots[i].next_sample(sr) {
                    left += ls;
                    right += rs;
                    i += 1;
                } else {
                    self.one_shots.swap_remove(i);
                }
            }

            // 4. Co-driver sequential voice queue (slightly ducked engine clarity when speaking!)
            let mut codriver_s = 0.0f32;
            if let Some(voice) = &mut self.active_codriver {
                if let Some((ls, _)) = voice.next_sample(sr) {
                    codriver_s = ls;
                } else {
                    self.active_codriver = None;
                    self.codriver_gap_samples = (sr * 0.03) as usize;
                }
            } else if self.codriver_gap_samples > 0 {
                self.codriver_gap_samples -= 1;
            } else if let Some(next_clip) = self.codriver_queue.pop_front() {
                self.active_codriver = Some(OneShotVoice {
                    clip: next_clip,
                    phase: 0.0,
                    gain: 0.95,
                    pitch: 1.0,
                    pan: 0.0,
                });
            }

            let target_duck = if self.active_codriver.is_some() {
                0.72
            } else {
                1.0
            };
            self.smooth_duck += (target_duck - self.smooth_duck) * alpha_fast;
            self.smooth_master_vol +=
                (self.params.master_volume - self.smooth_master_vol) * alpha_fast;
            let out_l = ((left * self.smooth_duck + codriver_s) * self.smooth_master_vol).tanh();
            let out_r = ((right * self.smooth_duck + codriver_s) * self.smooth_master_vol).tanh();
            let base = f * ch;
            if ch == 1 {
                out[base] = 0.5 * (out_l + out_r);
            } else {
                out[base] = out_l;
                out[base + 1] = out_r;
                for c in 2..ch {
                    out[base + c] = 0.5 * (out_l + out_r);
                }
            }
        }
    }
}
