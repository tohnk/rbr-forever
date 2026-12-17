//! Retail `CWeatherDaemon` dynamic weather forecast ramp, `nice_w.ini`/`bad_w.ini` pool selection,
//! stage wall clock, and `track_w.ini` wind gust integrator (`RBR!0x004a8eb0..0x004aad39`).
//!
//! Provenance: rbr_sse_non4gb:0x004a8fb0, rbr_sse_non4gb:0x004a9650, rbr_sse_non4gb:0x004a96f0, rbr_sse_non4gb:0x004a9a20, rbr_sse_non4gb:0x004a9b80, rbr_sse_non4gb:0x004a9eb0, rbr_sse_non4gb:0x004aa470, rbr_sse_non4gb:0x004aa560, rbr_sse_non4gb:0x004aa630, rbr_sse_non4gb:0x004aa760, rbr_sse_non4gb:0x004aab40

use rbr_formats::ini::{
    PrecipEmitterConfig, RETAIL_WEATHER_TABLE, TrackWindConfig, WeatherPoolIndices,
    WeatherPresetRow, retail_weather_row,
};

/// Retail Quick Rally weather selector (`[0x01660848]`, `RBR!0x004aab40`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuickWeatherSelection {
    /// `0`: Good / Nice weather (`Misc/nice_w.ini`, `0x004aa630`).
    Nice,
    /// `1`: Random weather from retail's 319-row master table (`0x005b53b0`).
    Random,
    /// `2`: Bad weather (`Misc/bad_w.ini`, `0x004aa760`).
    Bad,
}

/// Retail `CWeatherDaemon` runtime controller (`[0x007c36a8]`, 184 bytes; `RBR!0x004a8eb0..0x004aad39`).
///
/// Tracks:
/// - In-stage linear precipitation evolution (`0x004aa560` 300 s ramp & `0x004aa470` 240–339 s
///   `±25` random drift), respecting Track 68 exclusion (`0x00731560`).
/// - Per-stage `[Track%02d]` wind gust interpolation (`0x004a9a20` + `0x004a8fb0`) with exact
///   Z-up -> LH Y-up render swizzle `(wx, wz, wy)` (`0x00602240`).
/// - Stage wall clock (`hour, min, sec`) initialized from time-of-day (`0x004a9eb0`).
///
/// Provenance: rbr_sse_non4gb:0x004a9a20, rbr_sse_non4gb:0x004a8fb0, rbr_sse_non4gb:0x004aa470, rbr_sse_non4gb:0x004aa560, rbr_sse_non4gb:0x004aab40
#[derive(Debug, Clone, PartialEq)]
pub struct DynamicWeatherDaemon {
    pub track_id: u32,
    /// `0=M, 1=N, 2=E, 3=O, 4=S`.
    pub sky: u8,
    /// `0=clear, 1=partcloud, 2=lightcloud, 3=heavycloud`.
    pub cloud: u8,
    /// `0=dry, 1=damp, 2=wet`.
    pub surface_cond: u8,
    /// `0=new, 1=normal, 2=worn`.
    pub surface_age: u8,
    /// `0=M (08:15), 1=N (12:22), 2=E (17:23)`.
    pub tod: u8,
    /// `0=crisp..9=heavyfog`.
    pub weather: u8,
    /// Ambient temperature in Celsius (`-10.0` snow, `15.0` nice, `20.0` random/bad).
    pub temperature_c: f32,
    /// Linear precipitation ramp state (`[+0x2c..+0x38]`, `[0.0, 100.0]`).
    pub precip_start: f32,
    pub precip_rate: f32,
    pub precip_elapsed_s: f32,
    pub precip_duration_s: f32,
    pub cached_precip: f32,
    /// Wind vectors in RBR RH Z-up m/s (`[+0x60..+0x98]`).
    pub wind_base_phys: [f32; 3],
    pub wind_perturb_phys: [f32; 3],
    pub wind_start_phys: [f32; 3],
    pub wind_target_phys: [f32; 3],
    pub wind_period_s: f32,
    pub wind_elapsed_s: f32,
    /// Stage `Misc/track_w.ini` precipitation emitter parameters (`RBR!0x004a0910`).
    pub rain_emitter: PrecipEmitterConfig,
    pub snow_emitter: PrecipEmitterConfig,
    /// Stage elapsed time (`+0xa8`) and wall clock `(h, m, s)` (`+0xac..+0xb4`).
    pub total_time_s: f32,
    pub clock_hour: f32,
    pub clock_min: f32,
    pub clock_sec: f32,
    rng_seed: u32,
}

impl DynamicWeatherDaemon {
    /// Creates a weather daemon for `track_id` initialized with optional `Misc/track_w.ini` config.
    #[must_use]
    pub fn new(track_id: u32, wind_cfg: Option<TrackWindConfig>, rng_seed: u32) -> Self {
        let cfg = wind_cfg.unwrap_or(TrackWindConfig {
            track_id,
            ..TrackWindConfig::default()
        });
        let period = cfg.wind_period_s.max(0.05);
        let is_excluded_68 = track_id == 68;
        let mut daemon = Self {
            track_id,
            sky: if is_excluded_68 { 0 } else { 1 },
            cloud: 0,
            surface_cond: 0,
            surface_age: if is_excluded_68 { 0 } else { 1 },
            tod: if is_excluded_68 { 0 } else { 1 },
            weather: 0,
            temperature_c: 15.0,
            precip_start: 0.0,
            precip_rate: 0.0,
            precip_elapsed_s: 0.0,
            precip_duration_s: 0.0,
            cached_precip: 0.0,
            wind_base_phys: cfg.wind_base_phys,
            wind_perturb_phys: cfg.wind_perturb_phys,
            wind_start_phys: cfg.wind_base_phys,
            wind_target_phys: cfg.wind_base_phys,
            wind_period_s: period,
            // Retail `0x004a97e0` initializes `wind_elapsed = wind_period` so the first `step()`
            // picks an immediate gust target.
            wind_elapsed_s: period,
            rain_emitter: cfg.rain_emitter,
            snow_emitter: cfg.snow_emitter,
            total_time_s: 0.0,
            clock_hour: 12.0,
            clock_min: 22.0,
            clock_sec: 0.0,
            rng_seed: rng_seed.max(1),
        };
        daemon.init_stage_clock_from_tod();
        daemon
    }

    fn next_rand_u15(&mut self) -> u32 {
        // MSVC CRT `rand()` LCG (`214013 * x + 2531011`, bits 16..30).
        self.rng_seed = self
            .rng_seed
            .wrapping_mul(214_013)
            .wrapping_add(2_531_011);
        (self.rng_seed >> 16) & 0x7FFF
    }

    /// Applies `0x004a9eb0` stage wall-clock initialization from `self.effective_tod()` (`R1-A4-3`,
    /// `0x004a9f05 -> 0x004a9cf0` Track 68 exclusion -> `08:15:00`):
    /// `0 (M) -> 08:15:00`, `1 (N) -> 12:22:00`, `2 (E) -> 17:23:00`.
    pub fn init_stage_clock_from_tod(&mut self) {
        let (h, m) = match self.effective_tod() {
            0 => (8.0, 15.0),
            2 => (17.0, 23.0),
            _ => (12.0, 22.0),
        };
        self.clock_hour = h;
        self.clock_min = m;
        self.clock_sec = 0.0;
    }

    /// Selects stage weather using retail `0x004aab40` (`Nice` -> `nice_w.ini`, `Bad` -> `bad_w.ini`,
    /// `Random` -> uniform random row matching `track_id` in `RETAIL_WEATHER_TABLE`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004aab40, rbr_sse_non4gb:0x004aa630, rbr_sse_non4gb:0x004aa760, rbr_sse_non4gb:0x005b53b0
    pub fn select_stage_weather(
        &mut self,
        selection: QuickWeatherSelection,
        nice_pool: &WeatherPoolIndices,
        bad_pool: &WeatherPoolIndices,
    ) -> Option<WeatherPresetRow> {
        if self.track_id == 4 {
            self.sky = 0;
            self.cloud = 0;
            self.tod = 0;
            self.weather = 0;
            self.surface_cond = 0;
            self.surface_age = 0;
            self.set_precip_ramp(0.0, 0.0, 300.0);
            self.init_stage_clock_from_tod();
            return None;
        }
        let chosen = match selection {
            QuickWeatherSelection::Nice => nice_pool.find_for_track(self.track_id),
            QuickWeatherSelection::Bad => bad_pool.find_for_track(self.track_id),
            QuickWeatherSelection::Random => {
                let tid = u8::try_from(self.track_id).ok();
                let mut matches = Vec::new();
                if let Some(tid) = tid {
                    for (i, entry) in RETAIL_WEATHER_TABLE.iter().enumerate() {
                        if entry.0 == tid
                            && let Some(row) = retail_weather_row(i as u16)
                        {
                            matches.push(row);
                        }
                    }
                }
                if matches.is_empty() {
                    None
                } else {
                    let pick = (self.next_rand_u15() as usize) % matches.len();
                    Some(matches[pick])
                }
            }
        };
        if let Some(row) = chosen {
            self.sky = row.sky;
            self.cloud = row.cloud;
            self.tod = row.tod;
            self.weather = row.weather;
            self.surface_cond = row.surface_cond.min(2);
            match selection {
                // Retail `0x004aa630` (`0x004aa6ee`): `ApplyNiceWeather` unconditionally writes
                // `surface_age = 0` (`new`) and `temperature_c = 15.0` (including snow `nice_w` rows).
                QuickWeatherSelection::Nice => {
                    self.surface_age = 0;
                    self.temperature_c = 15.0;
                }
                // Retail `0x004aa760` (`ApplyBadWeather`): preserves existing `surface_age`.
                QuickWeatherSelection::Bad => {
                    self.temperature_c = if row.is_snow() { -10.0 } else { 20.0 };
                }
                // Retail `0x004aab40` (`0x004aacc9`): `ApplyRandomWeather` rolls `> 6 ? 2 : 1`.
                QuickWeatherSelection::Random => {
                    self.surface_age = if (self.next_rand_u15() % 10) > 6 { 2 } else { 1 };
                    self.temperature_c = if row.is_snow() { -10.0 } else { 20.0 };
                }
            }
            // All three stage selectors (`0x004aa630`, `0x004aa760`, `0x004aab40`) initialize
            // flat precipitation (`precip_rate = 0.0`, `precip_duration = 300.0`).
            // `set_precip_with_random_drift` (`0x004aa470`) is only invoked by ghost/shakedown flows.
            let init_p = row.initial_precip().clamp(0.0, 100.0);
            self.set_precip_ramp(init_p, init_p, 300.0);
            self.init_stage_clock_from_tod();
        }
        chosen
    }

    /// Configures a linear precipitation ramp over `duration_s` (`RBR!0x004aa560`, default `300.0 s`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004aa560
    pub fn set_precip_ramp(&mut self, start: f32, target: f32, duration_s: f32) {
        let dur = duration_s.max(1e-3);
        self.precip_start = start.clamp(0.0, 100.0);
        self.precip_duration_s = dur;
        self.precip_elapsed_s = 0.0;
        self.precip_rate = (target.clamp(0.0, 100.0) - self.precip_start) / dur;
        self.cached_precip = self.precip_start;
    }

    /// Configures retail `0x004aa470` random-drift precipitation evolution:
    /// if `initial >= 0.1`, ramps over `240..339 s` toward `initial ± 25.0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004aa470
    pub fn set_precip_with_random_drift(&mut self, initial: f32) {
        let init = initial.clamp(0.0, 100.0);
        self.precip_start = init;
        self.precip_rate = 0.0;
        self.precip_elapsed_s = 0.0;
        self.precip_duration_s = 0.0;
        self.cached_precip = init;
        if init >= 0.1 {
            let dur = 240.0 + (self.next_rand_u15() % 100) as f32;
            let delta = ((self.next_rand_u15() % 100) as i32 - 50) as f32 * 0.5;
            // Exact retail `0x004aa470`: random-drift target `init + delta` is unclamped.
            let target = init + delta;
            self.precip_duration_s = dur;
            self.precip_rate = (target - init) / dur;
        }
    }

    /// Advances precipitation ramp, stage wall clock, and wind gust interpolation by `dt` seconds
    /// (`RBR!0x004a9a20`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004a9a20
    pub fn step(&mut self, dt: f32) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        // 1. Precipitation ramp (`0x004a9a20`).
        self.precip_elapsed_s += dt;
        if self.precip_duration_s > 0.0 && self.precip_elapsed_s > self.precip_duration_s {
            self.precip_start =
                (self.precip_start + self.precip_duration_s * self.precip_rate).clamp(0.0, 100.0);
            self.precip_rate = 0.0;
            self.precip_duration_s = 0.0;
            self.precip_elapsed_s = 0.0;
        }
        self.cached_precip = self.precip_intensity();

        // 2. Stage elapsed time & wall clock rollover (`0x004a9a20`).
        self.total_time_s += dt;
        self.clock_sec += dt;
        while self.clock_sec >= 60.0 {
            self.clock_sec -= 60.0;
            self.clock_min += 1.0;
            if self.clock_min >= 60.0 {
                self.clock_min -= 60.0;
                self.clock_hour += 1.0;
                if self.clock_hour > 24.0 {
                    self.clock_hour = 0.0;
                }
            }
        }

        // 3. Wind gust target retarget (`0x004a9a20`).
        self.wind_elapsed_s += dt;
        if self.wind_elapsed_s > self.wind_period_s {
            self.wind_start_phys = self.wind_target_phys;
            for axis in 0..3 {
                let r = self.next_rand_u15() as f32 * (1.0 / 32_767.0) * 2.0 - 1.0;
                self.wind_target_phys[axis] =
                    self.wind_base_phys[axis] + self.wind_perturb_phys[axis] * r;
            }
            self.wind_elapsed_s = 0.0;
        }
    }

    /// Evaluates current precipitation intensity in `[0.0, 100.0]` (`RBR!0x004a9b80`).
    /// Track `68` (`0x00731560` exclusion table) always returns `0.0`.
    #[must_use]
    pub fn precip_intensity(&self) -> f32 {
        if self.track_id == 68 {
            return 0.0;
        }
        (self.precip_start + self.precip_elapsed_s * self.precip_rate).clamp(0.0, 100.0)
    }

    /// Normalized precipitation intensity in `[0.0, 1.0]` (`precip * 0.01`, `0x005e2850`/`0x005f6790`).
    #[must_use]
    pub fn precip_intensity_01(&self) -> f32 {
        self.precip_intensity() * 0.01
    }

    /// Retail `CWeatherDaemon::GetWeather` (`RBR!0x004a9360..0x004a9368`, `A4-O7-2`):
    /// Track `68` (`0x00731560` exclusion table) always returns `0`.
    #[must_use]
    pub const fn effective_weather(&self) -> u8 {
        if self.track_id == 68 { 0 } else { self.weather }
    }

    /// Retail `CWeatherDaemon::GetCloud` (`RBR!0x004a9ca0`, `A4-O7-2`):
    /// Track `68` (`0x00731560` exclusion table) always returns `0`.
    #[must_use]
    pub const fn effective_cloud(&self) -> u8 {
        if self.track_id == 68 { 0 } else { self.cloud }
    }

    /// Retail `CWeatherDaemon::GetSky` (`RBR!0x004a9cf0..0x004a9d06`, `A4-O7-2`):
    /// Track `68` (`0x00731560` exclusion table) always returns `0`.
    #[must_use]
    pub const fn effective_sky(&self) -> u8 {
        if self.track_id == 68 { 0 } else { self.sky }
    }

    /// Retail `CWeatherDaemon::GetToD` (`RBR!0x004a9d50..0x004a9d66`, `A4-O7-2`):
    /// Track `68` (`0x00731560` exclusion table) always returns `0`.
    #[must_use]
    pub const fn effective_tod(&self) -> u8 {
        if self.track_id == 68 { 0 } else { self.tod }
    }

    /// Returns `true` iff the active retail `CWeatherDaemon` weather enum (`+0x28`, `0..=9`)
    /// selects snow precipitation (`6 = LightSnow`, `7 = HeavySnow`, `RBR!0x004a9e60..0x004a9ea6`).
    #[must_use]
    pub const fn is_snow_precip(&self) -> bool {
        matches!(self.effective_weather(), 6 | 7)
    }

    /// Ambient wind audio pitch/strength scalar matching retail `CWeatherDaemon::GetWindStrength`
    /// (`RBR!0x004a9c90..0x004a9cd4` -> `CAmbientSounds::Update` `0x004ab310`: `(cloud + 1) * 0.25`
    /// over `cloud in 0..=3`, yielding `0.25 / 0.50 / 0.75 / 1.00`; Track `68` exclusion table
    /// `0x00731560` forces `cloud = 0` -> `0.25`, `R1-A4-2`).
    #[must_use]
    pub const fn wind_audio_level(&self) -> f32 {
        if self.track_id == 68 {
            return 0.25;
        }
        let clamped = if self.cloud > 3 { 3 } else { self.cloud };
        (clamped as f32 + 1.0) * 0.25
    }

    /// Interpolated current wind vector in RBR RH Z-up m/s (`RBR!0x004a8fb0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004a8fb0
    #[must_use]
    pub fn current_wind_phys(&self) -> [f32; 3] {
        let t = if self.wind_period_s > 0.0 {
            (self.wind_elapsed_s / self.wind_period_s).clamp(0.0, 1.0)
        } else {
            1.0
        };
        [
            self.wind_start_phys[0] + (self.wind_target_phys[0] - self.wind_start_phys[0]) * t,
            self.wind_start_phys[1] + (self.wind_target_phys[1] - self.wind_start_phys[1]) * t,
            self.wind_start_phys[2] + (self.wind_target_phys[2] - self.wind_start_phys[2]) * t,
        ]
    }

    /// Interpolated current wind vector swizzled into `rbr-render` LH Y-up space `(wx, wz, wy)`
    /// (`RBR!0x00602240 -> 0x006080e0`).
    #[must_use]
    pub fn current_wind_render(&self) -> [f32; 3] {
        let w = self.current_wind_phys();
        [w[0], w[2], w[1]]
    }

    /// Current stage wall clock `(hour, minute, second)`.
    #[must_use]
    pub fn clock_hms(&self) -> (u8, u8, u8) {
        (
            self.clock_hour.floor().clamp(0.0, 24.0) as u8,
            self.clock_min.floor().clamp(0.0, 59.0) as u8,
            self.clock_sec.floor().clamp(0.0, 59.0) as u8,
        )
    }
}

/// Retail weather trend enum for Career Season rally weather generation (`RBR!0x005ce8c0`).
///
/// Provenance: rbr_sse_non4gb:0x005ce8c0, rbr_sse_non4gb:0x005ce910, rbr_sse_non4gb:0x005ce970, rbr_sse_non4gb:0x005ce990
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeasonWeatherTrend {
    /// `0` (`[0..20)`): `30%` chance of `±1`, else `0`.
    Stable = 0,
    /// `1` (`[20..30)`): `50%` chance of `±2`, `50%` chance of `±1`.
    Volatile = 1,
    /// `2` (`[30..65)`): `70%` chance of `-1`, else `0`.
    Clearing = 2,
    /// `3` (`[65..100)`): `70%` chance of `+1`, else `0`.
    Worsening = 3,
}

/// Retail `RBR!0x005b55b0`: returns `true` for fog weather types (`8` or `9`).
///
/// Provenance: rbr_sse_non4gb:0x005b55b0
#[must_use]
pub const fn is_fog_weather_type(weather: u8) -> bool {
    matches!(weather, 8 | 9)
}

/// Retail `RBR!0x005b5610`: filters `RETAIL_WEATHER_TABLE` (`0x007d34c8`, 319 rows) for all
/// non-fog (`weather != 8 && weather != 9`) rows matching `stage_id`.
///
/// Provenance: rbr_sse_non4gb:0x005b5610
#[must_use]
pub fn filter_non_fog_weather_rows(stage_id: u16) -> Vec<WeatherPresetRow> {
    (0..RETAIL_WEATHER_TABLE.len())
        .filter_map(|i| retail_weather_row(i as u16))
        .filter(|r| u16::from(r.track_id) == stage_id && !is_fog_weather_type(r.weather))
        .collect()
}

/// Retail `RBR!0x005b55d0`: finds the first overcast/dry fallback row (`weather ∈ {2, 5}`) for
/// `stage_id` when rolled precipitation fails to materialize.
///
/// Provenance: rbr_sse_non4gb:0x005b55d0
#[must_use]
pub fn find_overcast_dry_row_for_stage(stage_id: u16) -> Option<WeatherPresetRow> {
    (0..RETAIL_WEATHER_TABLE.len())
        .filter_map(|i| retail_weather_row(i as u16))
        .find(|r| u16::from(r.track_id) == stage_id && matches!(r.weather, 2 | 5))
}

/// Retail `RBR!0x005ce910` (jtab `0x005ce940`): weather trend transition probability percentage
/// (`[0->30, 1->100, 2->70, 3->70]`).
///
/// Provenance: rbr_sse_non4gb:0x005ce910
#[must_use]
pub const fn season_weather_trend_prob(trend: SeasonWeatherTrend) -> u32 {
    match trend {
        SeasonWeatherTrend::Stable => 30,
        SeasonWeatherTrend::Volatile => 100,
        SeasonWeatherTrend::Clearing => 70,
        SeasonWeatherTrend::Worsening => 70,
    }
}

#[inline]
fn season_weather_rand(seed: &mut u32) -> u32 {
    *seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
    (*seed >> 16) & 0x7fff
}

/// Retail `RBR!0x005ce8c0`: rolls a weighted rally weather trend over `[20, 10, 35, 35]`.
///
/// Provenance: rbr_sse_non4gb:0x005ce8c0
#[must_use]
pub fn roll_season_weather_trend(seed: &mut u32) -> SeasonWeatherTrend {
    match season_weather_rand(seed) % 100 {
        0..=19 => SeasonWeatherTrend::Stable,
        20..=29 => SeasonWeatherTrend::Volatile,
        30..=64 => SeasonWeatherTrend::Clearing,
        _ => SeasonWeatherTrend::Worsening,
    }
}

/// Retail `RBR!0x005ce970`: coin-flip step sign `(rand() % 100 >= 50) ? +1 : -1`.
///
/// Provenance: rbr_sse_non4gb:0x005ce970
#[must_use]
pub fn season_weather_step_sign(seed: &mut u32) -> i32 {
    if season_weather_rand(seed) % 100 >= 50 {
        1
    } else {
        -1
    }
}

/// Retail `RBR!0x005ce990`: steps the weather row index by `delta ∈ {-2..=+2}` according to `trend`.
///
/// Provenance: rbr_sse_non4gb:0x005ce990, rbr_sse_non4gb:0x005ce910, rbr_sse_non4gb:0x005ce970
#[must_use]
pub fn step_season_weather_index(trend: SeasonWeatherTrend, seed: &mut u32) -> i32 {
    let prob = season_weather_trend_prob(trend);
    match trend {
        SeasonWeatherTrend::Stable => {
            if season_weather_rand(seed) % 100 < prob {
                season_weather_step_sign(seed)
            } else {
                0
            }
        }
        SeasonWeatherTrend::Volatile => {
            // Exact `0x005ce9d5` RNG draw order: magnitude (`% 100 < 50 ? 2 : 1`) then sign.
            let mag = if season_weather_rand(seed) % 100 < 50 { 2 } else { 1 };
            let sign = season_weather_step_sign(seed);
            sign * mag
        }
        SeasonWeatherTrend::Clearing => {
            if season_weather_rand(seed) % 100 < prob {
                -1
            } else {
                0
            }
        }
        SeasonWeatherTrend::Worsening => {
            if season_weather_rand(seed) % 100 < prob {
                1
            } else {
                0
            }
        }
    }
}

/// One generated shakedown or special-stage weather slot in a Career Season rally
/// (`RBR!0x005cea80..0x005cf117`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeasonStageWeather {
    pub row: Option<WeatherPresetRow>,
    /// Precipitation intensity in `[0.0, 100.0]` (`50.0` light, `100.0` heavy, `0.0` dry/fog).
    pub precip_intensity: f32,
    /// Forecast precipitation chance percentage in `[0.0, 100.0]` (used for rally forecast UI).
    pub precip_chance: f32,
    /// Stage air temperature in Celsius (`base_temp ± 5.0 °C`).
    pub temperature_c: f32,
}

impl SeasonStageWeather {
    /// Derives the `.mat` surface condition string (`"dry"`, `"damp"`, `"wet"`) from the selected
    /// retail `WeatherPresetRow::surface_cond`.
    #[must_use]
    pub const fn condition_str(&self) -> &'static str {
        match self.row {
            Some(r) => match r.surface_cond {
                0 => "dry",
                1 => "damp",
                _ => "wet",
            },
            None => "dry",
        }
    }
}

/// Complete Career Season rally weather & forecast plan generated by `RBR!0x005cea80..0x005cf117`.
#[derive(Debug, Clone, PartialEq)]
pub struct SeasonWeatherPlan {
    pub trend: SeasonWeatherTrend,
    pub shakedown: SeasonStageWeather,
    pub stages: Vec<SeasonStageWeather>,
}

/// Retail Career Season rally weather & look-ahead forecast generator (`RBR!0x005cea80..0x005cf117`,
/// calling `0x005b5610`, `0x005ce8c0`, `0x005ce990`, `0x005ce910`, `0x005ce970`, `0x005b55b0`,
/// `0x005b55d0`).
///
/// Provenance: rbr_sse_non4gb:0x005cea80, rbr_sse_non4gb:0x005b5610, rbr_sse_non4gb:0x005ce8c0, rbr_sse_non4gb:0x005ce990, rbr_sse_non4gb:0x005ce910, rbr_sse_non4gb:0x005ce970, rbr_sse_non4gb:0x005b55b0, rbr_sse_non4gb:0x005b55d0
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn generate_rally_season_weather(
    rally_id: u8,
    shakedown_stage_id: u16,
    stage_ids: &[u16],
    rain_chance: f32,
    max_rain: f32,
    base_temp_c: f32,
    fog_chance: f32,
    seed: u32,
) -> SeasonWeatherPlan {
    let mut rng = if seed == 0 { 0x1234_5678 } else { seed };
    let trend = roll_season_weather_trend(&mut rng);
    let rain_chance = rain_chance.clamp(0.0, 100.0);
    let max_rain = if max_rain > 0.0 {
        max_rain.clamp(0.0, 100.0)
    } else {
        100.0
    };
    let fog_chance = fog_chance.clamp(0.0, 100.0);

    // 1. Shakedown seed (`0x005ceb57..0x005cec3e`).
    let shake_rows = filter_non_fog_weather_rows(shakedown_stage_id);
    let mut cur_idx: i32 = 0;
    let shakedown = if !shake_rows.is_empty() {
        let mut idx = (season_weather_rand(&mut rng) as usize) % shake_rows.len();
        if rain_chance >= 50.0 {
            idx = (idx + 1).min(shake_rows.len() - 1);
        }
        cur_idx = idx as i32;
        SeasonStageWeather {
            row: Some(shake_rows[idx]),
            precip_intensity: 0.0,
            precip_chance: 0.0,
            temperature_c: 20.0,
        }
    } else {
        SeasonStageWeather {
            row: None,
            precip_intensity: 0.0,
            precip_chance: 0.0,
            temperature_c: 20.0,
        }
    };

    // 2. Per-stage weather generation (`0x005cec60..0x005cf072`).
    let mut stages = Vec::with_capacity(stage_ids.len());
    let mut prev_is_fog = false;
    for (stage_idx, &stage_id) in stage_ids.iter().enumerate() {
        let rows = filter_non_fog_weather_rows(stage_id);
        if rows.is_empty() {
            let temp_c = base_temp_c + ((season_weather_rand(&mut rng) % 100) as f32 - 50.0) * 0.1;
            stages.push(SeasonStageWeather {
                row: None,
                precip_intensity: 0.0,
                precip_chance: 0.0,
                temperature_c: temp_c,
            });
            prev_is_fog = false;
            continue;
        }
        let step = step_season_weather_index(trend, &mut rng);
        cur_idx = (cur_idx + step).clamp(0, (rows.len() - 1) as i32);
        let mut row = rows[cur_idx as usize];
        let (mut precip_chance, mut precip_intensity) = if matches!(row.weather, 3 | 4 | 6 | 7) {
            // Exact `0x005ced8b`: strict `rain_chance > roll` (`jbe` skips), followed by
            // `0x005cee1d..0x005cee34` unconditional `100.0` (heavy) / `50.0` (light) intensity.
            let _base_p = if ((season_weather_rand(&mut rng) % 100) as f32) < rain_chance {
                rain_chance.min(max_rain)
            } else {
                0.0
            };
            let heavy = matches!(row.weather, 4 | 7);
            let thresh = if heavy {
                (rain_chance * 2.0).min(100.0)
            } else {
                rain_chance.min(100.0)
            };
            let mut chance = thresh;
            let mut intensity = if heavy { 100.0 } else { 50.0 };
            let roll = ((season_weather_rand(&mut rng) % 1000) as f32 * 0.1).min(100.0);
            if roll > thresh {
                // Exact `0x005ce6e0` (`CSeasonStage::ApplyWeatherRow`): zeros BOTH intensity & chance.
                if let Some(fb) = find_overcast_dry_row_for_stage(stage_id) {
                    row = fb;
                }
                chance = 0.0;
                intensity = 0.0;
            }
            (chance, intensity)
        } else {
            (0.0, 0.0)
        };

        // Exact `0x005ceed5` RNG draw order: draw stage temperature AFTER rain roll and BEFORE fog roll.
        let mut temp_c = base_temp_c + ((season_weather_rand(&mut rng) % 100) as f32 - 50.0) * 0.1;

        // Morning/Evening fog override (`stage_idx > 0 && sky ∈ {0, 2}`, `RBR!0x005cef9b..0x005cf032`):
        // exact retail copy-paste calls `0x005b5610` (`filter_non_fog_weather_rows`) and resets `temp_c = 20.0`.
        let mut is_fog = is_fog_weather_type(row.weather);
        if stage_idx > 0 && matches!(row.sky, 0 | 2) && fog_chance > 0.0 {
            let eff_fog = fog_chance * if prev_is_fog { 0.5 } else { 1.0 };
            let fog_roll = (season_weather_rand(&mut rng) % 100) as f32;
            if fog_roll < eff_fog {
                let fog_rows = filter_non_fog_weather_rows(stage_id);
                if !fog_rows.is_empty() {
                    let pick = if eff_fog * 0.5 > fog_roll && fog_rows.len() > 1 {
                        1
                    } else {
                        0
                    };
                    row = fog_rows[pick];
                    // Exact `0x005cf028..0x005cf032`: fog override zeros BOTH intensity AND chance
                    // and overwrites temperature to `20.0°C`; `RBR!0x005cef37..0x005ceffb` recomputes
                    // `prev_is_fog` from the selected row's actual weather enum (false on retail's
                    // copy-paste non-fog rows, `A4-O1-1`).
                    precip_intensity = 0.0;
                    precip_chance = 0.0;
                    temp_c = 20.0;
                    is_fog = is_fog_weather_type(row.weather);
                }
            }
        }
        prev_is_fog = is_fog;

        stages.push(SeasonStageWeather {
            row: Some(row),
            precip_intensity,
            precip_chance,
            temperature_c: temp_c,
        });
    }

    // 3. Look-ahead rain forecast (`0x005cf073..0x005cf10d`).
    for i in 0..stages.len().saturating_sub(1) {
        if stages[i + 1].precip_intensity > 0.0 {
            stages[i].precip_chance = (stages[i].precip_chance + rain_chance * 0.5).min(90.0);
        }
        if stages[i].precip_chance == 0.0 && rally_id != 3 {
            stages[i].precip_chance = ((season_weather_rand(&mut rng) % 10) + 1) as f32;
        }
    }

    SeasonWeatherPlan {
        trend,
        shakedown,
        stages,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundle4_weather_daemon_ramp_drift_wind_gust_and_track68_exclusion() {
        // 1. Track 68 exclusion (`0x00731560`) always zeroes precipitation.
        let mut d68 = DynamicWeatherDaemon::new(68, None, 7);
        d68.set_precip_ramp(80.0, 100.0, 300.0);
        assert_eq!(d68.precip_intensity(), 0.0);
        assert_eq!(d68.precip_intensity_01(), 0.0);

        // 2. Linear 300 s ramp (`0x004aa560`) & clamp at completion (`0x004a9a20`).
        let wind = TrackWindConfig {
            track_id: 20,
            wind_base_phys: [10.0, 4.0, -2.0],
            wind_perturb_phys: [2.0, 5.0, 1.0],
            wind_period_s: 1.0,
            ..TrackWindConfig::default()
        };
        let mut d20 = DynamicWeatherDaemon::new(20, Some(wind), 42);
        d20.set_precip_ramp(20.0, 80.0, 300.0);
        d20.step(150.0);
        assert!((d20.precip_intensity() - 50.0).abs() < 1e-3);
        assert!((d20.cached_precip - 50.0).abs() < 1e-3, "step() must refresh cached_precip");
        d20.step(200.0);
        assert!((d20.precip_intensity() - 80.0).abs() < 1e-3);
        assert!((d20.cached_precip - 80.0).abs() < 1e-3);

        // 3. Wind gust stays bounded within `base ± perturb` and swizzles `(x, z, y)`.
        for _ in 0..20 {
            d20.step(0.35);
            let wp = d20.current_wind_phys();
            assert!((wp[0] - 10.0).abs() <= 2.001);
            assert!((wp[1] - 4.0).abs() <= 5.001);
            assert!((wp[2] - (-2.0)).abs() <= 1.001);
            let wr = d20.current_wind_render();
            assert_eq!(wr, [wp[0], wp[2], wp[1]]);
        }

        // 4. Random drift (`0x004aa470`): duration in 240..=339 s, target in initial ± 25.
        let mut drift = DynamicWeatherDaemon::new(10, None, 99);
        drift.set_precip_with_random_drift(50.0);
        assert!((240.0..=339.0).contains(&drift.precip_duration_s));
        let end_val = 50.0 + drift.precip_rate * drift.precip_duration_s;
        assert!((25.0..=75.0).contains(&end_val));

        // 5. Pool selection (`nice_w` vs `bad_w`) + stage clock init (`0x004a9eb0`).
        let nice = WeatherPoolIndices { indices: vec![0] }; // Track 10 hazy
        let bad = WeatherPoolIndices { indices: vec![3] }; // Track 10 lightsnow
        drift.surface_age = 2;
        let r_nice = drift
            .select_stage_weather(QuickWeatherSelection::Nice, &nice, &bad)
            .expect("nice row");
        assert_eq!(r_nice.weather, 1);
        assert_eq!(drift.surface_age, 0, "Nice weather forces surface_age=0 (0x004aa6ee)");
        assert!((drift.temperature_c - 15.0).abs() < 1e-4);
        assert_eq!(drift.precip_rate, 0.0, "Nice weather uses flat precip (0x004aa630)");
        assert!((drift.precip_duration_s - 300.0).abs() < 1e-4);
        assert_eq!(drift.clock_hms(), (12, 22, 0));

        // Nice weather on a snow row (`Track 11 row 6` `weather=5`) still keeps retail `15.0°C` + `surface_age=0`.
        let mut d11 = DynamicWeatherDaemon::new(11, None, 13);
        d11.surface_age = 2;
        let nice_snow = WeatherPoolIndices { indices: vec![6] };
        let _ = d11
            .select_stage_weather(QuickWeatherSelection::Nice, &nice_snow, &bad)
            .expect("nice snow row");
        assert_eq!(d11.surface_age, 0);
        assert!((d11.temperature_c - 15.0).abs() < 1e-4);
        assert_eq!(d11.precip_rate, 0.0);

        // Bad weather preserves prior `surface_age` and uses flat precip (`0x004aa760`).
        drift.surface_age = 2;
        let r_bad = drift
            .select_stage_weather(QuickWeatherSelection::Bad, &nice, &bad)
            .expect("bad row");
        assert_eq!(r_bad.weather, 6);
        assert_eq!(drift.surface_age, 2, "Bad weather must preserve existing surface_age");
        assert!((drift.temperature_c - (-10.0)).abs() < 1e-4);
        assert!((drift.precip_start - 50.0).abs() < 1e-4);
        assert_eq!(drift.precip_rate, 0.0, "Bad weather uses flat precip (0x004aa760)");
        assert!((drift.precip_duration_s - 300.0).abs() < 1e-4);

        // Random weather rolls `surface_age` in `1..=2` and uses flat precip (`0x004aab40`).
        drift.surface_age = 0;
        let _ = drift
            .select_stage_weather(QuickWeatherSelection::Random, &nice, &bad)
            .expect("random row");
        assert!(matches!(drift.surface_age, 1 | 2));
        assert_eq!(drift.precip_rate, 0.0);

        // 6. A4-O7-2 (`RBR!0x00731560`, `0x004a9368`, `0x004a9ca0`, `0x004a9d00`, `0x004a9d62`):
        //    Track `68` initializes `sky/surface_age/tod == 0` and forces all effective getters to `0`.
        let mut d68 = DynamicWeatherDaemon::new(68, None, 1);
        assert_eq!((d68.weather, d68.cloud, d68.sky, d68.surface_age, d68.tod), (0, 0, 0, 0, 0));
        d68.weather = 6;
        d68.cloud = 4;
        d68.sky = 2;
        d68.tod = 3;
        assert_eq!(d68.effective_weather(), 0);
        assert_eq!(d68.effective_cloud(), 0);
        assert_eq!(d68.effective_sky(), 0);
        assert_eq!(d68.effective_tod(), 0);
        assert!(!d68.is_snow_precip());
    }

    #[test]
    fn residual_season_weather_progression_and_lookahead_forecast_0x005cea80() {
        // 1. `0x005b5610` excludes fog weather types 8 & 9.
        let rows_20 = filter_non_fog_weather_rows(20);
        assert!(!rows_20.is_empty());
        assert!(rows_20.iter().all(|r| r.track_id == 20 && r.weather != 8 && r.weather != 9));

        // 2. `0x005ce8c0` trend distribution & `0x005ce990` exact step bounds `[-2..=2]`.
        let mut seed = 1u32;
        let mut counts = [0u32; 4];
        for _ in 0..400 {
            counts[roll_season_weather_trend(&mut seed) as usize] += 1;
        }
        assert!(counts.iter().all(|&c| c > 0), "all 4 weather trends must occur: {counts:?}");
        for trend in [
            SeasonWeatherTrend::Stable,
            SeasonWeatherTrend::Volatile,
            SeasonWeatherTrend::Clearing,
            SeasonWeatherTrend::Worsening,
        ] {
            for _ in 0..64 {
                let d = step_season_weather_index(trend, &mut seed);
                match trend {
                    SeasonWeatherTrend::Stable => assert!((-1..=1).contains(&d)),
                    SeasonWeatherTrend::Volatile => assert!(matches!(d, -2 | -1 | 1 | 2)),
                    SeasonWeatherTrend::Clearing => assert!(d == -1 || d == 0),
                    SeasonWeatherTrend::Worsening => assert!(d == 0 || d == 1),
                }
            }
        }

        // 3. `0x005cea80` full 6-stage generation + Australia (`rally_id == 3`) zero-floor exemption
        //    vs non-Australia 1..=10% minimum look-ahead forecast.
        let stage_ids = [31u16, 32, 33, 34, 35, 36];
        let aus = generate_rally_season_weather(3, 31, &stage_ids, 0.0, 0.0, 28.0, 0.0, 77);
        assert_eq!(aus.stages.len(), 6);
        assert!(aus.stages[..5].iter().all(|s| s.precip_chance == 0.0));

        let gbr = generate_rally_season_weather(2, 20, &[20, 21, 22, 23, 24, 25], 0.0, 0.0, 12.0, 0.0, 77);
        assert!(
            gbr.stages[..5]
                .iter()
                .all(|s| (1.0..=10.0).contains(&s.precip_chance)),
            "non-Australia zero-rain stages must get 1..=10% lookahead floor"
        );

        // 4. High rain_chance produces valid precip_chance <= 90.0 on lookahead & finite temperatures,
        //    and low `max_rain` does NOT cap rain `precip_intensity` below retail 50.0 / 100.0 (`0x005cee1d`).
        let wet = generate_rally_season_weather(2, 20, &[20, 21, 22, 23, 24, 25], 80.0, 100.0, 10.0, 20.0, 99);
        for s in &wet.stages {
            assert!(s.row.is_some());
            assert!(
                (5.0..=15.0).contains(&s.temperature_c) || (s.temperature_c - 20.0).abs() < 1e-4
            );
            assert!((0.0..=100.0).contains(&s.precip_intensity));
        }
        // Verify M3/M4/M5 across a sweep of seeds: any rainy stage has exact 50.0 or 100.0 intensity
        // even when `max_rain = 20.0`, and any Australia (`rally_id == 3`) dry/fog final stage has `precip_chance == 0.0`.
        let mut saw_uncapped_precip = false;
        let mut saw_dry_zero_chance = false;
        for seed_i in 1u32..40 {
            let plan = generate_rally_season_weather(3, 20, &[20, 21, 22, 23, 24, 25], 25.0, 20.0, 14.0, 100.0, seed_i);
            for s in &plan.stages {
                if s.precip_intensity > 0.0 {
                    assert!(
                        (s.precip_intensity - 50.0).abs() < 1e-4
                            || (s.precip_intensity - 100.0).abs() < 1e-4,
                        "precip_intensity must be retail 50.0 or 100.0 (uncapped by max_rain=20), got {}",
                        s.precip_intensity
                    );
                    saw_uncapped_precip = true;
                }
            }
            if let Some(last) = plan.stages.last()
                && last.precip_intensity == 0.0
            {
                assert_eq!(
                    last.precip_chance, 0.0,
                    "dry/fog last stage (no lookahead) must have precip_chance == 0.0"
                );
                saw_dry_zero_chance = true;
            }
        }
        assert!(saw_uncapped_precip && saw_dry_zero_chance);
    }

    #[test]
    fn retail_nice_weather_snow_temp_and_midnight_clock_rollover() {
        // Retail `0x004aa6ee`: snow track `track-10` (Finland) under `Nice` weather writes `15.0°C`.
        let snow_nice = WeatherPoolIndices { indices: vec![1] }; // Track 10 snow row (weather=5)
        let empty = WeatherPoolIndices::default();
        let mut da = DynamicWeatherDaemon::new(10, None, 7);
        let row_a = da
            .select_stage_weather(QuickWeatherSelection::Nice, &snow_nice, &empty)
            .expect("track 10 nice row");
        assert!(row_a.is_snow());
        assert_eq!(da.temperature_c, 15.0, "Retail 0x004aa6ee writes 15.0°C on snow Nice");

        // Retail `0x004a9a20`: 23:59:59 + 2 s allows `24:00` (`> 24.0` rollover).
        da.clock_hour = 23.0;
        da.clock_min = 59.0;
        da.clock_sec = 59.0;
        da.step(2.0);
        assert_eq!(da.clock_hour, 24.0, "Retail `> 24.0` rollover allows 24:xx");
    }

    #[test]
    fn outer_r1_a4_fog_override_recomputes_prev_is_fog_from_selected_row() {
        // A4-O1-1 (`RBR!0x005cef37..0x005ceffb`): retail's fog override selects from
        // `filter_non_fog_weather_rows` (copy-paste bug) and recomputes `prev_is_fog` from the
        // selected row's actual weather enum (`false` on non-fog rows), so the following stage's
        // fog chance is NOT halved by a prior non-fog override!
        // With `fog_chance = 100.0` (so `eff_fog = 100.0` when `prev_is_fog = false`, vs `50.0`
        // when erroneously forced `true`), consecutive morning/evening stages MUST trigger fog
        // override (`temp == 20.0`, `precip == 0.0`) 100% of the time rather than ~50%.
        let stage_ids = [20u16, 21, 22, 23, 24, 25];
        let mut overrides_seen = 0usize;
        for seed in 1u32..120 {
            let plan = generate_rally_season_weather(
                2,
                20,
                &stage_ids,
                0.0,
                0.0,
                10.0, // base_temp != 20.0 so fog-override temp_c = 20.0 is unambiguous
                100.0,
                seed,
            );
            for i in 1..plan.stages.len() {
                let prev = plan.stages[i - 1];
                let cur = plan.stages[i];
                let prev_row = prev.row.expect("prev row");
                let cur_row = cur.row.expect("cur row");
                if (cur.temperature_c - 20.0).abs() < 1e-4 {
                    overrides_seen += 1;
                }
                if !is_fog_weather_type(prev_row.weather) && matches!(cur_row.sky, 0 | 2) {
                    assert!(
                        (cur.temperature_c - 20.0).abs() < 1e-4,
                        "A4-O1-1 (seed={seed}, stage={i}): after non-fog stage (temp={}), morning/evening stage with fog_chance=100 must NEVER halve eff_fog and escape override (got sky={}, temp={})",
                        prev.temperature_c,
                        cur_row.sky,
                        cur.temperature_c
                    );
                }
            }
        }
        assert!(
            overrides_seen >= 20,
            "test must exercise fog overrides across seeds (got {overrides_seen})"
        );
    }

    #[test]
    fn r1_a4_2_track_68_exclusion_clamps_wind_audio_level_to_0_25() {
        let mut d68 = DynamicWeatherDaemon::new(68, None, 1);
        d68.cloud = 3;
        d68.tod = 2;
        d68.init_stage_clock_from_tod();
        assert_eq!(
            (d68.clock_hour, d68.clock_min),
            (8.0, 15.0),
            "R1-A4-3 (RBR!0x004a9eb0): Track 68 init_stage_clock_from_tod must use effective_tod()=0 (08:15)"
        );
        assert!(
            (d68.wind_audio_level() - 0.25).abs() < 1e-6,
            "R1-A4-2 (RBR!0x004a9c98): Track 68 GetCloud returns 0 -> wind_audio_level must be 0.25, got {}",
            d68.wind_audio_level()
        );
        let mut d41 = DynamicWeatherDaemon::new(41, None, 1);
        d41.cloud = 3;
        assert!((d41.wind_audio_level() - 1.0).abs() < 1e-6);
    }
}
