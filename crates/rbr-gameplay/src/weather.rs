//! Retail `CWeatherDaemon` dynamic weather forecast ramp, `nice_w.ini`/`bad_w.ini` pool selection,
//! stage wall clock, and `track_w.ini` wind gust integrator (`RBR!0x004a8eb0..0x004aad39`).
//!
//! Provenance: rbr_sse_non4gb:0x004a8fb0, rbr_sse_non4gb:0x004a9650, rbr_sse_non4gb:0x004a96f0, rbr_sse_non4gb:0x004a9a20, rbr_sse_non4gb:0x004a9b80, rbr_sse_non4gb:0x004a9eb0, rbr_sse_non4gb:0x004aa470, rbr_sse_non4gb:0x004aa560, rbr_sse_non4gb:0x004aa630, rbr_sse_non4gb:0x004aa760, rbr_sse_non4gb:0x004aab40

use rbr_formats::ini::{
    RETAIL_WEATHER_TABLE, TrackWindConfig, WeatherPoolIndices, WeatherPresetRow, retail_weather_row,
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
        let mut daemon = Self {
            track_id,
            sky: 1,
            cloud: 0,
            surface_cond: 0,
            surface_age: 1,
            tod: 1,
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

    /// Applies `0x004a9eb0` stage wall-clock initialization from `self.tod`:
    /// `0 (M) -> 08:15:00`, `1 (N) -> 12:22:00`, `2 (E) -> 17:23:00`.
    pub fn init_stage_clock_from_tod(&mut self) {
        let (h, m) = match self.tod {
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
                // `surface_age = 0` (`new`) and `temperature_c = 15.0` (including snow `nice_w` rows;
                // see `stage-b-backlog.md`).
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
            let target = (init + delta).clamp(0.0, 100.0);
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
    }
}
