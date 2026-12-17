//! `GaugerPlugin` (v0.6 Beta) 2-column horizontal bar-graph, segmented shift-up LED, and numeric
//! telemetry HUD renderer emitting directly into [`crate::hud::HudBatch`] (`0` new GPU pipelines,
//! `0` new textures, `0 B` VRAM).
//!
//! Provenance: `Plugins/GaugerPlugin.dll` (`0x100040e0..0x10004e90`), `Plugins/GaugerPlugin/Gauger.png`.

use rbr_formats::gauger::{GaugerChannel, GaugerConfig};

use crate::rbrhud::RbrHudTelemetrySnapshot;

/// Live telemetry snapshot feeding `GaugerPlugin` rendering.
#[derive(Debug, Clone, Copy, Default)]
pub struct GaugerTelemetryInput {
    pub speed_kmh: f32,
    pub rpm: f32,
    /// Water temperature in degrees Celsius.
    pub water_temp_c: f32,
    /// Absolute turbo boost pressure in Pascals (`101_325.0` = atmospheric zero gauge pressure).
    pub boost_abs_pa: f32,
    /// Integrated total travel distance in metres.
    pub total_trip_m: f32,
    /// Distance from start control in metres.
    pub from_start_m: f32,
    /// Distance to finish line in metres.
    pub to_finish_m: f32,
    /// Stage elapsed time in seconds.
    pub stage_time_s: f32,
    /// Gear (`-1 = R`, `0 = N`, `1..=6 = 1..6`).
    pub gear: i32,
    /// Raw wheel lock/slip scalar (`GaugerPlugin.dll!0x10004911` computes `max(0.0, raw - 1.0) * 100.0`,
    /// clamped to `0..=100%`, so raw `[1.0, 2.0]` maps to `0..=100%`).
    pub lock_slip_raw: f32,
    /// Normalized steering in `[-1.0, +1.0]` (`-1 = full left`, `0 = center`, `+1 = full right`).
    pub steering: f32,
    /// Pedals in `[0.0, 1.0]`.
    pub throttle: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub clutch: f32,
    pub in_race: bool,
    pub is_replay: bool,
}

impl GaugerTelemetryInput {
    /// Builds a `GaugerTelemetryInput` from an [`RbrHudTelemetrySnapshot`] plus integrated trip
    /// distance and race/replay mode flags.
    #[must_use]
    pub fn from_rbrhud(
        snap: &RbrHudTelemetrySnapshot,
        total_trip_m: f32,
        in_race: bool,
        is_replay: bool,
    ) -> Self {
        let from_start_m = snap.distance_driven_m.max(0.0);
        let to_finish_m = (snap.stage_length_m - from_start_m).max(0.0);
        Self {
            speed_kmh: snap.speed_kph,
            rpm: snap.rpm,
            water_temp_c: snap.coolant_temp_c,
            // RBRHUD stores gauge boost in bar; convert to absolute Pa (`101325 + bar * 100000`).
            boost_abs_pa: if snap.turbo_pressure_bar.is_finite() {
                101_325.0 + snap.turbo_pressure_bar * 100_000.0
            } else {
                101_325.0
            },
            total_trip_m,
            from_start_m,
            to_finish_m,
            stage_time_s: snap.race_time_s.max(0.0),
            // `gear_rbrhud`: `0 = R, 1 = N, 2 = 1st, ...` -> `Gauger`: `-1 = R, 0 = N, 1 = 1st, ...`
            gear: i32::from(snap.gear_rbrhud) - 1,
            lock_slip_raw: 1.0 + snap.wheel_slip.clamp(0.0, 1.0),
            steering: snap.steering,
            throttle: snap.throttle,
            brake: snap.brake,
            handbrake: snap.handbrake,
            clutch: snap.clutch,
            in_race,
            is_replay,
        }
    }
}

/// Integrates `TotalTrip` per `GaugerPlugin.dll` (`(t_now - t_prev) * speed_kmh / 3.6`, resetting
/// to `0.0` when `t_prev == 0.0 && t_now != 0.0`).
#[derive(Debug, Clone, Copy, Default)]
pub struct GaugerTripIntegrator {
    prev_stage_time_s: f32,
    total_trip_m: f32,
}

impl GaugerTripIntegrator {
    pub fn reset(&mut self) {
        self.prev_stage_time_s = 0.0;
        self.total_trip_m = 0.0;
    }

    pub fn update(&mut self, stage_time_s: f32, speed_kmh: f32) -> f32 {
        let t_now = if stage_time_s.is_finite() {
            stage_time_s.max(0.0)
        } else {
            0.0
        };
        if self.prev_stage_time_s == 0.0 && t_now != 0.0 {
            self.total_trip_m = 0.0;
        }
        let dt = t_now - self.prev_stage_time_s;
        if dt > 0.0 && dt < 2.0 && speed_kmh.is_finite() {
            self.total_trip_m += dt * speed_kmh.abs() / 3.6;
        } else if t_now < self.prev_stage_time_s {
            self.total_trip_m = 0.0;
        }
        self.prev_stage_time_s = t_now;
        self.total_trip_m
    }

    #[must_use]
    pub const fn total_trip_m(&self) -> f32 {
        self.total_trip_m
    }
}

/// Runtime overlay state for `GaugerPlugin`.
#[derive(Debug, Clone)]
pub struct GaugerOverlayState {
    pub enabled: bool,
    pub test_mode: bool,
    pub preset_name: String,
    pub config: GaugerConfig,
}

impl Default for GaugerOverlayState {
    fn default() -> Self {
        Self {
            enabled: false,
            test_mode: false,
            preset_name: "Default".to_string(),
            config: GaugerConfig::default(),
        }
    }
}

impl GaugerOverlayState {
    /// Exact visibility gate matching `GaugerPlugin.dll!0x100040e0`:
    /// renders iff `enabled && PluginEnable && ((in_race && VisibleInRaces) || (is_replay && VisibleInReplays) || test_mode)`.
    #[must_use]
    pub const fn is_visible(&self, input: &GaugerTelemetryInput) -> bool {
        if !self.enabled || !self.config.plugin_enable {
            return false;
        }
        (input.in_race && self.config.visible_in_races)
            || (input.is_replay && self.config.visible_in_replays)
            || self.test_mode
    }
}

/// Computed layout metrics for one `GaugerPlugin` panel (useful for both drawing and unit tests).
#[derive(Debug, Clone, PartialEq)]
pub struct GaugerLayoutMetrics {
    pub panel_rect: [f32; 4],
    pub visible_slots: Vec<(i32, GaugerChannel)>,
    pub columns: usize,
    pub rows_per_column: usize,
}

/// Converts `GaugerPlugin` `0xAARRGGBB` hex color into `HudBatch` linear RGBA `[f32; 4]`.
#[must_use]
pub fn gauger_argb_to_linear(argb: u32) -> [f32; 4] {
    let a = ((argb >> 24) & 0xFF) as f32 / 255.0;
    let r = (((argb >> 16) & 0xFF) as f32 / 255.0).powf(2.2);
    let g = (((argb >> 8) & 0xFF) as f32 / 255.0).powf(2.2);
    let b = ((argb & 0xFF) as f32 / 255.0).powf(2.2);
    [r, g, b, a]
}

/// Half-up integer rounding matching `GaugerPlugin.dll!0x10004ea0..0x10004ef7` (`A5-O7-4`):
/// promotes `f32` to `f64`, tests `x - floor(x) < 0.5`, and returns `floor(x)` vs `ceil(x)`
/// (exact at `0.49999997_f32 -> 0` and negative half-integers `-1.5 -> -1` toward `+inf`).
#[must_use]
pub fn round_half_up_i32(v: f32) -> i32 {
    if !v.is_finite() {
        return 0;
    }
    let x = f64::from(v);
    let fl = x.floor();
    if x - fl < 0.5 {
        fl as i32
    } else {
        x.ceil() as i32
    }
}

/// Formats stage time strictly matching `GaugerPlugin.dll!0x10004ea0..0x10004f7b` (`A5-O6-5`):
/// half-up rounded `ms = round_half_up(t * 1000) % 1000` alongside independent `floor(t) % 60`
/// seconds and `floor(t / 60) % 100` minutes (preserving retail's `59.9999 -> 00:59.000`
/// rollover quirk per Stage A 1:1 fidelity; logged in `stage-b-backlog.md`).
///
/// Provenance: gauger_plugin_dll:0x10004ea0, gauger_plugin_dll:0x10004f00
#[must_use]
pub fn format_gauger_time(stage_time_s: f32) -> String {
    let t = if stage_time_s.is_finite() {
        stage_time_s.clamp(0.0, 2_000_000.0)
    } else {
        0.0
    };
    let ms = round_half_up_i32(t * 1000.0).rem_euclid(1000);
    let secs = (t.floor() as i32).rem_euclid(60);
    let mins = ((t * (1.0f32 / 60.0f32)).floor() as i32).rem_euclid(100);
    format!("Time  {mins:02}:{secs:02}.{ms:03}")
}

/// Computes the exact number of lit shift-up LEDs (`0..=N`) matching `GaugerPlugin.dll!0x10004239`.
#[must_use]
pub fn compute_shift_lights_lit(cfg: &GaugerConfig, rpm: f32) -> usize {
    let n = cfg.number_shift_up_lights.max(0) as usize;
    if n == 0 || !rpm.is_finite() {
        return 0;
    }
    let min_r = cfg.min_rev_shift_up_light;
    let max_r = cfg.max_rev_shift_up_light;
    if rpm < min_r || (max_r - min_r).abs() < 1e-3 {
        return 0;
    }
    if n == 1 {
        return usize::from(rpm >= min_r);
    }
    let frac = (rpm - min_r) / (max_r - min_r);
    let idx = (frac * (n - 1) as f32).floor() as isize;
    (idx + 1).clamp(0, n as isize) as usize
}

/// Computes converted speed, water temperature, boost (Pa), and lock/slip (%) per `GaugerPlugin.dll`.
#[must_use]
pub fn convert_gauger_units(cfg: &GaugerConfig, input: &GaugerTelemetryInput) -> (f32, f32, f32, f32) {
    let speed = if cfg.use_mile_per_hour {
        input.speed_kmh * 0.621_371_2
    } else {
        input.speed_kmh
    };
    let water = if cfg.use_degree_fahrenheit {
        input.water_temp_c * 1.8 + 32.0
    } else {
        input.water_temp_c
    };
    let boost_pa = if cfg.use_absolute_pressure || input.boost_abs_pa.abs() < 1e-3 {
        input.boost_abs_pa
    } else {
        input.boost_abs_pa - 101_325.0
    };
    let lock_slip_pct = ((input.lock_slip_raw - 1.0) * 100.0).clamp(0.0, 100.0);
    (speed, water, boost_pa, lock_slip_pct)
}

/// Synthesizes full-scale `100%` preview telemetry for `GaugerPlugin` `Test` mode
/// (`GaugerPlugin.dll!0x100046a9..0x10004724`).
#[must_use]
pub fn synthesize_gauger_test_input(cfg: &GaugerConfig) -> GaugerTelemetryInput {
    let speed_kmh = if cfg.use_mile_per_hour {
        cfg.max_speed.max(1.0) / 0.621_371_2
    } else {
        cfg.max_speed.max(1.0)
    };
    let water_temp_c = if cfg.use_degree_fahrenheit {
        (cfg.max_water_temperature - 32.0) / 1.8
    } else {
        cfg.max_water_temperature
    };
    let boost_abs_pa = if cfg.use_absolute_pressure {
        cfg.max_boost_pressure
    } else {
        cfg.max_boost_pressure + 101_325.0
    };
    GaugerTelemetryInput {
        speed_kmh,
        rpm: cfg.max_revolutions.max(cfg.max_rev_shift_up_light),
        water_temp_c,
        boost_abs_pa,
        total_trip_m: 12_345.6,
        from_start_m: 1_234.5,
        to_finish_m: 5_678.9,
        stage_time_s: 123.456,
        gear: 6,
        lock_slip_raw: 2.0,
        steering: 1.0,
        throttle: 1.0,
        brake: 1.0,
        handbrake: 1.0,
        clutch: 1.0,
        in_race: true,
        is_replay: false,
    }
}

/// Computes the visible ordered channel list and outer background panel rectangle per `Gauger.png`.
#[must_use]
pub fn compute_gauger_layout(
    cfg: &GaugerConfig,
    viewport_w: f32,
    viewport_h: f32,
    clamp_to_viewport: bool,
) -> Option<GaugerLayoutMetrics> {
    let mut slots: Vec<(i32, GaugerChannel)> = GaugerChannel::ALL
        .iter()
        .filter_map(|&ch| {
            let pos = cfg.positions[ch as usize];
            if pos >= 0 { Some((pos, ch)) } else { None }
        })
        .collect();
    slots.sort_by_key(|&(pos, ch)| (pos, ch as usize));
    if cfg.num_visible_gauges == 0 {
        return None;
    }
    if cfg.num_visible_gauges > 0 {
        slots.retain(|&(pos, _)| pos < cfg.num_visible_gauges);
    }
    if slots.is_empty() {
        return None;
    }

    let s = cfg.gauger_scale.clamp(0.1, 4.0);
    let per_col = cfg.gauges_per_column.max(1) as usize;
    let max_slot = slots.iter().map(|&(p, _)| p as usize).max().unwrap_or(0);
    let columns = (max_slot / per_col) + 1;
    let rows_used = if columns > 1 || cfg.num_visible_gauges < 0 {
        per_col
    } else {
        (max_slot + 1).min(per_col)
    };

    let col_w = (cfg.gauge_length + cfg.digit_width) * s;
    let total_w = (cfg.margin_left + cfg.margin_right) * s
        + (columns as f32) * col_w
        + (columns.saturating_sub(1) as f32) * cfg.intervening_space * s;
    let total_h = (cfg.margin_top + cfg.margin_bottom) * s
        + (rows_used as f32) * cfg.gauge_width * s
        + (rows_used.saturating_sub(1) as f32) * cfg.gauge_skip * s;

    let mut gx = cfg.gauger_layout_x;
    let mut gy = cfg.gauger_layout_y;
    if clamp_to_viewport && viewport_w > 1.0 && viewport_h > 1.0 {
        gx = gx.clamp(0.0, (viewport_w - total_w).max(0.0));
        gy = gy.clamp(0.0, (viewport_h - total_h).max(0.0));
    }

    Some(GaugerLayoutMetrics {
        panel_rect: [gx, gy, total_w, total_h],
        visible_slots: slots,
        columns,
        rows_per_column: per_col,
    })
}

/// Resolved `GaugerPlugin` font rendering style from `Gauger.cfg` `FontName` (`D3DXCreateFont`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct GaugerFontStyle {
    monospace: bool,
    bold: bool,
}

impl GaugerFontStyle {
    /// Retail `GaugerPlugin.dll!0x10003478` (`A5-O1-3`): `D3DXCreateFont` unconditionally passes
    /// `FW_BOLD (700)` and `FIXED_PITCH (1)` regardless of `FontName`.
    fn from_font_name(_name: &str) -> Self {
        Self {
            monospace: true,
            bold: true,
        }
    }

    fn measure(&self, b: &crate::hud::HudBatch<'_>, text: &str, scale: f32) -> f32 {
        if self.monospace {
            b.text_mono_width(text, scale)
        } else {
            b.text_width(text, scale)
        }
    }

    fn draw_shadow(
        &self,
        b: &mut crate::hud::HudBatch<'_>,
        x: f32,
        y: f32,
        text: &str,
        scale: f32,
        color: [f32; 4],
    ) {
        if self.monospace {
            b.text_mono_shadow(x, y, text, scale, color, self.bold);
        } else if self.bold {
            b.text_shadow_bold(x, y, text, scale, color);
        } else {
            b.text_shadow(x, y, text, scale, color);
        }
    }

    fn draw_centered(
        &self,
        b: &mut crate::hud::HudBatch<'_>,
        cx: f32,
        y: f32,
        text: &str,
        scale: f32,
        color: [f32; 4],
    ) {
        if self.monospace {
            b.text_mono_centered(cx, y, text, scale, color, self.bold);
        } else if self.bold {
            b.text_centered_bold(cx, y, text, scale, color);
        } else {
            b.text_centered(cx, y, text, scale, color);
        }
    }
}

/// Emits the complete `GaugerPlugin` 2-column bar-graph HUD into `HudBatch`.
pub(crate) fn emit_gauger_hud(
    b: &mut crate::hud::HudBatch<'_>,
    state: &GaugerOverlayState,
    input: &GaugerTelemetryInput,
    viewport_w: f32,
    viewport_h: f32,
) {
    if !state.is_visible(input) {
        return;
    }
    let cfg = &state.config;
    let Some(lay) = compute_gauger_layout(cfg, viewport_w, viewport_h, true) else {
        return;
    };

    let s = cfg.gauger_scale.clamp(0.1, 4.0);
    let [gx, gy, total_w, total_h] = lay.panel_rect;
    let bg_col = gauger_argb_to_linear(cfg.background_color);
    if bg_col[3] > 0.002 {
        b.rect(gx, gy, total_w, total_h, bg_col);
    }

    let font_col = gauger_argb_to_linear(cfg.font_color);
    let font_style = GaugerFontStyle::from_font_name(&cfg.font_name);
    let gauge_bg_col = gauger_argb_to_linear(cfg.gauge_background_color);
    let gl = cfg.gauge_length * s;
    let nw = cfg.digit_width * s;
    let gw = cfg.gauge_width * s;
    let gs = cfg.gauge_skip * s;
    let is_gap = cfg.intervening_space * s;
    let col_stride = gl + nw + is_gap;
    let text_scale = ((cfg.font_height.clamp(8, 48) as f32 * s) / 14.0).clamp(0.55, 3.0);
    let text_y_off = ((gw - 11.0 * text_scale) * 0.5).max(1.0);

    let effective_input_storage;
    let input = if state.test_mode {
        effective_input_storage = synthesize_gauger_test_input(cfg);
        &effective_input_storage
    } else {
        input
    };
    let draw_text = font_col[3] > 0.002;
    let draw_digits = draw_text && nw > 0.5;
    let (speed_val, water_val, boost_pa, lock_slip_pct) = convert_gauger_units(cfg, input);

    for &(slot_idx, ch) in &lay.visible_slots {
        let slot_u = slot_idx as usize;
        let col = slot_u / lay.rows_per_column;
        let row = slot_u % lay.rows_per_column;
        let x0 = gx + cfg.margin_left * s + col as f32 * col_stride;
        let y0 = gy + cfg.margin_top * s + row as f32 * (gw + gs);
        let num_x = x0 + gl;
        let bar_col = gauger_argb_to_linear(cfg.channel_color(ch));

        match ch {
            GaugerChannel::ShiftUpLight => {
                let n = cfg.number_shift_up_lights.max(1) as usize;
                let mut skip = cfg.shift_up_light_skip * s;
                let raw_seg_w = (gl - (n.saturating_sub(1) as f32) * skip) / n as f32;
                let seg_w = if raw_seg_w < 1.0 {
                    // Retail `0x100041e7..0x1000420e` clamps `seg_w = 1.0` and shrinks `skip`
                    // by `(1.0 - raw_seg_w)` so the LED strip does not overflow `gl`.
                    skip = (skip - (1.0 - raw_seg_w)).max(0.0);
                    1.0
                } else {
                    raw_seg_w
                };
                let lit = compute_shift_lights_lit(cfg, input.rpm);
                let lit_col = gauger_argb_to_linear(cfg.shift_up_light_color);
                let unlit_col = gauger_argb_to_linear(cfg.shift_up_light_back_color);
                for i in 0..n {
                    let sx = x0 + i as f32 * (seg_w + skip);
                    let col_seg = if i < lit { lit_col } else { unlit_col };
                    if col_seg[3] > 0.002 {
                        b.rect(sx, y0, seg_w, gw, col_seg);
                    }
                }
                if draw_digits {
                    let txt = format!("{:>4} rpm", round_half_up_i32(input.rpm.max(0.0)));
                    let tw = font_style.measure(b, &txt, text_scale);
                    font_style.draw_shadow(
                        b,
                        num_x + (nw - tw).max(0.0),
                        y0 + text_y_off,
                        &txt,
                        text_scale,
                        font_col,
                    );
                }
            }
            GaugerChannel::Time => {
                if bar_col[3] > 0.002 {
                    b.rect(x0, y0, gl, gw, bar_col);
                }
                if draw_text {
                    let txt = format_gauger_time(input.stage_time_s);
                    font_style.draw_centered(
                        b,
                        x0 + (gl + nw) * 0.5,
                        y0 + text_y_off,
                        &txt,
                        text_scale,
                        font_col,
                    );
                }
            }
            GaugerChannel::Steering => {
                if gauge_bg_col[3] > 0.002 {
                    b.rect(x0, y0, gl, gw, gauge_bg_col);
                }
                let steer = input.steering.clamp(-1.0, 1.0);
                let half_gl = gl * 0.5;
                let fill_w = steer.abs() * half_gl;
                if bar_col[3] > 0.002 && fill_w > 0.5 {
                    let fx = if steer < 0.0 {
                        x0 + half_gl - fill_w
                    } else {
                        x0 + half_gl
                    };
                    b.rect(fx, y0, fill_w, gw, bar_col);
                }
                if draw_text {
                    font_style.draw_centered(
                        b,
                        x0 + gl * 0.5,
                        y0 + text_y_off,
                        ch.display_label(),
                        text_scale,
                        font_col,
                    );
                    let ind = if steer < -0.005 {
                        "L"
                    } else if steer > 0.005 {
                        "R"
                    } else {
                        "C"
                    };
                    // Retail `0x10003fa2..0x10003fea`: `round(num_rect.right - IndicatorOffset * scale)`
                    // with NO lower clamp to `num_x`, allowing presets like `Minimal.cfg` and
                    // `Controls II - 1 row.cfg` to place `L/C/R` inside the right end of the bar.
                    let ind_x = (num_x + nw - cfg.indicator_offset * s).round();
                    font_style.draw_shadow(b, ind_x, y0 + text_y_off, ind, text_scale, font_col);
                }
                if draw_digits {
                    let pct = round_half_up_i32(steer.abs() * 100.0).clamp(0, 100);
                    // Retail `GaugerPlugin.dll!0x1006d454` (`A5-O1-3`): `"%3d%s "` trailing space.
                    let txt = format!("{pct:>3} % ");
                    let tw = font_style.measure(b, &txt, text_scale);
                    font_style.draw_shadow(
                        b,
                        num_x + (nw - tw).max(0.0),
                        y0 + text_y_off,
                        &txt,
                        text_scale,
                        font_col,
                    );
                }
            }
            GaugerChannel::TotalTrip | GaugerChannel::FromStart | GaugerChannel::ToFinish => {
                if bar_col[3] > 0.002 {
                    b.rect(x0, y0, gl, gw, bar_col);
                }
                if draw_text {
                    font_style.draw_centered(
                        b,
                        x0 + gl * 0.5,
                        y0 + text_y_off,
                        ch.display_label(),
                        text_scale,
                        font_col,
                    );
                }
                if draw_digits {
                    let dist_m = match ch {
                        GaugerChannel::TotalTrip => input.total_trip_m.max(0.0),
                        GaugerChannel::FromStart => input.from_start_m.max(0.0),
                        _ => input.to_finish_m.max(0.0),
                    };
                    let txt = format!("{dist_m:.1} m");
                    let tw = font_style.measure(b, &txt, text_scale);
                    font_style.draw_shadow(
                        b,
                        num_x + (nw - tw).max(0.0),
                        y0 + text_y_off,
                        &txt,
                        text_scale,
                        font_col,
                    );
                }
            }
            _ => {
                let (frac, num_str) = match ch {
                    GaugerChannel::Gear => {
                        // Retail `0x1000496d..0x100049cb` clamps Reverse (`gear < 0`) to `0.0` bar width.
                        let f = if input.gear > 0 {
                            (input.gear as f32 / 6.0).clamp(0.0, 1.0)
                        } else {
                            0.0
                        };
                        let s_txt = if input.gear < 0 {
                            "R".to_string()
                        } else if input.gear == 0 {
                            "N".to_string()
                        } else {
                            format!("{}", input.gear)
                        };
                        (f, s_txt)
                    }
                    // Retail `GaugerPlugin.dll!0x1000454e` (`A5-O2-3`): all 6 percentage channels
                    // share `"%3d%s "` (`0x1006d454`) trailing space.
                    GaugerChannel::LockSlip => (
                        (lock_slip_pct / 100.0).clamp(0.0, 1.0),
                        format!("{:>3} % ", round_half_up_i32(lock_slip_pct)),
                    ),
                    GaugerChannel::BoostPressure => {
                        let denom = (cfg.max_boost_pressure - cfg.min_boost_pressure).max(1.0);
                        let f = ((boost_pa - cfg.min_boost_pressure) / denom).clamp(0.0, 1.0);
                        let kpa = round_half_up_i32(boost_pa / 1000.0);
                        (f, format!("{kpa:>4} kPa"))
                    }
                    GaugerChannel::WaterTemperature => {
                        let f = (water_val / cfg.max_water_temperature.max(1.0)).clamp(0.0, 1.0);
                        let unit = if cfg.use_degree_fahrenheit { " F" } else { " C" };
                        (f, format!("{:>4}{unit}", round_half_up_i32(water_val)))
                    }
                    GaugerChannel::Speed => {
                        // Exact `GaugerPlugin.dll!0x10004b94 -> 0x100043c1..0x10004917` (`R1-A5-3`):
                        // display signed `round_half_up_i32(speed_val)` without `.abs()` and clamp
                        // negative reverse bar fill to `0.0`.
                        let f = (speed_val / cfg.max_speed.max(1.0)).clamp(0.0, 1.0);
                        let unit = if cfg.use_mile_per_hour { " mph" } else { " km/h" };
                        (f, format!("{:>4}{unit}", round_half_up_i32(speed_val)))
                    }
                    GaugerChannel::Revolutions => {
                        let f = (input.rpm.max(0.0) / cfg.max_revolutions.max(1.0)).clamp(0.0, 1.0);
                        (f, format!("{:>4} rpm", round_half_up_i32(input.rpm.max(0.0))))
                    }
                    GaugerChannel::Throttle => {
                        let v = input.throttle.clamp(0.0, 1.0);
                        (v, format!("{:>3} % ", round_half_up_i32(v * 100.0)))
                    }
                    GaugerChannel::Brake => {
                        let v = input.brake.clamp(0.0, 1.0);
                        (v, format!("{:>3} % ", round_half_up_i32(v * 100.0)))
                    }
                    GaugerChannel::HandBrake => {
                        let v = input.handbrake.clamp(0.0, 1.0);
                        (v, format!("{:>3} % ", round_half_up_i32(v * 100.0)))
                    }
                    GaugerChannel::Clutch => {
                        let v = input.clutch.clamp(0.0, 1.0);
                        (v, format!("{:>3} % ", round_half_up_i32(v * 100.0)))
                    }
                    _ => (0.0, String::new()),
                };

                if gauge_bg_col[3] > 0.002 {
                    b.rect(x0, y0, gl, gw, gauge_bg_col);
                }
                if bar_col[3] > 0.002 && frac > 0.002 {
                    b.rect(x0, y0, gl * frac, gw, bar_col);
                }
                if draw_text {
                    font_style.draw_centered(
                        b,
                        x0 + gl * 0.5,
                        y0 + text_y_off,
                        ch.display_label(),
                        text_scale,
                        font_col,
                    );
                }
                if draw_digits {
                    if ch == GaugerChannel::Gear {
                        font_style.draw_centered(
                            b,
                            num_x + nw * 0.5,
                            y0 + text_y_off,
                            &num_str,
                            text_scale,
                            font_col,
                        );
                    } else {
                        let tw = font_style.measure(b, &num_str, text_scale);
                        font_style.draw_shadow(
                            b,
                            num_x + (nw - tw).max(0.0),
                            y0 + text_y_off,
                            &num_str,
                            text_scale,
                            font_col,
                        );
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gauger_shift_lights_units_trip_and_visibility_gate() {
        let mut cfg = GaugerConfig::default();
        assert_eq!(compute_shift_lights_lit(&cfg, 3500.0), 0);
        assert_eq!(compute_shift_lights_lit(&cfg, 4000.0), 1);
        assert_eq!(compute_shift_lights_lit(&cfg, 5000.0), 3);
        assert_eq!(compute_shift_lights_lit(&cfg, 6000.0), 5);
        assert_eq!(compute_shift_lights_lit(&cfg, 7500.0), 5);

        // Metric + gauge pressure + LockSlip = max(0, (raw - 1) * 100) (`0x10004911`).
        let input = GaugerTelemetryInput {
            speed_kmh: 100.0,
            water_temp_c: 80.0,
            boost_abs_pa: 251_325.0,
            lock_slip_raw: 1.25,
            in_race: true,
            is_replay: false,
            ..Default::default()
        };
        let (spd_k, wat_c, bst_g, slip) = convert_gauger_units(&cfg, &input);
        assert!((spd_k - 100.0).abs() < 1e-4);
        assert!((wat_c - 80.0).abs() < 1e-4);
        assert!((bst_g - 150_000.0).abs() < 1e-2);
        assert!((slip - 25.0).abs() < 1e-4);

        // Full-scale Test mode synthesizes max values for all channels (`0x100046a9`).
        let test_in = synthesize_gauger_test_input(&cfg);
        assert!((test_in.rpm - cfg.max_revolutions).abs() < 1e-3);
        assert_eq!(test_in.gear, 6);
        assert!((test_in.lock_slip_raw - 2.0).abs() < 1e-5);
        assert!((test_in.throttle - 1.0).abs() < 1e-5);

        // Negative countdown stage time does not trip trip-odometer backward reset.
        let mut cd_trip = GaugerTripIntegrator::default();
        assert_eq!(cd_trip.update(-4.0, 0.0), 0.0);
        assert_eq!(cd_trip.update(-1.0, 0.0), 0.0);
        assert!((cd_trip.update(1.0, 36.0) - 10.0).abs() < 1e-3);

        // Imperial + absolute pressure.
        cfg.use_mile_per_hour = true;
        cfg.use_degree_fahrenheit = true;
        cfg.use_absolute_pressure = true;
        let (spd_m, wat_f, bst_a, _) = convert_gauger_units(&cfg, &input);
        assert!((spd_m - 62.13712).abs() < 1e-3);
        assert!((wat_f - 176.0).abs() < 1e-3);
        assert!((bst_a - 251_325.0).abs() < 1e-2);

        // TotalTrip integrator resets on `0 -> nonzero` stage time transition.
        let mut trip = GaugerTripIntegrator::default();
        assert_eq!(trip.update(0.0, 108.0), 0.0);
        assert!((trip.update(1.0, 108.0) - 30.0).abs() < 1e-3);
        assert!((trip.update(2.0, 72.0) - 50.0).abs() < 1e-3);

        // Visibility gate: Race vs Replay vs Test.
        let mut st = GaugerOverlayState {
            enabled: true,
            test_mode: false,
            preset_name: "Default".to_string(),
            config: GaugerConfig {
                visible_in_races: true,
                visible_in_replays: false,
                ..Default::default()
            },
        };
        assert!(st.is_visible(&input));
        let replay_in = GaugerTelemetryInput {
            in_race: false,
            is_replay: true,
            ..input
        };
        assert!(!st.is_visible(&replay_in));
        st.test_mode = true;
        assert!(st.is_visible(&replay_in));
    }

    #[test]
    fn gauger_layout_columns_and_viewport_clamp() {
        let cfg = GaugerConfig::default_for_yres(768);
        let lay = compute_gauger_layout(&cfg, 1280.0, 720.0, false).expect("layout");
        assert_eq!(lay.columns, 2);
        assert_eq!(lay.rows_per_column, 8);
        assert_eq!(lay.visible_slots.len(), 16);
        assert!((lay.panel_rect[0] - 30.0).abs() < 1e-4);
        assert!((lay.panel_rect[1] - 580.0).abs() < 1e-4);

        // When clamping a 1080p preset (`layout_y = 1050`) onto a 720p window, keep it onscreen.
        let mut cfg1080 = cfg.clone();
        cfg1080.gauger_layout_y = 1050.0;
        let clamped = compute_gauger_layout(&cfg1080, 1280.0, 720.0, true).expect("clamped");
        assert!(clamped.panel_rect[1] + clamped.panel_rect[3] <= 720.0 + 1e-3);
        // Single-column panel height uses `GaugesPerColumn` when `NumVisibleGauges < 0` (`0x10003815`).
        let mut single_col = GaugerConfig::default_for_yres(768);
        single_col.positions = [-1; 16];
        single_col.positions[GaugerChannel::Throttle as usize] = 0;
        single_col.positions[GaugerChannel::Brake as usize] = 1;
        single_col.gauges_per_column = 8;
        single_col.num_visible_gauges = -1;
        let sc_lay = compute_gauger_layout(&single_col, 1280.0, 720.0, false).expect("single col");
        assert_eq!(sc_lay.columns, 1);
        let expected_h = 20.0 + 8.0 * 16.0 + 7.0 * 4.0;
        assert!((sc_lay.panel_rect[3] - expected_h).abs() < 1e-3);
    }

    #[test]
    fn gauger_transparent_font_and_zero_digit_width_presets_emit_cleanly() {
        // `Controls - Transparent.cfg` (`Font = 0x00FFFFFF`) emits zero text/shadow quads.
        let mut transparent_cfg = GaugerConfig::default_for_yres(768);
        transparent_cfg.font_color = 0x00FF_FFFF;
        let state = GaugerOverlayState {
            enabled: true,
            test_mode: false,
            preset_name: "Transparent".to_string(),
            config: transparent_cfg,
        };
        let input = GaugerTelemetryInput {
            in_race: true,
            throttle: 1.0,
            gear: -1, // Reverse gear must emit 0 bar fill (`0x1000496d`)
            steering: 0.5,
            ..Default::default()
        };
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        {
            let mut batch = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut verts, &mut inds);
            emit_gauger_hud(&mut batch, &state, &input, 1280.0, 720.0);
        }
        assert!(
            verts.iter().all(|v| v.params[0] == 0.0),
            "Font = 0x00FFFFFF must emit zero text or shadow quads"
        );

        // `Minimal.cfg` (`DigitWidth = 0.0`, `IndicatorOffset = 16.0`) skips numeric column digits
        // and places Steering `L/C/R` inside the right end of the bar (`num_x - 16 * s`).
        let mut minimal_cfg = GaugerConfig::default_for_yres(768);
        minimal_cfg.positions = [-1; 16];
        minimal_cfg.positions[GaugerChannel::Steering as usize] = 0;
        minimal_cfg.digit_width = 0.0;
        minimal_cfg.indicator_offset = 16.0;
        let min_state = GaugerOverlayState {
            enabled: true,
            test_mode: false,
            preset_name: "Minimal".to_string(),
            config: minimal_cfg,
        };
        verts.clear();
        inds.clear();
        {
            let mut batch = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut verts, &mut inds);
            emit_gauger_hud(&mut batch, &min_state, &input, 1280.0, 720.0);
        }
        // Only label `"Steering"` + indicator `"R"` (1 char) text quads; NO `" 50 %"` digits!
        // Maximum glyph X must stay inside the bar right edge (`30 + 10 + 100 = 140`).
        let bar_right_ndc = (140.0 / 1280.0) * 2.0 - 1.0;
        let max_glyph_x = verts
            .iter()
            .filter(|v| v.params[0] == 1.0)
            .map(|v| v.pos[0])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_glyph_x <= bar_right_ndc + 0.005,
            "Minimal.cfg (DigitWidth=0, IndicatorOffset=16) must keep L/C/R inside bar: max_x={max_glyph_x} > bar_right={bar_right_ndc}"
        );
    }

    #[test]
    fn tier3_gauger_font_name_selects_monospace_vs_proportional_and_bold() {
        // A5-O1-3 (`GaugerPlugin.dll!0x10003478`): retail `D3DXCreateFont` unconditionally passes
        // `FW_BOLD (700)` and `FIXED_PITCH (1)` regardless of `FontName`, and Steering digits
        // format with trailing space (`"%3d%s "`, `0x1006d454`).
        for name in ["Arial", "Courier New", "Consolas", "MS Gothic", "Arial Bold"] {
            let st = GaugerFontStyle::from_font_name(name);
            assert!(st.monospace, "{name} must resolve FIXED_PITCH monospace");
            assert!(st.bold, "{name} must resolve FW_BOLD");
        }

        let mut verts_prop = Vec::new();
        let mut inds_prop = Vec::new();
        let mut verts_mono = Vec::new();
        let mut inds_mono = Vec::new();
        let input = GaugerTelemetryInput {
            in_race: true,
            throttle: 0.75,
            steering: 0.50,
            rpm: 6200.0,
            speed_kmh: 120.0,
            ..Default::default()
        };
        let mut cfg_prop = GaugerConfig::default_for_yres(768);
        cfg_prop.font_name = "Arial".to_string();
        let mut cfg_mono = cfg_prop.clone();
        cfg_mono.font_name = "Courier New".to_string();
        let st_prop = GaugerOverlayState {
            enabled: true,
            test_mode: false,
            preset_name: "Arial".to_string(),
            config: cfg_prop,
        };
        let st_mono = GaugerOverlayState {
            enabled: true,
            test_mode: false,
            preset_name: "Courier".to_string(),
            config: cfg_mono,
        };
        {
            let mut b = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut verts_prop, &mut inds_prop);
            let w_i = b.text_mono_width("iiii", 1.2);
            let w_w = b.text_mono_width("WWWW", 1.2);
            assert!(
                (w_i - w_w).abs() < 1e-4,
                "monospace text_mono_width must assign identical cell width to 'i' and 'W': {w_i} vs {w_w}"
            );
            // Verify Steering trailing space shifts digits left by 1 monospace cell.
            let w_no_sp = b.text_mono_width(" 50 %", 1.2);
            let w_sp = b.text_mono_width(" 50 % ", 1.2);
            assert!(w_sp > w_no_sp + 1.0, "trailing space must widen Steering digits cell");
            emit_gauger_hud(&mut b, &st_prop, &input, 1280.0, 720.0);
        }
        {
            let mut b = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut verts_mono, &mut inds_mono);
            emit_gauger_hud(&mut b, &st_mono, &input, 1280.0, 720.0);
        }
        let prop_xs: Vec<f32> = verts_prop.iter().filter(|v| v.params[0] == 1.0).map(|v| v.pos[0]).collect();
        let mono_xs: Vec<f32> = verts_mono.iter().filter(|v| v.params[0] == 1.0).map(|v| v.pos[0]).collect();
        assert_eq!(
            prop_xs, mono_xs,
            "A5-O1-3: retail FW_BOLD | FIXED_PITCH must lay out Arial and Courier New identically"
        );

        // A5-R1-4 / A5-O2-3: Discriminate `"%3d%s "` trailing space across ALL 6 percentage channels
        // (`LockSlip`, `Steering`, `Throttle`, `Brake`, `HandBrake`, `Clutch`) directly on
        // `emit_gauger_hud` output! Compare foreground right edge against `num_left + digit_width * s`
        // (the true numeric right alignment edge, NOT `indicator_offset`): the trailing space must
        // keep `'%'` shifted strictly left of `num_right_edge` by ~1 monospace cell (`cell_w`).
        let mut cfg_base = GaugerConfig::default_for_yres(768);
        cfg_base.num_visible_gauges = 1;
        cfg_base.indicator_offset = 200.0;
        cfg_base.font_name = "Arial".to_string();

        let input_50 = GaugerTelemetryInput {
            in_race: true,
            throttle: 0.50,
            brake: 0.50,
            handbrake: 0.50,
            clutch: 0.50,
            steering: 0.50,
            lock_slip_raw: 1.50,
            ..Default::default()
        };
        let lay = compute_gauger_layout(&cfg_base, 1280.0, 720.0, true).expect("layout");
        let s = cfg_base.gauger_scale.clamp(0.1, 4.0);
        let text_scale = ((cfg_base.font_height.clamp(8, 48) as f32 * s) / 14.0).clamp(0.55, 3.0);
        let x0 = lay.panel_rect[0] + cfg_base.margin_left * s;
        let num_left = x0 + cfg_base.gauge_length * s;
        let num_right_edge = num_left + cfg_base.digit_width * s;

        let max_fg_right = |verts: &[crate::hud::HudVertex]| -> f32 {
            verts
                .iter()
                .filter(|v| v.params[0] == 1.0 && v.color[0] > 0.5)
                .map(|v| (v.pos[0] + 1.0) * 0.5 * 1280.0)
                .filter(|&px| px >= num_left)
                .fold(f32::NEG_INFINITY, f32::max)
        };

        let mut cell_w = 0.0f32;
        let mut steer_right = f32::NEG_INFINITY;
        for ch in [
            GaugerChannel::Steering,
            GaugerChannel::LockSlip,
            GaugerChannel::Throttle,
            GaugerChannel::Brake,
            GaugerChannel::HandBrake,
            GaugerChannel::Clutch,
        ] {
            let mut cfg_ch = cfg_base.clone();
            cfg_ch.positions = [-1; 16];
            cfg_ch.positions[ch as usize] = 0;
            let st_ch = GaugerOverlayState {
                enabled: true,
                test_mode: false,
                preset_name: format!("{ch:?}Only"),
                config: cfg_ch,
            };
            let (mut cv, mut ci) = (Vec::new(), Vec::new());
            {
                let mut b = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut cv, &mut ci);
                emit_gauger_hud(&mut b, &st_ch, &input_50, 1280.0, 720.0);
                if cell_w == 0.0 {
                    cell_w = b.text_mono_width(" ", text_scale);
                }
            }
            let r = max_fg_right(&cv);
            if ch == GaugerChannel::Steering {
                steer_right = r;
            }
            assert!(
                (r - steer_right).abs() < 0.5 && cell_w > 1.0,
                "A5-O2-3: {ch:?} must share retail '\"%3d%s \"' alignment with Steering (<0.5px, got {r:.2} vs {steer_right:.2})"
            );
            assert!(
                r <= num_right_edge - cell_w * 0.5 && r >= num_right_edge - cell_w * 2.0,
                "A5-O2-3: {ch:?} trailing space must keep '%' ~1 monospace cell left of digit_width edge ({r:.2} vs edge {num_right_edge:.2}, cell={cell_w:.2})"
            );
        }
    }

    #[test]
    fn a5_o6_5_gauger_time_matches_retail_independent_half_up_ms_and_floor_secs() {
        assert_eq!(format_gauger_time(0.0), "Time  00:00.000");
        assert_eq!(format_gauger_time(12.3445), "Time  00:12.345");
        assert_eq!(format_gauger_time(12.3455), "Time  00:12.346");
        // Retail `GaugerPlugin.dll!0x10004f00..0x10004f7b`: `ms` rounds half-up modulo 1000
        // independently of `floor(t) % 60` (`59.9999 -> "00:59.000"`).
        assert_eq!(format_gauger_time(59.9999), "Time  00:59.000");
        assert_eq!(format_gauger_time(60.0), "Time  01:00.000");
        assert_eq!(format_gauger_time(f32::NAN), "Time  00:00.000");
        // `A5-O7-4` (`GaugerPlugin.dll!0x10004ea0..0x10004ef7`): f64 promotion `x - floor(x) < 0.5`
        // keeps `0.49999997_f32 -> 0` and rounds negative half-integers toward `+inf` (`-1.5 -> -1`).
        assert_eq!(round_half_up_i32(0.499_999_97_f32), 0);
        assert_eq!(round_half_up_i32(0.5_f32), 1);
        assert_eq!(round_half_up_i32(-1.5_f32), -1);
        assert_eq!(round_half_up_i32(-1.51_f32), -2);

        // `R1-A5-3` (`GaugerPlugin.dll!0x10004b94 -> 0x100043c1..0x10004917`): reverse negative
        // wheel speed renders zero bar fill (fewer solid rects than +50 km/h) AND signed `-50`
        // (one extra glyph quad for the leading `-` sign compared to ` 50`).
        let mut cfg_spd = GaugerConfig {
            positions: [-1; 16],
            ..Default::default()
        };
        cfg_spd.positions[GaugerChannel::Speed as usize] = 0;
        let st_spd = GaugerOverlayState {
            enabled: true,
            test_mode: false,
            preset_name: "Spd".to_string(),
            config: cfg_spd,
        };
        let (mut v_neg, mut i_neg) = (Vec::new(), Vec::new());
        let (mut v_pos, mut i_pos) = (Vec::new(), Vec::new());
        let in_neg = GaugerTelemetryInput {
            speed_kmh: -50.0,
            in_race: true,
            ..Default::default()
        };
        let in_pos = GaugerTelemetryInput {
            speed_kmh: 50.0,
            in_race: true,
            ..Default::default()
        };
        {
            let mut b = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut v_neg, &mut i_neg);
            emit_gauger_hud(&mut b, &st_spd, &in_neg, 1280.0, 720.0);
        }
        {
            let mut b = crate::hud::HudBatch::new_for_test(1280.0, 720.0, &mut v_pos, &mut i_pos);
            emit_gauger_hud(&mut b, &st_spd, &in_pos, 1280.0, 720.0);
        }
        let neg_rects = v_neg.iter().filter(|v| v.params[0] == 0.0).count();
        let pos_rects = v_pos.iter().filter(|v| v.params[0] == 0.0).count();
        let neg_glyphs = v_neg.iter().filter(|v| v.params[0] == 1.0).count();
        let pos_glyphs = v_pos.iter().filter(|v| v.params[0] == 1.0).count();
        assert!(
            neg_rects < pos_rects,
            "R1-A5-3: negative reverse speed must render 0 bar fill vs +50 km/h (neg rects={neg_rects}, pos rects={pos_rects})"
        );
        assert!(
            neg_glyphs > pos_glyphs,
            "R1-A5-3: negative reverse speed must render signed `-50` (extra minus glyph vs ` 50`; neg glyphs={neg_glyphs}, pos glyphs={pos_glyphs})"
        );
    }
}
