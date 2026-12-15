//! Clean-room parser, serializer, and RSF style discovery for `GaugerPlugin` (v0.6 Beta).
//!
//! `GaugerPlugin.dll` renders a 2-column horizontal bar-graph + segmented shift-up LEDs + numeric
//! telemetry HUD (`ID3DXLine` + `ID3DXFont`). All 73 keys across 6 sections, binary defaults
//! (including `MaxWaterTemperature = 50.0` and `WaterGauge = 0xFF1133CC`), and `YRes` auto-scaling
//! are derived from `Plugins/GaugerPlugin.dll` (`0x10001ea9..0x100033b0`, descriptor table
//! `0x10051b68`).

use std::path::{Path, PathBuf};

use crate::{FormatError, Result};

/// The 16 telemetry channels rendered by `GaugerPlugin.dll` in exact binary slot order (`0..=15`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum GaugerChannel {
    ShiftUpLight = 0,
    Gear = 1,
    LockSlip = 2,
    BoostPressure = 3,
    WaterTemperature = 4,
    TotalTrip = 5,
    FromStart = 6,
    ToFinish = 7,
    Time = 8,
    Speed = 9,
    Revolutions = 10,
    Steering = 11,
    Throttle = 12,
    Brake = 13,
    HandBrake = 14,
    Clutch = 15,
}

impl GaugerChannel {
    pub const ALL: [Self; 16] = [
        Self::ShiftUpLight,
        Self::Gear,
        Self::LockSlip,
        Self::BoostPressure,
        Self::WaterTemperature,
        Self::TotalTrip,
        Self::FromStart,
        Self::ToFinish,
        Self::Time,
        Self::Speed,
        Self::Revolutions,
        Self::Steering,
        Self::Throttle,
        Self::Brake,
        Self::HandBrake,
        Self::Clutch,
    ];

    /// On-screen label drawn centered inside the gauge bar (`GaugerPlugin.dll` `0x1006d3fc..0x1006d45c`).
    #[must_use]
    pub const fn display_label(self) -> &'static str {
        match self {
            Self::ShiftUpLight => "ShiftUpLight",
            Self::Gear => "Gear",
            Self::LockSlip => "Lock / Slip",
            Self::BoostPressure => "Boost",
            Self::WaterTemperature => "Water",
            Self::TotalTrip => "Total Trip",
            Self::FromStart => "From Start",
            Self::ToFinish => "To Finish",
            Self::Time => "Time",
            Self::Speed => "Speed",
            Self::Revolutions => "Revolutions",
            Self::Steering => "Steering",
            Self::Throttle => "Throttle",
            Self::Brake => "Brake",
            Self::HandBrake => "HandBrake",
            Self::Clutch => "Clutch",
        }
    }

    /// `[Position]` INI key name.
    #[must_use]
    pub const fn position_key(self) -> &'static str {
        match self {
            Self::ShiftUpLight => "ShiftUpLight",
            Self::Gear => "Gear",
            Self::LockSlip => "LockSlip",
            Self::BoostPressure => "BoostPressure",
            Self::WaterTemperature => "WaterTemperature",
            Self::TotalTrip => "TotalTrip",
            Self::FromStart => "FromStart",
            Self::ToFinish => "ToFinish",
            Self::Time => "Time",
            Self::Speed => "Speed",
            Self::Revolutions => "Revolutions",
            Self::Steering => "Steering",
            Self::Throttle => "Throttle",
            Self::Brake => "Brake",
            Self::HandBrake => "HandBrake",
            Self::Clutch => "Clutch",
        }
    }
}

/// Complete 73-key, 6-section `Plugins/GaugerPlugin.cfg` configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct GaugerConfig {
    // [Misc] (5 keys)
    pub plugin_enable: bool,
    pub visible_in_races: bool,
    pub visible_in_replays: bool,
    pub font_name: String,
    pub font_height: i32,

    // [Gauge] (14 keys)
    pub use_mile_per_hour: bool,
    pub use_degree_fahrenheit: bool,
    pub use_absolute_pressure: bool,
    pub num_visible_gauges: i32,
    pub gauges_per_column: i32,
    pub number_shift_up_lights: i32,
    pub shift_up_light_skip: f32,
    pub min_rev_shift_up_light: f32,
    pub max_rev_shift_up_light: f32,
    pub max_revolutions: f32,
    pub max_speed: f32,
    pub min_boost_pressure: f32,
    /// Pascals (`150.0e3` = `150 kPa` default).
    pub max_boost_pressure: f32,
    /// Binary default `50.0` (doc `_jp.txt` notes `100.0`).
    pub max_water_temperature: f32,

    // [Position] (16 keys, indexed by `GaugerChannel as usize`; `< 0` hides channel)
    pub positions: [i32; 16],

    // [Dimension] (13 keys)
    pub gauger_scale: f32,
    pub gauger_layout_x: f32,
    pub gauger_layout_y: f32,
    pub margin_top: f32,
    pub margin_bottom: f32,
    pub margin_left: f32,
    pub margin_right: f32,
    pub gauge_width: f32,
    pub gauge_length: f32,
    pub gauge_skip: f32,
    pub digit_width: f32,
    pub indicator_offset: f32,
    pub intervening_space: f32,

    // [Color] (20 keys, `0xAARRGGBB`)
    pub background_color: u32,
    pub font_color: u32,
    pub gauge_background_color: u32,
    pub shift_up_light_back_color: u32,
    pub shift_up_light_color: u32,
    pub gear_gauge_color: u32,
    pub lock_slip_gauge_color: u32,
    pub boost_gauge_color: u32,
    /// Binary default `0xFF1133CC` (doc `_jp.txt` notes `0xFFCC1133`).
    pub water_gauge_color: u32,
    pub total_trip_color: u32,
    pub from_start_color: u32,
    pub to_finish_color: u32,
    pub time_color: u32,
    pub speed_gauge_color: u32,
    pub revolution_gauge_color: u32,
    pub steering_gauge_color: u32,
    pub throttle_gauge_color: u32,
    pub brake_gauge_color: u32,
    pub hand_brake_gauge_color: u32,
    pub clutch_gauge_color: u32,

    // [Window] (5 keys — standalone Window Version; preserved on round-trip)
    pub window_layout_x: i32,
    pub window_layout_y: i32,
    pub window_width: i32,
    pub window_height: i32,
    pub window_background_color: u32,

    /// Optional non-fatal parse warnings (e.g. duplicate non-negative slot indices).
    pub warnings: Vec<String>,
}

impl Default for GaugerConfig {
    fn default() -> Self {
        Self::default_for_yres(768)
    }
}

impl GaugerConfig {
    /// Builds binary-exact `GaugerPlugin.dll` defaults scaled for `y_res` (`0x100032b0`:
    /// `GaugerScale = YRes / 768.0`, `GaugerLayoutY = YRes - 188.0 * GaugerScale`).
    #[must_use]
    pub fn default_for_yres(y_res: u32) -> Self {
        let y = y_res.max(1) as f32;
        let scale = y / 768.0;
        let layout_y = y - 188.0 * scale;
        Self {
            plugin_enable: true,
            visible_in_races: true,
            visible_in_replays: true,
            font_name: "Arial".to_string(),
            font_height: 17,

            use_mile_per_hour: false,
            use_degree_fahrenheit: false,
            use_absolute_pressure: false,
            num_visible_gauges: -1,
            gauges_per_column: 8,
            number_shift_up_lights: 5,
            shift_up_light_skip: 4.0,
            min_rev_shift_up_light: 4000.0,
            max_rev_shift_up_light: 6000.0,
            max_revolutions: 8000.0,
            max_speed: 200.0,
            min_boost_pressure: 0.0,
            max_boost_pressure: 150.0e3,
            max_water_temperature: 50.0,

            positions: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],

            gauger_scale: scale,
            gauger_layout_x: 30.0,
            gauger_layout_y: layout_y,
            margin_top: 10.0,
            margin_bottom: 10.0,
            margin_left: 10.0,
            margin_right: 10.0,
            gauge_width: 16.0,
            gauge_length: 100.0,
            gauge_skip: 4.0,
            digit_width: 70.0,
            indicator_offset: 55.0,
            intervening_space: 10.0,

            background_color: 0x4400_0000,
            font_color: 0xFFFF_FFFF,
            gauge_background_color: 0x33FF_FFFF,
            shift_up_light_back_color: 0xFF11_33CC,
            shift_up_light_color: 0xFFCC_1133,
            gear_gauge_color: 0xFF11_CC33,
            lock_slip_gauge_color: 0xFFCC_1133,
            boost_gauge_color: 0xFF11_CC33,
            water_gauge_color: 0xFF11_33CC,
            total_trip_color: 0x0000_0000,
            from_start_color: 0x0000_0000,
            to_finish_color: 0x0000_0000,
            time_color: 0x0000_0000,
            speed_gauge_color: 0xFF11_33CC,
            revolution_gauge_color: 0xFF11_CC33,
            steering_gauge_color: 0xFF11_33CC,
            throttle_gauge_color: 0xFF11_CC33,
            brake_gauge_color: 0xFFCC_1133,
            hand_brake_gauge_color: 0xFFCC_1133,
            clutch_gauge_color: 0xFF11_CC33,

            window_layout_x: 44,
            window_layout_y: 66,
            window_width: 420,
            window_height: 240,
            window_background_color: 0x6688_AAEE,

            warnings: Vec::new(),
        }
    }

    /// Returns the `[Color]` ARGB (`0xAARRGGBB`) for `channel`.
    #[must_use]
    pub const fn channel_color(&self, channel: GaugerChannel) -> u32 {
        match channel {
            GaugerChannel::ShiftUpLight => self.shift_up_light_color,
            GaugerChannel::Gear => self.gear_gauge_color,
            GaugerChannel::LockSlip => self.lock_slip_gauge_color,
            GaugerChannel::BoostPressure => self.boost_gauge_color,
            GaugerChannel::WaterTemperature => self.water_gauge_color,
            GaugerChannel::TotalTrip => self.total_trip_color,
            GaugerChannel::FromStart => self.from_start_color,
            GaugerChannel::ToFinish => self.to_finish_color,
            GaugerChannel::Time => self.time_color,
            GaugerChannel::Speed => self.speed_gauge_color,
            GaugerChannel::Revolutions => self.revolution_gauge_color,
            GaugerChannel::Steering => self.steering_gauge_color,
            GaugerChannel::Throttle => self.throttle_gauge_color,
            GaugerChannel::Brake => self.brake_gauge_color,
            GaugerChannel::HandBrake => self.hand_brake_gauge_color,
            GaugerChannel::Clutch => self.clutch_gauge_color,
        }
    }

    /// Parses raw bytes (UTF-8 or Shift-JIS/CP932 comments) into a `GaugerConfig`.
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        Self::parse_bytes_with_yres(bytes, 768)
    }

    /// Parses raw bytes starting from `default_for_yres(y_res)`.
    pub fn parse_bytes_with_yres(bytes: &[u8], y_res: u32) -> Result<Self> {
        let mut cfg = Self::default_for_yres(y_res);
        let mut section = String::new();
        let bytes = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);

        for (idx, raw_line) in bytes.split(|&b| b == b'\n').enumerate() {
            let line_no = idx + 1;
            let no_cr = raw_line.strip_suffix(b"\r").unwrap_or(raw_line);
            // Strip `;` comments at the raw byte level so Shift-JIS/CP932 comments never fail UTF-8.
            let code_bytes = match no_cr.iter().position(|&b| b == b';') {
                Some(pos) => &no_cr[..pos],
                None => no_cr,
            };
            let trimmed = String::from_utf8_lossy(code_bytes);
            let line = trimmed.trim();
            if line.is_empty() {
                continue;
            }
            if let Some(sec) = line.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
                section = sec.trim().to_ascii_lowercase();
                continue;
            }
            let Some((raw_k, raw_v)) = line.split_once('=') else {
                continue;
            };
            let key = raw_k.trim();
            let val = raw_v.trim();
            if key.eq_ignore_ascii_case("StyleName") {
                // RSF launcher metadata key present in `Controls - Transparent.cfg`.
                continue;
            }
            cfg.apply_key_value(&section, key, val, line_no)?;
        }

        // Check duplicate non-negative position slots matching `GaugerPlugin.dll`.
        let mut seen = [false; 64];
        for ch in GaugerChannel::ALL {
            let pos = cfg.positions[ch as usize];
            if pos >= 0 && (pos as usize) < seen.len() {
                if seen[pos as usize] {
                    cfg.warnings.push(format!(
                        "duplicate Gauger position slot {pos} on {}",
                        ch.position_key()
                    ));
                } else {
                    seen[pos as usize] = true;
                }
            }
        }

        Ok(cfg)
    }

    pub fn parse_str(text: &str) -> Result<Self> {
        Self::parse_bytes(text.as_bytes())
    }

    pub fn load_from_path(path: &Path) -> Result<Self> {
        let bytes = std::fs::read(path)?;
        Self::parse_bytes(&bytes)
    }

    fn apply_key_value(
        &mut self,
        section: &str,
        key: &str,
        val: &str,
        line: usize,
    ) -> Result<()> {
        let k_low = key.to_ascii_lowercase();
        match section {
            "misc" => match k_low.as_str() {
                "pluginenable" => self.plugin_enable = parse_gauger_bool(val, line)?,
                "visibleinraces" => self.visible_in_races = parse_gauger_bool(val, line)?,
                "visibleinreplays" => self.visible_in_replays = parse_gauger_bool(val, line)?,
                "fontname" => {
                    // Exact `GaugerPlugin.dll!0x1000214f..0x100021fb` (`A1-O1-6`, `REG-A1-2`):
                    // trims whitespace, rejects empty string with `E_ABORT`, otherwise copies verbatim.
                    if val.is_empty() {
                        return Err(FormatError::Syntax {
                            format: "GaugerPlugin.cfg",
                            line,
                            detail: "empty string value for FontName".to_string(),
                        });
                    }
                    self.font_name = val.to_string();
                }
                "fontheight" => self.font_height = parse_gauger_i32(val, line)?,
                _ => {}
            },
            "gauge" => match k_low.as_str() {
                "usemileperhour" => self.use_mile_per_hour = parse_gauger_bool(val, line)?,
                "usedegreefahrenheit" => {
                    self.use_degree_fahrenheit = parse_gauger_bool(val, line)?;
                }
                "useabsolutepressure" => {
                    self.use_absolute_pressure = parse_gauger_bool(val, line)?;
                }
                "numvisiblegauges" => self.num_visible_gauges = parse_gauger_i32(val, line)?,
                "gaugespercolumn" => self.gauges_per_column = parse_gauger_i32(val, line)?,
                "numbershiftuplights" => {
                    self.number_shift_up_lights = parse_gauger_i32(val, line)?;
                }
                "shiftuplightskip" => self.shift_up_light_skip = parse_gauger_f32(val, line)?,
                "minrevshiftuplight" => {
                    self.min_rev_shift_up_light = parse_gauger_f32(val, line)?;
                }
                "maxrevshiftuplight" => {
                    self.max_rev_shift_up_light = parse_gauger_f32(val, line)?;
                }
                "maxrevolutions" => self.max_revolutions = parse_gauger_f32(val, line)?,
                "maxspeed" => self.max_speed = parse_gauger_f32(val, line)?,
                "minboostpressure" => self.min_boost_pressure = parse_gauger_f32(val, line)?,
                "maxboostpressure" => self.max_boost_pressure = parse_gauger_f32(val, line)?,
                "maxwatertemperature" => {
                    self.max_water_temperature = parse_gauger_f32(val, line)?;
                }
                _ => {}
            },
            "position" => {
                for ch in GaugerChannel::ALL {
                    if ch.position_key().eq_ignore_ascii_case(key) {
                        self.positions[ch as usize] = parse_gauger_i32(val, line)?;
                        break;
                    }
                }
            }
            "dimension" => match k_low.as_str() {
                "gaugerscale" => self.gauger_scale = parse_gauger_f32(val, line)?,
                "gaugerlayoutx" => self.gauger_layout_x = parse_gauger_f32(val, line)?,
                "gaugerlayouty" => self.gauger_layout_y = parse_gauger_f32(val, line)?,
                "margintop" => self.margin_top = parse_gauger_f32(val, line)?,
                "marginbottom" => self.margin_bottom = parse_gauger_f32(val, line)?,
                "marginleft" => self.margin_left = parse_gauger_f32(val, line)?,
                "marginright" => self.margin_right = parse_gauger_f32(val, line)?,
                "gaugewidth" => self.gauge_width = parse_gauger_f32(val, line)?,
                "gaugelength" => self.gauge_length = parse_gauger_f32(val, line)?,
                "gaugeskip" => self.gauge_skip = parse_gauger_f32(val, line)?,
                "digitwidth" => self.digit_width = parse_gauger_f32(val, line)?,
                "indicatoroffset" => self.indicator_offset = parse_gauger_f32(val, line)?,
                "interveningspace" => self.intervening_space = parse_gauger_f32(val, line)?,
                _ => {}
            },
            "color" => match k_low.as_str() {
                "background" => self.background_color = parse_gauger_color(val, line)?,
                "font" => self.font_color = parse_gauger_color(val, line)?,
                "gaugebackground" => self.gauge_background_color = parse_gauger_color(val, line)?,
                "shiftuplightback" => {
                    self.shift_up_light_back_color = parse_gauger_color(val, line)?;
                }
                "shiftuplight" => self.shift_up_light_color = parse_gauger_color(val, line)?,
                "geargauge" => self.gear_gauge_color = parse_gauger_color(val, line)?,
                "lockslipgauge" => self.lock_slip_gauge_color = parse_gauger_color(val, line)?,
                "boostgauge" => self.boost_gauge_color = parse_gauger_color(val, line)?,
                "watergauge" => self.water_gauge_color = parse_gauger_color(val, line)?,
                "totaltrip" => self.total_trip_color = parse_gauger_color(val, line)?,
                "fromstart" => self.from_start_color = parse_gauger_color(val, line)?,
                "tofinish" => self.to_finish_color = parse_gauger_color(val, line)?,
                "time" => self.time_color = parse_gauger_color(val, line)?,
                "speedgauge" => self.speed_gauge_color = parse_gauger_color(val, line)?,
                "revolutiongauge" => {
                    self.revolution_gauge_color = parse_gauger_color(val, line)?;
                }
                "steeringgauge" => self.steering_gauge_color = parse_gauger_color(val, line)?,
                "throttlegauge" => self.throttle_gauge_color = parse_gauger_color(val, line)?,
                "brakegauge" => self.brake_gauge_color = parse_gauger_color(val, line)?,
                "handbrakegauge" => {
                    self.hand_brake_gauge_color = parse_gauger_color(val, line)?;
                }
                "clutchgauge" => self.clutch_gauge_color = parse_gauger_color(val, line)?,
                _ => {}
            },
            "window" => match k_low.as_str() {
                "windowlayoutx" => self.window_layout_x = parse_gauger_i32(val, line)?,
                "windowlayouty" => self.window_layout_y = parse_gauger_i32(val, line)?,
                "windowwidth" => self.window_width = parse_gauger_i32(val, line)?,
                "windowheight" => self.window_height = parse_gauger_i32(val, line)?,
                "background" => self.window_background_color = parse_gauger_color(val, line)?,
                _ => {}
            },
            _ => {}
        }
        Ok(())
    }

    /// Serializes all 73 keys across all 6 sections to deterministic `GaugerPlugin.cfg` text.
    #[must_use]
    pub fn to_cfg(&self) -> String {
        use std::fmt::Write;
        let mut out = String::with_capacity(2048);
        let _ = writeln!(out, "[Misc]");
        let _ = writeln!(out, "PluginEnable        = {}", self.plugin_enable);
        let _ = writeln!(out, "VisibleInRaces      = {}", self.visible_in_races);
        let _ = writeln!(out, "VisibleInReplays    = {}", self.visible_in_replays);
        let _ = writeln!(out, "FontName            = {}", self.font_name);
        let _ = writeln!(out, "FontHeight          = {}", self.font_height);
        let _ = writeln!(out, "\n[Gauge]");
        let _ = writeln!(out, "UseMilePerHour      = {}", self.use_mile_per_hour);
        let _ = writeln!(out, "UseDegreeFahrenheit = {}", self.use_degree_fahrenheit);
        let _ = writeln!(out, "UseAbsolutePressure = {}", self.use_absolute_pressure);
        let _ = writeln!(out, "NumVisibleGauges    = {}", self.num_visible_gauges);
        let _ = writeln!(out, "GaugesPerColumn     = {}", self.gauges_per_column);
        let _ = writeln!(out, "NumberShiftUpLights = {}", self.number_shift_up_lights);
        let _ = writeln!(out, "ShiftUpLightSkip    = {:.3}", self.shift_up_light_skip);
        let _ = writeln!(out, "MinRevShiftUpLight  = {:.3}", self.min_rev_shift_up_light);
        let _ = writeln!(out, "MaxRevShiftUpLight  = {:.3}", self.max_rev_shift_up_light);
        let _ = writeln!(out, "MaxRevolutions      = {:.3}", self.max_revolutions);
        let _ = writeln!(out, "MaxSpeed            = {:.3}", self.max_speed);
        let _ = writeln!(out, "MinBoostPressure    = {:.3}", self.min_boost_pressure);
        let _ = writeln!(out, "MaxBoostPressure    = {:.3}", self.max_boost_pressure);
        let _ = writeln!(out, "MaxWaterTemperature = {:.3}", self.max_water_temperature);
        let _ = writeln!(out, "\n[Position]");
        for ch in GaugerChannel::ALL {
            let _ = writeln!(
                out,
                "{:<20}= {}",
                ch.position_key(),
                self.positions[ch as usize]
            );
        }
        let _ = writeln!(out, "\n[Dimension]");
        let _ = writeln!(out, "GaugerScale         = {:.5}", self.gauger_scale);
        let _ = writeln!(out, "GaugerLayoutX       = {:.3}", self.gauger_layout_x);
        let _ = writeln!(out, "GaugerLayoutY       = {:.3}", self.gauger_layout_y);
        let _ = writeln!(out, "MarginTop           = {:.3}", self.margin_top);
        let _ = writeln!(out, "MarginBottom        = {:.3}", self.margin_bottom);
        let _ = writeln!(out, "MarginLeft          = {:.3}", self.margin_left);
        let _ = writeln!(out, "MarginRight         = {:.3}", self.margin_right);
        let _ = writeln!(out, "GaugeWidth          = {:.3}", self.gauge_width);
        let _ = writeln!(out, "GaugeLength         = {:.3}", self.gauge_length);
        let _ = writeln!(out, "GaugeSkip           = {:.3}", self.gauge_skip);
        let _ = writeln!(out, "DigitWidth          = {:.3}", self.digit_width);
        let _ = writeln!(out, "IndicatorOffset     = {:.3}", self.indicator_offset);
        let _ = writeln!(out, "InterveningSpace    = {:.3}", self.intervening_space);
        let _ = writeln!(out, "\n[Color]");
        let _ = writeln!(out, "Background          = 0x{:08X}", self.background_color);
        let _ = writeln!(out, "Font                = 0x{:08X}", self.font_color);
        let _ = writeln!(out, "GaugeBackground     = 0x{:08X}", self.gauge_background_color);
        let _ = writeln!(out, "ShiftUpLightBack    = 0x{:08X}", self.shift_up_light_back_color);
        let _ = writeln!(out, "ShiftUpLight        = 0x{:08X}", self.shift_up_light_color);
        let _ = writeln!(out, "GearGauge           = 0x{:08X}", self.gear_gauge_color);
        let _ = writeln!(out, "LockSlipGauge       = 0x{:08X}", self.lock_slip_gauge_color);
        let _ = writeln!(out, "BoostGauge          = 0x{:08X}", self.boost_gauge_color);
        let _ = writeln!(out, "WaterGauge          = 0x{:08X}", self.water_gauge_color);
        let _ = writeln!(out, "TotalTrip           = 0x{:08X}", self.total_trip_color);
        let _ = writeln!(out, "FromStart           = 0x{:08X}", self.from_start_color);
        let _ = writeln!(out, "ToFinish            = 0x{:08X}", self.to_finish_color);
        let _ = writeln!(out, "Time                = 0x{:08X}", self.time_color);
        let _ = writeln!(out, "SpeedGauge          = 0x{:08X}", self.speed_gauge_color);
        let _ = writeln!(out, "RevolutionGauge     = 0x{:08X}", self.revolution_gauge_color);
        let _ = writeln!(out, "SteeringGauge       = 0x{:08X}", self.steering_gauge_color);
        let _ = writeln!(out, "ThrottleGauge       = 0x{:08X}", self.throttle_gauge_color);
        let _ = writeln!(out, "BrakeGauge          = 0x{:08X}", self.brake_gauge_color);
        let _ = writeln!(out, "HandBrakeGauge      = 0x{:08X}", self.hand_brake_gauge_color);
        let _ = writeln!(out, "ClutchGauge         = 0x{:08X}", self.clutch_gauge_color);
        let _ = writeln!(out, "\n[Window]");
        let _ = writeln!(out, "WindowLayoutX       = {}", self.window_layout_x);
        let _ = writeln!(out, "WindowLayoutY       = {}", self.window_layout_y);
        let _ = writeln!(out, "WindowWidth         = {}", self.window_width);
        let _ = writeln!(out, "WindowHeight        = {}", self.window_height);
        let _ = writeln!(out, "Background          = 0x{:08X}", self.window_background_color);
        out
    }
}

/// Discovered `GaugerPlugin` configuration file or RSF `GaugerStyles/*.cfg` preset.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GaugerPresetEntry {
    pub name: String,
    pub path: PathBuf,
}

/// Discovers `Plugins/GaugerPlugin.cfg` (if present) and all `rsf_launcher/Dashboards/GaugerStyles/*.cfg`
/// presets in deterministic sorted order.
#[must_use]
pub fn discover_gauger_presets(game_root: &Path) -> Vec<GaugerPresetEntry> {
    let mut out = Vec::new();
    if let Some(plugin_cfg) =
        crate::vfs::resolve_path_ci(game_root, "Plugins/GaugerPlugin.cfg").filter(|p| p.is_file())
    {
        out.push(GaugerPresetEntry {
            name: "Plugins/GaugerPlugin.cfg".to_string(),
            path: plugin_cfg,
        });
    }
    if let Some(styles_dir) =
        crate::vfs::resolve_path_ci(game_root, "rsf_launcher/Dashboards/GaugerStyles")
        && let Ok(rd) = std::fs::read_dir(styles_dir)
    {
        let mut entries: Vec<GaugerPresetEntry> = rd
            .flatten()
            .filter_map(|e| {
                let p = e.path();
                if p.is_file()
                    && p.extension()
                        .and_then(|s| s.to_str())
                        .is_some_and(|ext| ext.eq_ignore_ascii_case("cfg"))
                {
                    let name = p
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or("Preset")
                        .to_string();
                    Some(GaugerPresetEntry { name, path: p })
                } else {
                    None
                }
            })
            .collect();
        entries.sort_by(|a, b| a.name.cmp(&b.name));
        out.extend(entries);
    }
    out
}

fn parse_gauger_bool(val: &str, line: usize) -> Result<bool> {
    match val.to_ascii_lowercase().as_str() {
        "true" | "yes" | "1" => Ok(true),
        "false" | "no" | "0" => Ok(false),
        _ => Err(FormatError::Syntax {
            format: "GaugerPlugin.cfg",
            line,
            detail: format!("invalid boolean '{val}' (expected true/yes/1 or false/no/0)"),
        }),
    }
}

/// Exact `GaugerPlugin.dll!0x10002101..0x1000214a` (`A1-O1-6`): base-10 `strtol` that rejects
/// `i32::MAX` (`0x7fffffff`) and `i32::MIN` (`0x80000000`) as overflow sentinels (`E_ABORT`).
fn parse_gauger_i32(val: &str, line: usize) -> Result<i32> {
    let v = val.parse::<i32>().map_err(|_| FormatError::Syntax {
        format: "GaugerPlugin.cfg",
        line,
        detail: format!("invalid integer '{val}'"),
    })?;
    if v == i32::MAX || v == i32::MIN {
        return Err(FormatError::Syntax {
            format: "GaugerPlugin.cfg",
            line,
            detail: format!("out-of-range integer '{val}'"),
        });
    }
    Ok(v)
}

/// Exact `GaugerPlugin.dll!0x10002096..0x100020f9` (`A1-O1-6`, `REG-A1-1`): `strtod` requiring
/// finite strict `|v| < FLT_MAX` (`fcom [FLT_MAX]`, `C0 == 1`) and (`v == 0.0 || |v| > FLT_MIN`,
/// `fcomp [FLT_MIN]`, `C3|C0 == 0`), rejecting exact endpoints and non-zero `f32` subnormals with `E_ABORT`.
fn parse_gauger_f32(val: &str, line: usize) -> Result<f32> {
    let d = val.parse::<f64>().map_err(|_| FormatError::Syntax {
        format: "GaugerPlugin.cfg",
        line,
        detail: format!("invalid float '{val}'"),
    })?;
    let abs_d = d.abs();
    if !d.is_finite()
        || abs_d >= f64::from(f32::MAX)
        || (d != 0.0 && abs_d <= f64::from(f32::MIN_POSITIVE))
    {
        return Err(FormatError::Syntax {
            format: "GaugerPlugin.cfg",
            line,
            detail: format!("out-of-range or subnormal float '{val}'"),
        });
    }
    Ok(d as f32)
}

fn parse_gauger_color(val: &str, line: usize) -> Result<u32> {
    let hex = val
        .strip_prefix("0x")
        .or_else(|| val.strip_prefix("0X"))
        .unwrap_or(val);
    u32::from_str_radix(hex, 16).map_err(|_| FormatError::Syntax {
        format: "GaugerPlugin.cfg",
        line,
        detail: format!("invalid hex ARGB color '{val}'"),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gauger_defaults_scale_by_yres_and_match_binary_constants() {
        let d768 = GaugerConfig::default_for_yres(768);
        assert!((d768.gauger_scale - 1.0).abs() < 1e-6);
        assert!((d768.gauger_layout_y - 580.0).abs() < 1e-4);
        assert!((d768.max_boost_pressure - 150_000.0).abs() < 1e-3);
        assert!((d768.max_water_temperature - 50.0).abs() < 1e-6);
        assert_eq!(d768.water_gauge_color, 0xFF11_33CC);
        assert_eq!(d768.clutch_gauge_color, 0xFF11_CC33);
        assert_eq!(GaugerChannel::HandBrake.display_label(), "HandBrake");

        let d1080 = GaugerConfig::default_for_yres(1080);
        assert!((d1080.gauger_scale - (1080.0 / 768.0)).abs() < 1e-5);
        assert!((d1080.gauger_layout_y - (1080.0 - 188.0 * (1080.0 / 768.0))).abs() < 1e-3);
    }

    #[test]
    fn gauger_parses_cp932_comments_scientific_floats_bools_and_roundtrips() {
        // Synthetic Shift-JIS comment bytes (`0x82 0xA0` = 'あ') after `;` must never fail UTF-8.
        let mut raw = Vec::new();
        raw.extend_from_slice(b"[Misc]\nPluginEnable = yes ; ");
        raw.extend_from_slice(&[0x82, 0xA0, 0x82, 0xA2]);
        raw.extend_from_slice(
            b"\nVisibleInRaces = 1\nVisibleInReplays = no\nFontName = Consolas\nFontHeight = 18\n\
            [Gauge]\nMaxBoostPressure = 150.0e3\nUseMilePerHour = 1\nGaugesPerColumn = 2\n\
            [Position]\nShiftUpLight = 0\nGear = 0\n\
            [Color]\nBackground = 0x00000000\nWaterGauge = 0xFFCC1133\n",
        );
        let parsed = GaugerConfig::parse_bytes(&raw).expect("parse CP932-commented cfg");
        assert!(parsed.plugin_enable);
        assert!(parsed.visible_in_races);
        assert!(!parsed.visible_in_replays);
        assert_eq!(parsed.font_name, "Consolas");
        assert!(parsed.use_mile_per_hour);
        assert!((parsed.max_boost_pressure - 150_000.0).abs() < 1e-3);
        assert_eq!(parsed.background_color, 0x0000_0000);
        assert_eq!(parsed.water_gauge_color, 0xFFCC_1133);
        assert_eq!(parsed.warnings.len(), 1, "duplicate slot 0 must emit warning");

        // Invalid bool is rejected cleanly.
        assert!(GaugerConfig::parse_str("[Misc]\nPluginEnable = maybe\n").is_err());

        // Round-trip preserves all 73 keys.
        let mut clean = parsed.clone();
        clean.positions[GaugerChannel::Gear as usize] = 1;
        clean.warnings.clear();
        let cfg_text = clean.to_cfg();
        let reparsed = GaugerConfig::parse_str(&cfg_text).expect("reparse");
        assert_eq!(clean, reparsed);
    }

    #[test]
    fn gauger_parses_all_shipped_rsf_presets_and_jp_doc_if_present() {
        let game_root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        if !game_root.is_dir() {
            return;
        }
        let presets = discover_gauger_presets(&game_root);
        assert!(
            presets.len() >= 8,
            "expected all 8 shipped GaugerStyles presets, found {}",
            presets.len()
        );
        for p in &presets {
            let cfg = GaugerConfig::load_from_path(&p.path)
                .unwrap_or_else(|e| panic!("failed to parse preset {}: {e}", p.name));
            assert!(cfg.gauges_per_column >= 1, "preset {}", p.name);
            assert!(cfg.gauger_scale > 0.0, "preset {}", p.name);
        }
        let jp_cfg = game_root.join("Plugins/GaugerPlugin/Gauger.cfg _jp.txt");
        if jp_cfg.is_file() {
            let parsed_jp =
                GaugerConfig::load_from_path(&jp_cfg).expect("parse CP932 Gauger.cfg _jp.txt");
            assert!((parsed_jp.max_water_temperature - 100.0).abs() < 1e-3);
            assert_eq!(parsed_jp.water_gauge_color, 0xFFCC_1133);
        }
    }
}
