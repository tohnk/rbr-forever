//! Parsers for RBR's resolution-scaled Digidash & Minidash HUD layout files
//! (`Misc/digidash_*.ini`, `Misc/minidash_*.ini`) and LocoMotion driver animation config
//! (`Misc/LM_Driver.ini`).
//!
//! Independently derived from:
//! - `RichardBurnsRally_SSE.exe!0x00577840` (`HUD::LoadDigidashLayout` — retail loads
//!   `<800 -> 640`, `<1024 -> 800`, `<1280 -> 1024`, `>=1280 -> 1280` [scaling `hud_pos` at
//!   `0x578b8b` when `width > 1601`, never directly opening `digidash_1600.ini`]; shipped
//!   `digidash_1600.ini`/`minidash_1600.ini` are still supported via `dash_resolution_bucket`
//!   with `1280` fallback; `$` sentinel truncation, `;` line comments, reverse-ordered 28-segment rev bar)
//! - `RichardBurnsRally_SSE.exe!0x00575ea0` (`HUD::ParseMinidashLayout`)
//! - `RichardBurnsRally_SSE.exe!0x00594820` (`DIGIDASH` / `MINIMAL` / `DIGIDASH_SZ` options)
//! - `LocoMotion.dll!0x1001ea00` (`CLM_CharacterDriver::LoadDriverIni`, `Misc\LM_Driver.ini`)

use std::fs;
use std::path::Path;

use crate::ini::IniDoc;
use crate::{FormatError, Result};

/// Parsed layout from `Misc/digidash_{640,800,1024,1280,1600}.ini` (`RBR!0x00577840`).
///
/// Coordinates inside the `.ini` are authored in the digidash texture's virtual coordinate space
/// (`~384 × 280` pixels) relative to `hud_pos` and scaled into `hud_size`.
///
/// Provenance: rbr_sse_non4gb:0x00577840, rbr_sse_non4gb:0x00594820
#[derive(Debug, Clone, PartialEq)]
pub struct DigidashLayout {
    pub hud_pos: [i32; 2],
    pub hud_size: [i32; 2],
    /// Gear glyph X coordinates for `[R, N, 1, 2, 3, 4, 5, 6, Backlight]`.
    pub gear_x: [i32; 9],
    /// Gear glyph Y coordinates for `[R, N, 1, 2, 3, 4, 5, 6, Backlight]`.
    pub gear_y: [i32; 9],
    /// 28 curved-arc tachometer LED positions ordered LOW RPM (`[0]`) -> HIGH RPM (`[27]`).
    /// Note: the `.ini` file stores these in reverse (`last first`), and `RBR!0x00577840` fills
    /// the array backwards (`piVar9 = piVar9 - 1`), which we mirror here.
    pub rev_led_pos: [[i32; 2]; 28],
    /// 9 turbo boost bar X positions (entries `>= 450` are marked offscreen in the `.ini`).
    pub turbo_x: [i32; 9],
    /// 9 turbo boost bar Y positions.
    pub turbo_y: [i32; 9],
    pub speed_pos: [i32; 2],
    pub dist1_pos: [i32; 2],
    pub dist2_pos: [i32; 2],
    pub engine_temp_pos: [i32; 2],
    /// 6 warning lamp positions `[oil/water, radiator, electrical, gearbox, turbo, brake/damage]`.
    pub warning_pos: [[i32; 2]; 6],
    pub speed_label_pos: [i32; 2],
    pub turbo_label_pos: [i32; 2],
    pub temp_label_pos: [i32; 2],
    pub dist_label_pos: [[i32; 2]; 3],
    pub rpm_label_pos: [i32; 2],
    /// Positions for RPM scale numbers `1..=8` (×1000).
    pub rpm_number_pos: [[i32; 2]; 8],
    /// 2 shift-light gear-change indicator positions along the top bezel.
    pub shift_led_pos: [[i32; 2]; 2],
    pub alpha_bg: f32,
    pub alpha_unlit: f32,
    pub alpha_lit: f32,
    pub x1000_label_pos: [i32; 2],
}

impl DigidashLayout {
    /// Parses a `digidash_*.ini` text payload matching `RBR!0x00577840`.
    ///
    /// Strips `;` comments, truncates at `$`, and reads the exact token sequence.
    ///
    /// Provenance: rbr_sse_non4gb:0x00577840
    pub fn parse(text: &str) -> Result<Self> {
        let toks = tokenize_dash_ini(text);
        let mut cur = TokenCursor::new(&toks, "digidash");

        let hud_pos = [cur.next_i32()?, cur.next_i32()?];
        let hud_size = [cur.next_i32()?, cur.next_i32()?];

        let mut gear_x = [0i32; 9];
        for slot in &mut gear_x {
            *slot = cur.next_i32()?;
        }
        let mut gear_y = [0i32; 9];
        for slot in &mut gear_y {
            *slot = cur.next_i32()?;
        }

        // File lists revmeter LEDs in reverse (highest RPM first -> lowest RPM last);
        // RBR!0x00577840 writes backwards from index 27 down to 0 so index 0 is lowest RPM.
        let mut rev_led_pos = [[0i32; 2]; 28];
        for i in (0..28).rev() {
            let x = cur.next_i32()?;
            let y = cur.next_i32()?;
            rev_led_pos[i] = [x, y];
        }

        let mut turbo_x = [0i32; 9];
        for slot in &mut turbo_x {
            *slot = cur.next_i32()?;
        }
        let mut turbo_y = [0i32; 9];
        for slot in &mut turbo_y {
            *slot = cur.next_i32()?;
        }

        let speed_pos = [cur.next_i32()?, cur.next_i32()?];
        let dist1_pos = [cur.next_i32()?, cur.next_i32()?];
        let dist2_pos = [cur.next_i32()?, cur.next_i32()?];
        let engine_temp_pos = [cur.next_i32()?, cur.next_i32()?];

        let mut warning_pos = [[0i32; 2]; 6];
        for slot in &mut warning_pos {
            *slot = [cur.next_i32()?, cur.next_i32()?];
        }

        let speed_label_pos = [cur.next_i32()?, cur.next_i32()?];
        let turbo_label_pos = [cur.next_i32()?, cur.next_i32()?];
        let temp_label_pos = [cur.next_i32()?, cur.next_i32()?];
        let dist_label_pos = [
            [cur.next_i32()?, cur.next_i32()?],
            [cur.next_i32()?, cur.next_i32()?],
            [cur.next_i32()?, cur.next_i32()?],
        ];
        let rpm_label_pos = [cur.next_i32()?, cur.next_i32()?];

        let mut rpm_number_pos = [[0i32; 2]; 8];
        for slot in &mut rpm_number_pos {
            *slot = [cur.next_i32()?, cur.next_i32()?];
        }

        let shift_led_pos = [
            [cur.next_i32()?, cur.next_i32()?],
            [cur.next_i32()?, cur.next_i32()?],
        ];

        let alpha_bg = cur.next_f32()?;
        let alpha_unlit = cur.next_f32()?;
        let alpha_lit = cur.next_f32()?;

        let x1000_label_pos = [cur.next_i32()?, cur.next_i32()?];

        Ok(Self {
            hud_pos,
            hud_size,
            gear_x,
            gear_y,
            rev_led_pos,
            turbo_x,
            turbo_y,
            speed_pos,
            dist1_pos,
            dist2_pos,
            engine_temp_pos,
            warning_pos,
            speed_label_pos,
            turbo_label_pos,
            temp_label_pos,
            dist_label_pos,
            rpm_label_pos,
            rpm_number_pos,
            shift_led_pos,
            alpha_bg,
            alpha_unlit,
            alpha_lit,
            x1000_label_pos,
        })
    }

    /// Returns the number of visible (on-screen) turbo segments (`x < 450`).
    #[must_use]
    pub fn visible_turbo_count(&self) -> usize {
        self.turbo_x.iter().filter(|&&x| (0..450).contains(&x)).count()
    }

    /// Returns the authentic 1280-width default layout (used if `misc.rbz` is absent).
    #[must_use]
    pub fn default_1280() -> Self {
        Self::parse(DEFAULT_DIGIDASH_1280).expect("embedded digidash_1280 layout is valid")
    }
}

/// Parsed layout from `Misc/minidash_{640,800,1024,1280,1600}.ini` (`RBR!0x00575ea0`).
///
/// Provenance: rbr_sse_non4gb:0x00575ea0, rbr_sse_non4gb:0x00577840
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MinidashLayout {
    pub hud_pos: [i32; 2],
    pub hud_size: [i32; 2],
    pub gear_x: [i32; 9],
    pub gear_y: [i32; 9],
    pub speed_pos: [i32; 2],
    pub speed_label_pos: [i32; 2],
    pub shift_led_pos: [[i32; 2]; 2],
    pub warning_pos: [[i32; 2]; 6],
    pub rpm_label_pos: [i32; 2],
    pub x1000_label_pos: [i32; 2],
}

impl MinidashLayout {
    /// Parses a `minidash_*.ini` text payload matching `RBR!0x00575ea0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00575ea0
    pub fn parse(text: &str) -> Result<Self> {
        let toks = tokenize_dash_ini(text);
        let mut cur = TokenCursor::new(&toks, "minidash");

        let hud_pos = [cur.next_i32()?, cur.next_i32()?];
        let hud_size = [cur.next_i32()?, cur.next_i32()?];

        let mut gear_x = [0i32; 9];
        for slot in &mut gear_x {
            *slot = cur.next_i32()?;
        }
        let mut gear_y = [0i32; 9];
        for slot in &mut gear_y {
            *slot = cur.next_i32()?;
        }

        let speed_pos = [cur.next_i32()?, cur.next_i32()?];
        let speed_label_pos = [cur.next_i32()?, cur.next_i32()?];
        let shift_led_pos = [
            [cur.next_i32()?, cur.next_i32()?],
            [cur.next_i32()?, cur.next_i32()?],
        ];
        let mut warning_pos = [[0i32; 2]; 6];
        for slot in &mut warning_pos {
            *slot = [cur.next_i32()?, cur.next_i32()?];
        }
        let rpm_label_pos = [cur.next_i32()?, cur.next_i32()?];
        let x1000_label_pos = [cur.next_i32()?, cur.next_i32()?];

        Ok(Self {
            hud_pos,
            hud_size,
            gear_x,
            gear_y,
            speed_pos,
            speed_label_pos,
            shift_led_pos,
            warning_pos,
            rpm_label_pos,
            x1000_label_pos,
        })
    }

    /// Returns the authentic 1280-width default layout.
    #[must_use]
    pub fn default_1280() -> Self {
        Self::parse(DEFAULT_MINIDASH_1280).expect("embedded minidash_1280 layout is valid")
    }
}

/// Parsed `Misc/LM_Driver.ini` driving interior driver steering, gearshift, and handbrake
/// arm transitions (`LocoMotion.dll!0x1001ea00`).
///
/// Provenance: locomotion_dll:0x1001ea00, locomotion_dll:0x1001d630
#[derive(Debug, Clone, PartialEq)]
pub struct LmDriverConfig {
    /// Steering wheel rotation threshold in degrees for maximum arm animation pose (`60.0` in RBR).
    pub max_steeringwheel_deg: f32,
    // `[Animation Frames]`
    pub frame_normal: f32,
    pub frame_gear_start: f32,
    pub frame_gear: f32,
    pub frame_gear_pushed: f32,
    pub frame_handbrake_start: f32,
    pub frame_handbrake: f32,
    pub frame_handbrake_pulled: f32,
    pub frame_gear_to_handbrake: f32,
    pub frame_handbrake_from_gear: f32,
    pub frame_steeringwheel_gear_start: f32,
    pub frame_steeringwheel_gear: f32,
    // `[Animation Lengths]` (seconds)
    pub len_steer_to_gear: f32,
    pub len_gear_to_pushed: f32,
    pub len_steer_to_handbrake: f32,
    pub len_handbrake_to_pulled: f32,
    pub len_gear_to_handbrake: f32,
    pub len_steeringwheel_gear: f32,
    // `[Animation Tangents]` (all 18 mm-offset keys read by `LocoMotion.dll!0x1001ea00`)
    pub tangent_hand_from_steer: [f32; 3],
    pub tangent_elbow_from_steer: [f32; 3],
    pub tangent_hand_gear_to_steer: [f32; 3],
    pub tangent_elbow_gear_to_steer: [f32; 3],
    pub tangent_hand_handbrake_to_steer: [f32; 3],
    pub tangent_elbow_handbrake_to_steer: [f32; 3],
    pub tangent_hand_gear_to_pushed: [f32; 3],
    pub tangent_hand_pushed_to_gear: [f32; 3],
    pub tangent_elbow_gear_to_pushed: [f32; 3],
    pub tangent_elbow_pushed_to_gear: [f32; 3],
    pub tangent_hand_handbrake_to_pulled: [f32; 3],
    pub tangent_hand_pulled_to_handbrake: [f32; 3],
    pub tangent_elbow_handbrake_to_pulled: [f32; 3],
    pub tangent_elbow_pulled_to_handbrake: [f32; 3],
    pub tangent_hand_gear_to_handbrake: [f32; 3],
    pub tangent_hand_handbrake_to_gear: [f32; 3],
    pub tangent_elbow_gear_to_handbrake: [f32; 3],
    pub tangent_elbow_handbrake_to_gear: [f32; 3],
}

impl Default for LmDriverConfig {
    fn default() -> Self {
        Self {
            max_steeringwheel_deg: 60.0,
            frame_normal: 5.0,
            frame_gear_start: 15.0,
            frame_gear: 20.0,
            frame_gear_pushed: 25.0,
            frame_handbrake_start: 30.0,
            frame_handbrake: 35.0,
            frame_handbrake_pulled: 40.0,
            frame_gear_to_handbrake: 45.0,
            frame_handbrake_from_gear: 50.0,
            // Exact `LocoMotion.dll` compiled fallbacks (`0x1001eeee..0x10020661`, `A1-O4-7`)
            // when `Misc/LM_Driver.ini` is absent or omits keys.
            frame_steeringwheel_gear_start: 55.0,
            frame_steeringwheel_gear: 60.0,
            len_steer_to_gear: 1.0,
            len_gear_to_pushed: 0.1,
            len_steer_to_handbrake: 1.0,
            len_handbrake_to_pulled: 0.2,
            len_gear_to_handbrake: 0.5,
            len_steeringwheel_gear: 1.0,
            tangent_hand_from_steer: [0.0, 0.0, 300.0],
            tangent_elbow_from_steer: [0.0, 0.0, 300.0],
            tangent_hand_gear_to_steer: [0.0, 0.0, -300.0],
            tangent_elbow_gear_to_steer: [0.0, 0.0, -300.0],
            tangent_hand_handbrake_to_steer: [0.0, 0.0, 300.0],
            tangent_elbow_handbrake_to_steer: [0.0, 0.0, 300.0],
            tangent_hand_gear_to_pushed: [0.0, 0.0, -100.0],
            tangent_hand_pushed_to_gear: [0.0, 0.0, -100.0],
            tangent_elbow_gear_to_pushed: [0.0, 0.0, -100.0],
            tangent_elbow_pushed_to_gear: [0.0, 0.0, -100.0],
            tangent_hand_handbrake_to_pulled: [0.0, 0.0, 100.0],
            tangent_hand_pulled_to_handbrake: [0.0, 0.0, 100.0],
            tangent_elbow_handbrake_to_pulled: [0.0, 0.0, 100.0],
            tangent_elbow_pulled_to_handbrake: [0.0, 0.0, 100.0],
            tangent_hand_gear_to_handbrake: [0.0, 300.0, 0.0],
            tangent_hand_handbrake_to_gear: [0.0, 300.0, 0.0],
            tangent_elbow_gear_to_handbrake: [0.0, 300.0, 0.0],
            tangent_elbow_handbrake_to_gear: [0.0, 300.0, 0.0],
        }
    }
}

impl LmDriverConfig {
    /// Parses `Misc/LM_Driver.ini` matching `LocoMotion.dll!0x1001ea00`.
    ///
    /// Provenance: locomotion_dll:0x1001ea00
    #[must_use]
    pub fn parse(text: &str) -> Self {
        let doc = IniDoc::parse_bytes(text.as_bytes());
        let mut cfg = Self::default();
        let f_or = |sec: &str, key: &str, default: f32| -> f32 {
            doc.get(sec, key)
                .and_then(|v| v.split_whitespace().next())
                .and_then(|t| t.parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(default)
        };
        let v3_or = |sec: &str, key: &str, default: [f32; 3]| -> [f32; 3] {
            let Some(raw) = doc.get(sec, key) else {
                return default;
            };
            let mut it = raw.split_whitespace();
            let (Some(a), Some(b), Some(c)) = (
                it.next().and_then(|t| t.parse::<f32>().ok()).filter(|v| v.is_finite()),
                it.next().and_then(|t| t.parse::<f32>().ok()).filter(|v| v.is_finite()),
                it.next().and_then(|t| t.parse::<f32>().ok()).filter(|v| v.is_finite()),
            ) else {
                return default;
            };
            [a, b, c]
        };

        cfg.max_steeringwheel_deg = f_or("Settings", "Max Steeringwheel degrees", cfg.max_steeringwheel_deg);

        cfg.frame_normal = f_or("Animation Frames", "Normal", cfg.frame_normal);
        cfg.frame_gear_start = f_or("Animation Frames", "Gear Start", cfg.frame_gear_start);
        cfg.frame_gear = f_or("Animation Frames", "Gear", cfg.frame_gear);
        cfg.frame_gear_pushed = f_or("Animation Frames", "Gear Pushed", cfg.frame_gear_pushed);
        cfg.frame_handbrake_start =
            f_or("Animation Frames", "Handbrake Start", cfg.frame_handbrake_start);
        cfg.frame_handbrake = f_or("Animation Frames", "Handbrake", cfg.frame_handbrake);
        cfg.frame_handbrake_pulled =
            f_or("Animation Frames", "Handbrake Pulled", cfg.frame_handbrake_pulled);
        cfg.frame_gear_to_handbrake =
            f_or("Animation Frames", "Gear to Handbrake", cfg.frame_gear_to_handbrake);
        cfg.frame_handbrake_from_gear =
            f_or("Animation Frames", "Handbrake from Gear", cfg.frame_handbrake_from_gear);
        cfg.frame_steeringwheel_gear_start = f_or(
            "Animation Frames",
            "Steeringwheel Gear Start",
            cfg.frame_steeringwheel_gear_start,
        );
        cfg.frame_steeringwheel_gear =
            f_or("Animation Frames", "Steeringwheel Gear", cfg.frame_steeringwheel_gear);

        cfg.len_steer_to_gear =
            f_or("Animation Lengths", "From Steeringwheel to Gear", cfg.len_steer_to_gear);
        cfg.len_gear_to_pushed =
            f_or("Animation Lengths", "From Gear to Gear Pushed", cfg.len_gear_to_pushed);
        cfg.len_steer_to_handbrake = f_or(
            "Animation Lengths",
            "From Steeringwheel to Handbrake",
            cfg.len_steer_to_handbrake,
        );
        cfg.len_handbrake_to_pulled = f_or(
            "Animation Lengths",
            "From Handbrake to Handbrake Pulled",
            cfg.len_handbrake_to_pulled,
        );
        cfg.len_gear_to_handbrake =
            f_or("Animation Lengths", "From Gear to Handbrake", cfg.len_gear_to_handbrake);
        cfg.len_steeringwheel_gear =
            f_or("Animation Lengths", "Steeringwheel Gear", cfg.len_steeringwheel_gear);

        cfg.tangent_hand_from_steer = v3_or(
            "Animation Tangents",
            "Hand From Steeringwheel",
            cfg.tangent_hand_from_steer,
        );
        cfg.tangent_elbow_from_steer = v3_or(
            "Animation Tangents",
            "Elbow From Steeringwheel",
            cfg.tangent_elbow_from_steer,
        );
        cfg.tangent_hand_gear_to_steer = v3_or(
            "Animation Tangents",
            "Hand From Gear to Steeringwheel",
            cfg.tangent_hand_gear_to_steer,
        );
        cfg.tangent_elbow_gear_to_steer = v3_or(
            "Animation Tangents",
            "Elbow From Gear to Steeringwheel",
            cfg.tangent_elbow_gear_to_steer,
        );
        cfg.tangent_hand_handbrake_to_steer = v3_or(
            "Animation Tangents",
            "Hand From Handbrake to Steeringwheel",
            cfg.tangent_hand_handbrake_to_steer,
        );
        cfg.tangent_elbow_handbrake_to_steer = v3_or(
            "Animation Tangents",
            "Elbow From Handbrake to Steeringwheel",
            cfg.tangent_elbow_handbrake_to_steer,
        );
        cfg.tangent_hand_gear_to_pushed = v3_or(
            "Animation Tangents",
            "Hand From Gear to Gear Pushed",
            cfg.tangent_hand_gear_to_pushed,
        );
        cfg.tangent_hand_pushed_to_gear = v3_or(
            "Animation Tangents",
            "Hand From Gear Pushed to Gear",
            cfg.tangent_hand_pushed_to_gear,
        );
        cfg.tangent_elbow_gear_to_pushed = v3_or(
            "Animation Tangents",
            "Elbow From Gear to Gear Pushed",
            cfg.tangent_elbow_gear_to_pushed,
        );
        cfg.tangent_elbow_pushed_to_gear = v3_or(
            "Animation Tangents",
            "Elbow From Gear Pushed to Gear",
            cfg.tangent_elbow_pushed_to_gear,
        );
        cfg.tangent_hand_handbrake_to_pulled = v3_or(
            "Animation Tangents",
            "Hand From Handbrake to Handbrake Pulled",
            cfg.tangent_hand_handbrake_to_pulled,
        );
        cfg.tangent_hand_pulled_to_handbrake = v3_or(
            "Animation Tangents",
            "Hand From Handbrake Pulled to Handbrake",
            cfg.tangent_hand_pulled_to_handbrake,
        );
        cfg.tangent_elbow_handbrake_to_pulled = v3_or(
            "Animation Tangents",
            "Elbow From Handbrake to Handbrake Pulled",
            cfg.tangent_elbow_handbrake_to_pulled,
        );
        cfg.tangent_elbow_pulled_to_handbrake = v3_or(
            "Animation Tangents",
            "Elbow From Handbrake Pulled to Handbrake",
            cfg.tangent_elbow_pulled_to_handbrake,
        );
        cfg.tangent_hand_gear_to_handbrake = v3_or(
            "Animation Tangents",
            "Hand From Gear to Handbrake",
            cfg.tangent_hand_gear_to_handbrake,
        );
        cfg.tangent_hand_handbrake_to_gear = v3_or(
            "Animation Tangents",
            "Hand From Handbrake to Gear",
            cfg.tangent_hand_handbrake_to_gear,
        );
        cfg.tangent_elbow_gear_to_handbrake = v3_or(
            "Animation Tangents",
            "Elbow From Gear to Handbrake",
            cfg.tangent_elbow_gear_to_handbrake,
        );
        cfg.tangent_elbow_handbrake_to_gear = v3_or(
            "Animation Tangents",
            "Elbow From Handbrake to Gear",
            cfg.tangent_elbow_handbrake_to_gear,
        );
        cfg
    }
}

/// Selects RBR's resolution-bucket suffix (`640`, `800`, `1024`, `1280`, `1600`) for `screen_width`
/// (`RBR!0x00577840`).
#[must_use]
pub const fn dash_resolution_bucket(screen_width: u32) -> u32 {
    if screen_width < 800 {
        640
    } else if screen_width < 1024 {
        800
    } else if screen_width < 1280 {
        1024
    } else if screen_width < 1600 {
        1280
    } else {
        1600
    }
}

/// Loads `Misc/digidash_<bucket>.ini` from loose `game_root/Misc/` or `game_root/misc.rbz`,
/// falling back to `1280` or the embedded default if unavailable.
#[must_use]
pub fn load_digidash_layout(game_root: &Path, screen_width: u32) -> DigidashLayout {
    let bucket = dash_resolution_bucket(screen_width);
    for cand in [bucket, 1280] {
        let rel = format!("Misc/digidash_{cand}.ini");
        if let Some(txt) = read_misc_text(game_root, &rel)
            && let Ok(layout) = DigidashLayout::parse(&txt)
        {
            return layout;
        }
    }
    DigidashLayout::default_1280()
}

/// Loads `Misc/minidash_<bucket>.ini` from loose `game_root/Misc/` or `game_root/misc.rbz`,
/// falling back to `1280` or the embedded default if unavailable.
#[must_use]
pub fn load_minidash_layout(game_root: &Path, screen_width: u32) -> MinidashLayout {
    let bucket = dash_resolution_bucket(screen_width);
    for cand in [bucket, 1280] {
        let rel = format!("Misc/minidash_{cand}.ini");
        if let Some(txt) = read_misc_text(game_root, &rel)
            && let Ok(layout) = MinidashLayout::parse(&txt)
        {
            return layout;
        }
    }
    MinidashLayout::default_1280()
}

/// Loads `Misc/LM_Driver.ini` from loose `game_root/Misc/` or `game_root/misc.rbz`.
#[must_use]
pub fn load_lm_driver_config(game_root: &Path) -> LmDriverConfig {
    read_misc_text(game_root, "Misc/LM_Driver.ini")
        .map(|txt| LmDriverConfig::parse(&txt))
        .unwrap_or_default()
}

fn read_misc_text(game_root: &Path, rel: &str) -> Option<String> {
    const MAX_MISC_TEXT_BYTES: u64 = 4 * 1024 * 1024;
    if let Some(loose) = crate::vfs::resolve_path_ci(game_root, rel)
        && let Ok(bytes) = fs::read(&loose)
    {
        return Some(crate::reader::decode_latin1(&bytes));
    }
    let rbz = crate::vfs::resolve_path_ci(game_root, "misc.rbz")?;
    let file = fs::File::open(rbz).ok()?;
    let mut zip = zip::ZipArchive::new(file).ok()?;
    let target = rel.replace('\\', "/").to_ascii_lowercase();
    for i in 0..zip.len() {
        let mut entry = zip.by_index(i).ok()?;
        let name = entry.name().replace('\\', "/").to_ascii_lowercase();
        if name == target {
            let sz = entry.size();
            let buf =
                crate::vfs::read_zip_entry_bounded(&mut entry, sz, MAX_MISC_TEXT_BYTES, &name)
                    .ok()?;
            return Some(crate::reader::decode_latin1(&buf));
        }
    }
    None
}

fn tokenize_dash_ini(text: &str) -> Vec<String> {
    let truncated = match text.find('$') {
        Some(idx) => &text[..idx],
        None => text,
    };
    let mut out = Vec::new();
    for line in truncated.lines() {
        let code = match line.find(';') {
            Some(idx) => &line[..idx],
            None => line,
        };
        for tok in code.split_whitespace() {
            out.push(tok.to_string());
        }
    }
    out
}

struct TokenCursor<'a> {
    tokens: &'a [String],
    pos: usize,
    ctx: &'static str,
}

impl<'a> TokenCursor<'a> {
    const fn new(tokens: &'a [String], ctx: &'static str) -> Self {
        Self { tokens, pos: 0, ctx }
    }

    fn next_str(&mut self) -> Result<&'a str> {
        let Some(tok) = self.tokens.get(self.pos) else {
            return Err(FormatError::InvalidData {
                context: self.ctx,
                detail: format!("unexpected end of dash layout at token {}", self.pos),
            });
        };
        self.pos += 1;
        Ok(tok.as_str())
    }

    fn next_i32(&mut self) -> Result<i32> {
        let s = self.next_str()?;
        s.parse::<i32>().map_err(|_| FormatError::InvalidData {
            context: self.ctx,
            detail: format!("expected integer token at #{}, got '{s}'", self.pos - 1),
        })
    }

    fn next_f32(&mut self) -> Result<f32> {
        let s = self.next_str()?;
        let v = s.parse::<f32>().map_err(|_| FormatError::InvalidData {
            context: self.ctx,
            detail: format!("expected float token at #{}, got '{s}'", self.pos - 1),
        })?;
        if !v.is_finite() {
            return Err(FormatError::InvalidData {
                context: self.ctx,
                detail: format!("non-finite float token at #{}, got '{s}'", self.pos - 1),
            });
        }
        Ok(v)
    }
}

const DEFAULT_DIGIDASH_1280: &str = "\
855 715 195 180 \
240 240 290 240 247 240 240 240 240 \
123 131 130 123 123 131 123 123 123 \
309 54 297 54 285 54 273 54 261 54 249 54 237 54 225 54 \
213 54 201 54 189 54 177 54 165 54 153 54 138 54 125 55 \
109 57 88 61 66 69 49 83 40 101 36 117 36 136 36 153 36 168 36 186 36 211 36 236 \
201 224 247 270 293 316 339 562 585 \
99 99 99 99 99 99 99 99 99 \
310 208 120 153 120 198 310 150 \
126 250 151 250 186 251 220 251 250 250 280 251 \
321 186 137 100 314 129 120 129 197 166 197 212 310 65 \
17 247 17 198 17 146 48 66 129 34 175 34 210 34 273 34 \
118 13 227 13 \
0.2 0.25 0.45 \
252 34 $";

const DEFAULT_MINIDASH_1280: &str = "\
950 745 205 147 \
130 130 180 130 137 130 130 130 130 \
103 111 110 103 103 110 103 103 103 \
210 124 210 107 \
90 9 173 9 \
214 172 237 174 264 174 217 203 244 203 271 203 \
48 218 228 34 $";

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn game_root() -> Option<PathBuf> {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        p.is_dir().then_some(p)
    }

    #[test]
    fn parses_all_shipped_digidash_minidash_and_lm_driver_inis() {
        let Some(root) = game_root() else {
            return;
        };
        for width in [640u32, 800, 1024, 1280, 1600] {
            let digi = load_digidash_layout(&root, width);
            // Low RPM LED (index 0) is near bottom-left (high Y); upper on-screen RPM LED (index 25)
            // is near top-right (high X, low Y). Note: `digidash_640.ini` intentionally pushes LEDs
            // 26..27 offscreen (`y = 21231, 23331`) as a Warthog 640×480 layout hack.
            assert!(
                digi.rev_led_pos[0][1] > digi.rev_led_pos[25][1],
                "digidash_{width}: rev_led_pos[0] should be below rev_led_pos[25]: {:?}",
                (digi.rev_led_pos[0], digi.rev_led_pos[25])
            );
            assert!(
                digi.rev_led_pos[25][0] > digi.rev_led_pos[0][0],
                "digidash_{width}: rev_led_pos[25] should be right of rev_led_pos[0]"
            );
            assert!(digi.visible_turbo_count() >= 5);
            assert!(digi.alpha_lit > digi.alpha_bg);

            let mini = load_minidash_layout(&root, width);
            assert!(mini.hud_size[0] > 0 && mini.hud_size[1] > 0);
            assert!(mini.shift_led_pos[1][0] > mini.shift_led_pos[0][0]);
        }

        let lm = load_lm_driver_config(&root);
        assert!((lm.max_steeringwheel_deg - 60.0).abs() < 1e-3);
        assert!((lm.frame_normal - 5.0).abs() < 1e-3);
        assert!((lm.frame_gear_pushed - 25.0).abs() < 1e-3);
        assert!((lm.frame_handbrake_pulled - 40.0).abs() < 1e-3);
        assert!((lm.len_steer_to_gear - 0.3).abs() < 1e-3);
        assert!((lm.len_handbrake_to_pulled - 0.14211548).abs() < 1e-5);
        assert!((lm.tangent_hand_from_steer[2] - 300.0).abs() < 1e-3);
    }

    #[test]
    fn rejects_truncated_digidash_ini() {
        assert!(DigidashLayout::parse("855 715 195 $").is_err());
        assert!(MinidashLayout::parse("950 745 $").is_err());
    }

    #[test]
    fn stage1b2_l10_lm_driver_parses_all_18_animation_tangent_keys() {
        let synth = r#"
[Animation Tangents]
Hand From Gear Pushed to Gear = 1 2 3
Elbow From Gear to Gear Pushed = 4 5 6
Elbow From Gear Pushed to Gear = 7 8 9
Hand From Handbrake Pulled to Handbrake = 10 11 12
Elbow From Handbrake to Handbrake Pulled = 13 14 15
Elbow From Handbrake Pulled to Handbrake = 16 17 18
Hand From Handbrake to Gear = 19 20 21
Elbow From Gear to Handbrake = 22 23 24
Elbow From Handbrake to Gear = 25 26 27
"#;
        let cfg = LmDriverConfig::parse(synth);
        assert_eq!(cfg.tangent_hand_pushed_to_gear, [1.0, 2.0, 3.0]);
        assert_eq!(cfg.tangent_elbow_gear_to_pushed, [4.0, 5.0, 6.0]);
        assert_eq!(cfg.tangent_elbow_pushed_to_gear, [7.0, 8.0, 9.0]);
        assert_eq!(cfg.tangent_hand_pulled_to_handbrake, [10.0, 11.0, 12.0]);
        assert_eq!(cfg.tangent_elbow_handbrake_to_pulled, [13.0, 14.0, 15.0]);
        assert_eq!(cfg.tangent_elbow_pulled_to_handbrake, [16.0, 17.0, 18.0]);
        assert_eq!(cfg.tangent_hand_handbrake_to_gear, [19.0, 20.0, 21.0]);
        assert_eq!(cfg.tangent_elbow_gear_to_handbrake, [22.0, 23.0, 24.0]);
        assert_eq!(cfg.tangent_elbow_handbrake_to_gear, [25.0, 26.0, 27.0]);
    }

    #[test]
    fn a1_o6_5_rejects_nonfinite_floats_in_lm_driver_and_digidash_layout() {
        let def = LmDriverConfig::default();
        let bad_lm = "[Settings]\nMax Steeringwheel degrees = NaN\n\
                      [Animation Tangents]\nHand From Gear Pushed to Gear = NaN 2.0 3.0\n";
        let cfg = LmDriverConfig::parse(bad_lm);
        assert_eq!(cfg.max_steeringwheel_deg, def.max_steeringwheel_deg);
        assert_eq!(cfg.tangent_hand_pushed_to_gear, def.tangent_hand_pushed_to_gear);

        let bad_dash = DEFAULT_DIGIDASH_1280.replace("0.2 0.25 0.45", "NaN 0.25 0.45");
        assert!(
            DigidashLayout::parse(&bad_dash).is_err(),
            "A1-O6-5: LayoutCursor::next_f32 must reject NaN tokens"
        );
    }
}
