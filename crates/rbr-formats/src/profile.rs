//! Career driver profiles (`SavedGames/pf*.rbr` & native `.pro` profiles) and persisted
//! user control keybindings (`RBR!0x004533f0`, `0x0049e230`, `0x0055d220`, `0x0059a950`).

use std::borrow::Cow;
use std::fs;
use std::path::{Path, PathBuf};

use crate::ini::IniDoc;
use crate::{FormatError, Result};

/// Exact 500-byte `CFileEncryptor` key table extracted from `RichardBurnsRally_SSE.exe`
/// at VA `0x007d12c8` (`CFileEncryptor::Decrypt` `0x0055ccd0`, `Encrypt` `0x0055cc70`).
pub const RBR_FILE_ENCRYPTOR_KEY: [u8; 500] = [
    0xF0, 0xF0, 0x9D, 0x09, 0x0A, 0x66, 0xAD, 0x6A, 0x85, 0x1D, 0xFD, 0x3F, 0x51, 0x23, 0xE7, 0xF3,
    0xB1, 0x0E, 0x78, 0xEC, 0xD1, 0x50, 0x7B, 0x6B, 0x17, 0x3F, 0x61, 0xC5, 0x79, 0x0C, 0x57, 0x32,
    0x1A, 0xF3, 0xB8, 0x6B, 0x68, 0xDE, 0x2A, 0x5F, 0x01, 0xBA, 0x98, 0x3A, 0x99, 0xC0, 0x54, 0x02,
    0x24, 0xF7, 0x9B, 0x09, 0x87, 0x23, 0xC4, 0x6F, 0x0E, 0x6C, 0x44, 0xFA, 0xDB, 0xFB, 0xE8, 0x85,
    0xAB, 0xC2, 0x65, 0x3C, 0x0E, 0xC4, 0x93, 0xF6, 0x6D, 0x0B, 0x8A, 0xD6, 0x11, 0x8D, 0xE3, 0x8F,
    0x71, 0x52, 0x5D, 0x6E, 0xFC, 0xFD, 0x29, 0x82, 0xB0, 0x1D, 0x13, 0x11, 0xAE, 0x5C, 0xD5, 0xA9,
    0x1B, 0xF8, 0xCE, 0xFC, 0x79, 0x9C, 0x5A, 0xD6, 0xCE, 0xFD, 0x0C, 0x64, 0xCA, 0x60, 0x16, 0x12,
    0x31, 0x5B, 0x08, 0x3A, 0xCF, 0x04, 0x3E, 0xEA, 0x23, 0xDC, 0x28, 0xFA, 0x20, 0xA5, 0xC0, 0xB8,
    0x21, 0x73, 0x5E, 0x6C, 0x6A, 0x2B, 0x31, 0xE9, 0x6D, 0xBD, 0x9A, 0x73, 0x11, 0x4C, 0xB1, 0x43,
    0x3A, 0x8E, 0x28, 0xCE, 0xDC, 0x9B, 0xD4, 0x31, 0xCF, 0x77, 0x1D, 0xE4, 0x9F, 0x8A, 0x8B, 0x0A,
    0xB2, 0x4E, 0xC0, 0x8D, 0xDD, 0x74, 0x0B, 0x56, 0xCF, 0xB7, 0xEE, 0xD5, 0x74, 0xA7, 0xB5, 0x1B,
    0xA1, 0xA9, 0x85, 0xCB, 0x45, 0x68, 0xFF, 0x1F, 0x59, 0xFB, 0xCD, 0x42, 0xDA, 0xFF, 0x59, 0x37,
    0x05, 0xE7, 0xDC, 0x9E, 0x12, 0xBD, 0x1B, 0x87, 0xBB, 0x97, 0x02, 0x9A, 0xC2, 0x04, 0x66, 0xD3,
    0xBE, 0xA7, 0x2C, 0x11, 0x66, 0x4E, 0x10, 0xBD, 0xA8, 0xB3, 0x54, 0xC2, 0xC0, 0x39, 0x8D, 0x17,
    0x91, 0xDA, 0xE0, 0x21, 0x86, 0x8A, 0xD3, 0x24, 0x37, 0x4A, 0x10, 0x13, 0x0A, 0x38, 0x45, 0xE2,
    0x26, 0xC6, 0x66, 0xC0, 0xDE, 0x73, 0x9B, 0x53, 0xE2, 0x2D, 0x0A, 0x57, 0x7E, 0xAC, 0xC9, 0xC4,
    0x0C, 0x04, 0x33, 0xD5, 0xFA, 0x9F, 0xE5, 0x15, 0x8A, 0xFD, 0x95, 0xCF, 0x9A, 0x57, 0x16, 0x02,
    0xB2, 0x81, 0xBE, 0x39, 0x8C, 0x3A, 0x72, 0x6A, 0x6F, 0x34, 0x8A, 0x2F, 0x84, 0x0E, 0xEE, 0x96,
    0x6D, 0x80, 0x83, 0xBC, 0x6A, 0x02, 0x45, 0x84, 0x3A, 0x1C, 0x49, 0xA0, 0x01, 0xB7, 0xDA, 0x2C,
    0x76, 0x96, 0xFF, 0x1D, 0x8E, 0x49, 0xA7, 0xCA, 0xF5, 0xD6, 0xB0, 0xBD, 0x7F, 0x51, 0x21, 0x25,
    0xEA, 0xAC, 0xB7, 0x15, 0x16, 0xF6, 0x24, 0xD7, 0x0E, 0x54, 0x27, 0x96, 0x0D, 0xEC, 0xD4, 0x96,
    0xC9, 0x00, 0x33, 0x4D, 0x43, 0x83, 0x8C, 0x7B, 0x59, 0x5E, 0x96, 0xAF, 0x5F, 0xAC, 0xC3, 0x4A,
    0xF9, 0x23, 0xFC, 0x62, 0x7B, 0xFF, 0xF5, 0xB9, 0x0C, 0x91, 0x6A, 0x01, 0xCD, 0xC9, 0x87, 0xBB,
    0x43, 0xFC, 0xA4, 0xE7, 0x49, 0x0D, 0xB5, 0xC7, 0xC3, 0x5A, 0x95, 0xF7, 0x52, 0x91, 0x78, 0x1D,
    0x52, 0xC4, 0xBC, 0x63, 0x5A, 0xE4, 0x6A, 0x11, 0x7B, 0xFF, 0x8D, 0x72, 0x8E, 0x64, 0xB5, 0x53,
    0xB8, 0x07, 0xDD, 0x4E, 0x7F, 0x4D, 0xF4, 0x35, 0x99, 0x96, 0x4A, 0xC6, 0xC6, 0xB7, 0x20, 0xF6,
    0xEB, 0xA9, 0xA1, 0x18, 0xAF, 0xA7, 0x77, 0x07, 0xE2, 0x0B, 0x49, 0xBA, 0xE1, 0x12, 0x60, 0x55,
    0x41, 0xDD, 0xA8, 0x21, 0x03, 0xE5, 0x5B, 0x8F, 0x81, 0x1E, 0x8D, 0x8B, 0x6A, 0x11, 0xE0, 0x6F,
    0xF9, 0x2F, 0x96, 0xC1, 0xBA, 0x8E, 0x4D, 0x06, 0x06, 0x62, 0x9A, 0xE8, 0x92, 0x66, 0xCC, 0xFB,
    0x34, 0x7B, 0x11, 0x42, 0x34, 0xBC, 0x3D, 0xDC, 0x63, 0x3E, 0x7A, 0xF7, 0x2C, 0xD4, 0x19, 0x60,
    0xF5, 0xF3, 0xC5, 0xE1, 0xF9, 0x1D, 0x5F, 0xB4, 0xEF, 0xEF, 0xBA, 0x4E, 0xB1, 0x35, 0x7B, 0xBD,
    0x26, 0x1D, 0x61, 0xD0,
];

/// Fixed size of retail `SavedGames/pf*.rbr` binary profile files (`0x26000 = 155_648` bytes).
pub const BINARY_RBR_PROFILE_SIZE: usize = 0x26000;
/// Supported binary `pf*.rbr` format version (`RBR!0x0049ea80`).
pub const BINARY_RBR_PROFILE_VERSION: u32 = 5;

/// In-place `CFileEncryptor::Decrypt` (`RBR!0x0055ccd0`):
/// `b = (!b ^ key[i % 500]).wrapping_add(0x60)`.
pub fn decrypt_rbr_save_bytes(buf: &mut [u8]) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b = (!*b ^ RBR_FILE_ENCRYPTOR_KEY[i % RBR_FILE_ENCRYPTOR_KEY.len()]).wrapping_add(0x60);
    }
}

/// In-place `CFileEncryptor::Encrypt` (`RBR!0x0055cc70`), exact inverse of [`decrypt_rbr_save_bytes`].
pub fn encrypt_rbr_save_bytes(buf: &mut [u8]) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b = !(b.wrapping_add(0xA0) ^ RBR_FILE_ENCRYPTOR_KEY[i % RBR_FILE_ENCRYPTOR_KEY.len()]);
    }
}

/// Decrypts an encrypted vanilla `.lsp` setup slot when it does not begin with plaintext `"(("`
/// (`RBR!0x0048d975..0x0048d995`), returning the original bytes untouched for plain text `.lsp`.
#[must_use]
pub fn decrypt_lsp_if_encrypted(bytes: &[u8]) -> Cow<'_, [u8]> {
    let trimmed = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    let first_non_ws = trimmed
        .iter()
        .position(|&b| !b.is_ascii_whitespace() && b != 0);
    if let Some(pos) = first_non_ws {
        let rest = &trimmed[pos..];
        if rest.starts_with(b"((")
            || rest.starts_with(b"(")
            || rest.starts_with(b";")
            || rest.starts_with(b"//")
            || rest.starts_with(b"/*")
        {
            return Cow::Borrowed(bytes);
        }
    } else {
        return Cow::Borrowed(bytes);
    }
    let mut dec = bytes.to_vec();
    decrypt_rbr_save_bytes(&mut dec);
    // Only accept decrypted buffer if it now looks like valid Lisp text (`((` or `(`).
    let dec_first = dec
        .iter()
        .position(|&b| !b.is_ascii_whitespace() && b != 0);
    if dec_first.is_some_and(|p| dec[p] == b'(') {
        Cow::Owned(dec)
    } else {
        Cow::Borrowed(bytes)
    }
}

/// Retail `Crc32::Run` (`RBR!0x00490c00`) using RBR's bit-reversed table (`RBR!0x00490c40`)
/// stored in the leading `u32` of `pf*.rbr` and `pfresult.rst` saves.
#[must_use]
pub fn rbr_save_checksum(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        let idx = ((u32::from(b) ^ crc) & 0xFF) as u8;
        crc = (crc >> 8) ^ u32::from(idx).reverse_bits();
    }
    !crc
}

/// Retail `SPacenoteSettings` (`g_MenuSettings+0x348`, `0x01660b40`) decoded from the 60-byte
/// `ECAP` (`'PACE'`) profile chunk (`RBR!0x00586940`, `0x00588420`, `0x005887b0`).
///
/// Provenance: rbr_sse_non4gb:0x00586940, rbr_sse_non4gb:0x00588420, rbr_sse_non4gb:0x005887b0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrPacenoteSettings {
    /// `PN_STACK` (`0..=4`): number of stacked upcoming 2D pacenotes.
    pub stack_count: u8,
    /// `CHKP_TIMES`: show split/checkpoint time popup.
    pub show_checkpoint_times: bool,
    /// `IG_CLOCK`: show in-game stage clock.
    pub show_clock: bool,
    /// HUD sub-element enable (`SPacenoteSettings+0x18`, `RBR!0x00579364`).
    pub show_hud_sub_element: bool,
    /// `AID_MARKER`: show 3D road pacenote markers (`RBR!0x00576681`).
    pub show_3d_markers: bool,
    /// `PACENOTES`: master pacenote enable (`RBR!0x00579118`).
    pub enabled: bool,
    /// `DISTANCE`: show numeric distance readout on pacenote icon.
    pub show_distance: bool,
    /// `DIST_CNTDWN`: show live distance countdown bar/ticks.
    pub show_distance_countdown: bool,
    /// 2D pacenote stack master enable (`SPacenoteSettings+0x38`, wire slot 10 before slot 11).
    pub show_2d_stack: bool,
    /// `CALLOUTD` (`SPacenoteSettings+0x34`, wire slot 11): callout lookahead lead time (`0.05..=8.0 s`, def `4.0 s`).
    pub callout_lead_s: f32,
    /// Minimum vehicle speed for pacenote callout trigger (`SPacenoteSettings+0x40`, def `25.0 km/h`, `RBR!0x00478886`).
    pub min_callout_speed_kmh: f32,
}

impl Default for RbrPacenoteSettings {
    fn default() -> Self {
        Self {
            stack_count: 0,
            show_checkpoint_times: true,
            show_clock: true,
            show_hud_sub_element: true,
            show_3d_markers: false,
            enabled: true,
            show_distance: false,
            show_distance_countdown: false,
            show_2d_stack: true,
            callout_lead_s: 4.0,
            min_callout_speed_kmh: 25.0,
        }
    }
}

/// Retail `SDisplaySettings` (`g_MenuSettings+0x4b0`, `0x01660ca8`) decoded from the 80-byte
/// `PSID` (`'DISP'`) profile chunk (`RBR!0x00586800`, `0x00587480`, `0x00587930`).
///
/// Provenance: rbr_sse_non4gb:0x00586800, rbr_sse_non4gb:0x00587480, rbr_sse_non4gb:0x00587930
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RbrDisplaySettings {
    /// `DIGIDASH` (`+0x40`, wire slot 13): enable on-screen digidash.
    pub digidash_enabled: bool,
    /// `DIGIDASH_SZ` (`+0x44`, wire slot 14): `false` = Minimal, `true` = Full.
    pub digidash_full: bool,
    /// Speed unit toggle (`+0x58`, wire slot 18): `true` = km/h (metric), `false` = mph (imperial).
    /// Decoded via `raw_u32 != 0` to tolerate retail's `cvtsi2ss`/raw-`u32` serialization bug
    /// (`0x005878d7` / `0x00587a75`, which converges to `0x4e9d3a75` on `pfMULLIGATAWNY.rbr`).
    pub metric_units: bool,
}

impl Default for RbrDisplaySettings {
    fn default() -> Self {
        Self {
            digidash_enabled: true,
            digidash_full: false,
            metric_units: true,
        }
    }
}

/// Retail `SCameraSettings` (`g_MenuSettings+0x590`, `0x01660d88`) decoded from the 48-byte
/// `EMAC` (`'CAME'`) profile chunk (`RBR!0x00586860`, `0x00587b40`, `0x00587e70`).
///
/// Strictly Chase Camera geometry & FOV settings (cockpit seat offsets live per-car in
/// `Cars/<car>/<car>.ini` and `PaceNote.dll`).
///
/// Provenance: rbr_sse_non4gb:0x00586860, rbr_sse_non4gb:0x00587b40, rbr_sse_non4gb:0x00587e70, rbr_sse_non4gb:0x00486530
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrCameraSettings {
    /// `CAM_RADIUS` (`+0x0c`, wire slot 0): chase spherical radius (`3.0..=7.0 m`, def `4.4 m`).
    pub radius_m: f32,
    /// `CAM_ANGLE` (`+0x10`, wire slot 1): chase elevation angle above horizontal (`10.0..=16.0°`, def `13.0°`).
    pub angle_deg: f32,
    /// `VW_ANGLE` (`+0x14`, wire slot 2): chase aim depression angle (`9.0..=12.0°`, def `11.0°`).
    pub view_angle_deg: f32,
    /// Chase orbit yaw angle (`+0x18`, wire slot 3, def `0.0 rad`).
    pub orbit_yaw_rad: f32,
    /// Max chase distance slack margin (`+0x20`, wire slot 4, def `1.0 m`, `RBR!0x004894f8`).
    pub max_dist_slack_m: f32,
    /// Chase vertical FOV (`+0x2c`, wire slot 6, def `75.0°`, `RBR!0x0048654b`).
    pub fov_deg: f32,
    /// Min chase distance clamp (`+0x30`, wire slot 7, def `3.0 m`, `RBR!0x00489570`).
    pub min_dist_clamp_m: f32,
    /// 64-slot chase heading ring-buffer lag divisor (`+0x34`, wire slot 8, def `0.8 s`, `RBR!0x004891f7`).
    pub lag_divisor_s: f32,
    /// Rigid-follow flag (`+0x1c`, wire slot 9): bypasses 64-slot lag ring buffer (`RBR!0x004891ac`).
    pub rigid_follow: bool,
    /// Camera debug HUD overlay flag (`+0x24`, wire slot 10, `RBR!0x00487483`).
    pub debug_overlay: bool,
}

impl Default for RbrCameraSettings {
    fn default() -> Self {
        Self {
            radius_m: 4.4,
            angle_deg: 13.0,
            view_angle_deg: 11.0,
            orbit_yaw_rad: 0.0,
            max_dist_slack_m: 1.0,
            fov_deg: 75.0,
            min_dist_clamp_m: 3.0,
            lag_divisor_s: 0.8,
            rigid_follow: false,
            debug_overlay: false,
        }
    }
}

impl RbrCameraSettings {
    /// Exact retail chase aim-target vertical offset (`RBR!0x00486530`):
    /// `radius * sin(vw_rad) / sin(3*pi/2 - cam_rad + vw_rad)`.
    ///
    /// Note that `sin(3*pi/2 - theta) = -cos(theta)`, so the retail signed value is negative
    /// (magnitude `radius * sin(vw_rad) / cos(cam_rad - vw_rad)`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00486530
    #[must_use]
    pub fn aim_y_offset_m(&self) -> f32 {
        let cam_rad = self.angle_deg.to_radians();
        let vw_rad = self.view_angle_deg.to_radians();
        let denom = (1.5 * std::f32::consts::PI - cam_rad + vw_rad).sin();
        if denom.abs() < 1e-5 {
            return 0.0;
        }
        self.radius_m * vw_rad.sin() / denom
    }
}

/// Retail `SSoundSettings` (`g_MenuSettings+0x600`, `0x01660df8`) decoded from the 44-byte
/// `NUOS` (`'SOUN'`) profile chunk (`RBR!0x005868e0`, `0x00587ff0`, `0x005882d0`).
///
/// Provenance: rbr_sse_non4gb:0x005868e0, rbr_sse_non4gb:0x00587ff0, rbr_sse_non4gb:0x005882d0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrSoundSettings {
    /// `ENG_VOL` (`+0x10`, wire slot 1, def `0.90`).
    pub eng_vol: f32,
    /// `CODRV_VOL` (`+0x14`, wire slot 2, def `0.90`).
    pub codrv_vol: f32,
    /// `EFF_VOL` (`+0x18`, wire slot 3, def `0.90`).
    pub eff_vol: f32,
    /// `MUS_VOL` (`+0x1c`, wire slot 4, def `0.90`).
    pub mus_vol: f32,
    /// `TIRE_VOL` (`+0x20`, wire slot 5, def `0.90`).
    pub tire_vol: f32,
    /// `RPLMUS_VOL` (`+0x24`, wire slot 6, def `0.90`).
    pub rplmus_vol: f32,
    /// Audio filter mode (`+0x2c`, wire slot 8, def `2`, read by `RBR!0x004cec5b`).
    pub audio_filter_mode: u32,
    /// Co-driver / speech language ID (`+0x38`, wire slot 9, `RBR!0x004482e0`/`0x00496bd0`).
    pub language_id: u32,
    /// `OSND_INCAR` (`+0x30`, def `false`): **not** serialized in `NUOS`, persisted in `controls.ini`.
    pub force_in_car_sound: bool,
}

impl Default for RbrSoundSettings {
    fn default() -> Self {
        Self {
            eng_vol: 0.90,
            codrv_vol: 0.90,
            eff_vol: 0.90,
            mus_vol: 0.90,
            tire_vol: 0.90,
            rplmus_vol: 0.90,
            audio_filter_mode: 2,
            language_id: 0,
            force_in_car_sound: false,
        }
    }
}

/// Retail `SGearSettings` (`g_MenuSettings+0x698`, `0x01660e90`) decoded from the first 20-byte
/// `RAEG` (`'GEAR'`) profile chunk (`RBR!0x00586a30`, `0x00588f50`, `0x00589080`).
///
/// Provenance: rbr_sse_non4gb:0x00586a30, rbr_sse_non4gb:0x00588f50, rbr_sse_non4gb:0x00589080
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RbrGearSettings {
    /// `DEF_GEARS` (`+0x0c`): `false` = Manual, `true` = Automatic.
    pub auto_gears: bool,
    /// `CS_NEUTRALLOCK` (`+0x10`): neutral lock flag.
    pub neutral_lock: bool,
    /// `CLUTCH_HLP` (`+0x14`): automatic clutch help.
    pub clutch_help: bool,
    /// `GEAR_PROT` (`+0x18`): downshift over-rev gear protection.
    pub gear_protection: bool,
}

impl Default for RbrGearSettings {
    fn default() -> Self {
        Self {
            auto_gears: false,
            neutral_lock: false,
            clutch_help: true,
            gear_protection: true,
        }
    }
}

/// Retail `SForceFeedBackSettings` (`g_MenuSettings+0x6d0`, `0x01660ec8`) decoded from the second
/// 20-byte `RAEG` (retail duplicate `'GEAR'` tag) profile chunk (`RBR!0x00586a90`, `0x00589100`,
/// `0x005891d0`, `0x00589310`).
///
/// Provenance: rbr_sse_non4gb:0x00586a90, rbr_sse_non4gb:0x00589100, rbr_sse_non4gb:0x005891d0, rbr_sse_non4gb:0x00589310
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrFfbProfileSettings {
    /// `FRCFEEDBK` (`+0x0c`): master FFB enable.
    pub enabled: bool,
    /// `STRENGTH` (`+0x10`): master FFB strength (`0.0..=1.0`, def `1.0`).
    pub strength: f32,
    /// `DIRECTION` (`+0x14`): `0` = INVERSE (`invert_direction = true`), `1` = NORMAL (`false`).
    pub invert_direction: bool,
    /// `FF_AUTOCENTER` (`+0x18`): DirectInput `DIPROP_AUTOCENTER` enable.
    pub autocenter: bool,
}

impl Default for RbrFfbProfileSettings {
    fn default() -> Self {
        Self {
            enabled: true,
            strength: 1.0,
            invert_direction: false,
            autocenter: true,
        }
    }
}

/// One driver profile slot decoded from a retail binary `SavedGames/pf*.rbr` file (`RBR!0x0059a4d0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BinaryRbrProfileEntry {
    pub name: String,
    pub school_medals: [u8; RALLY_SCHOOL_LESSON_COUNT],
    pub unlocked_mask: [u8; PROFILE_UNLOCK_SLOT_COUNT],
    pub record_count: u32,
    /// Raw trailing word `w468` after `school_medals` (`RBR!0x0059a380`).
    pub raw_w468: u32,
    /// Raw 15 career counters written as `u32` words (`RBR!0x0059a380`).
    pub raw_counters: [u32; 15],
    /// Raw 37 × 20-byte stage record slots (`740` bytes; `RBR!0x0059a380`).
    pub raw_records: Vec<u8>,
}

/// Retail `SavedGames/` filename format kinds (`RBR!0x0049e230` kinds `1..=6`).
///
/// Provenance: rbr_sse_non4gb:0x0049e230
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RetailSaveKind<'a> {
    /// Kind `1`: `pf%s.rbr` (`0x00730a0c`) — encrypted binary profile save.
    Profile { name: &'a str },
    /// Kind `2`: `%s.rpl` (`0x00730a04`) — input replay file.
    Replay { name: &'a str },
    /// Kind `3`: `%dslot%d_%s.lsp` (`0x007309e8`) — encrypted car setup slot.
    SetupSlot {
        car_slot: u32,
        slot_index: u32,
        name: &'a str,
    },
    /// Kind `4`: `pf%s.rst` (`0x007309f8`) — menu results/standings save (`UNEM`).
    MenuResult { name: &'a str },
    /// Kind `5`: `%s_%02d.ghc` (`0x007309dc`) — ghost car file.
    GhostCar { name: &'a str, stage_id: u32 },
    /// Kind `6`: `pf%s.acm` (`0x007309d0`) — DirectInput `ActionMapFile` (`PAMA`).
    ActionMap { name: &'a str },
}

/// Formats a retail `SavedGames/` filename matching `RBR!0x0049e230` (kinds `1..=6`).
///
/// Provenance: rbr_sse_non4gb:0x0049e230
#[must_use]
pub fn format_retail_save_filename(kind: RetailSaveKind<'_>) -> String {
    match kind {
        RetailSaveKind::Profile { name } => format!("pf{name}.rbr"),
        RetailSaveKind::Replay { name } => format!("{name}.rpl"),
        RetailSaveKind::SetupSlot {
            car_slot,
            slot_index,
            name,
        } => format!("{car_slot}slot{slot_index}_{name}.lsp"),
        RetailSaveKind::MenuResult { name } => format!("pf{name}.rst"),
        RetailSaveKind::GhostCar { name, stage_id } => format!("{name}_{stage_id:02}.ghc"),
        RetailSaveKind::ActionMap { name } => format!("pf{name}.acm"),
    }
}

/// Magic bytes for retail `ActionMapFile.cpp` (`SavedGames/pf<NAME>.acm`, `'AMAP'` LE = `b"PAMA"`).
pub const PAMA_MAGIC: [u8; 4] = *b"PAMA";
/// Supported `ActionMapFile` version (`0x0300` = `768`, `RBR!0x004c3ad0`, `0x004c5800`).
pub const PAMA_VERSION: u32 = 0x0000_0300;
/// Maximum RBR action ID bound in `ActionMapFile` (`0..=20`, `0x15` loop bound at `0x004c4ea7`).
pub const PAMA_ACTION_COUNT: u32 = 21;

/// One DirectInput device-object to RBR-action binding (`12` bytes on disk; `RBR!0x004c3ad0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActionMapBinding {
    /// Index into [`ActionMapGroup::device_guids`] (must be `< device_guids.len()`).
    pub device_index: u32,
    /// DirectInput `dwType` / object identifier (e.g. `0xCB04` = `DIK_LEFT`, `0x02` = abs axis).
    pub object_id: u32,
    /// RBR control action ID (`0..21`).
    pub action_id: u32,
}

/// One hardware-configuration group stored inside a retail `SavedGames/pf<NAME>.acm` file
/// (`RBR!0x004c3b40`, `0x004c5894`, `0x004c5a60`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionMapGroup {
    /// Raw 16-byte Windows DirectInput `GUID` structs identifying the connected input devices.
    pub device_guids: Vec<[u8; 16]>,
    /// Active action bindings for this hardware configuration.
    pub bindings: Vec<ActionMapBinding>,
}

/// Retail `.\Input\ActionMapFile.cpp` binary codec (`SavedGames/pf<NAME>.acm`, `b"PAMA"` v`0x300`).
///
/// Provenance: rbr_sse_non4gb:0x004c3ad0, rbr_sse_non4gb:0x004c5800, rbr_sse_non4gb:0x004c5a60, rbr_sse_non4gb:0x004cb410, rbr_sse_non4gb:0x004cb5b0
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionMapFile {
    pub version: u32,
    pub groups: Vec<ActionMapGroup>,
}

impl Default for ActionMapFile {
    fn default() -> Self {
        Self {
            version: PAMA_VERSION,
            groups: Vec::new(),
        }
    }
}

impl ActionMapFile {
    /// Parses a retail `SavedGames/pf<NAME>.acm` (`PAMA` v`0x300`) file (`RBR!0x004c5800`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004c5800
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = crate::reader::Reader::new(data);
        let magic = r.read_array::<4>()?;
        if magic != PAMA_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "PAMA",
                actual: String::from_utf8_lossy(&magic).to_string(),
            });
        }
        let version = r.read_u32()?;
        if version != PAMA_VERSION {
            return Err(FormatError::UnsupportedVersion {
                format: "pf*.acm (PAMA)",
                version,
            });
        }
        let group_count = r.read_u32()? as usize;
        if group_count > 1024 {
            return Err(FormatError::InvalidData {
                context: "pf*.acm",
                detail: format!("group_count {group_count} exceeds limit"),
            });
        }
        let mut groups = Vec::with_capacity(group_count);
        for g_idx in 0..group_count {
            let device_count = r.read_u32()? as usize;
            let binding_count = r.read_u32()? as usize;
            if device_count > 64 || binding_count > 2048 {
                return Err(FormatError::InvalidData {
                    context: "pf*.acm",
                    detail: format!(
                        "group {g_idx} implausible counts devices={device_count} bindings={binding_count}"
                    ),
                });
            }
            let mut device_guids = Vec::with_capacity(device_count);
            for _ in 0..device_count {
                device_guids.push(r.read_array::<16>()?);
            }
            let mut bindings = Vec::with_capacity(binding_count);
            for _ in 0..binding_count {
                let device_index = r.read_u32()?;
                let object_id = r.read_u32()?;
                let action_id = r.read_u32()?;
                if device_index == u32::MAX || (device_index as usize) >= device_guids.len() {
                    return Err(FormatError::InvalidData {
                        context: "pf*.acm",
                        detail: format!(
                            "group {g_idx} binding device_index {device_index} out of bounds for {} devices",
                            device_guids.len()
                        ),
                    });
                }
                bindings.push(ActionMapBinding {
                    device_index,
                    object_id,
                    action_id,
                });
            }
            groups.push(ActionMapGroup {
                device_guids,
                bindings,
            });
        }
        Ok(Self { version, groups })
    }

    /// Serializes this `ActionMapFile` into retail `PAMA` v`0x300` bytes (`RBR!0x004c3ad0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004c3ad0, rbr_sse_non4gb:0x004c3b40
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(12 + self.groups.len() * 128);
        out.extend_from_slice(&PAMA_MAGIC);
        out.extend_from_slice(&self.version.to_le_bytes());
        out.extend_from_slice(&(self.groups.len() as u32).to_le_bytes());
        for g in &self.groups {
            out.extend_from_slice(&(g.device_guids.len() as u32).to_le_bytes());
            out.extend_from_slice(&(g.bindings.len() as u32).to_le_bytes());
            for guid in &g.device_guids {
                out.extend_from_slice(guid);
            }
            for b in &g.bindings {
                out.extend_from_slice(&b.device_index.to_le_bytes());
                out.extend_from_slice(&b.object_id.to_le_bytes());
                out.extend_from_slice(&b.action_id.to_le_bytes());
            }
        }
        out
    }

    /// Merges or appends a device-configuration group matching retail `RBR!0x004c5a60` (replaces
    /// an existing group whose GUID set equals `group.device_guids`, else appends).
    ///
    /// Provenance: rbr_sse_non4gb:0x004c5a60
    pub fn upsert_group(&mut self, group: ActionMapGroup) {
        let matches_set = |a: &[[u8; 16]], b: &[[u8; 16]]| -> bool {
            a.len() == b.len() && a.iter().all(|g| b.contains(g))
        };
        if let Some(existing) = self
            .groups
            .iter_mut()
            .find(|g| matches_set(&g.device_guids, &group.device_guids))
        {
            *existing = group;
        } else {
            self.groups.push(group);
        }
    }
}

/// Parsed binary `SavedGames/pf*.rbr` save file (`RBR!0x0049ea80`, writer `0x0049ec70`).
#[derive(Debug, Clone, PartialEq)]
pub struct BinaryRbrProfile {
    pub version: u32,
    pub game_mode: u32,
    pub current_index: u32,
    pub entries: Vec<BinaryRbrProfileEntry>,
    pub has_season: bool,
    /// Decoded `ECAP` (`'PACE'`) chunk if present in header (`RBR!0x005887b0`).
    pub pacenotes: Option<RbrPacenoteSettings>,
    /// Decoded `PSID` (`'DISP'`) chunk if present in header (`RBR!0x00587930`).
    pub display: Option<RbrDisplaySettings>,
    /// Decoded `EMAC` (`'CAME'`) chunk if present in header (`RBR!0x00587e70`).
    pub camera: Option<RbrCameraSettings>,
    /// Decoded `NUOS` (`'SOUN'`) chunk if present in header (`RBR!0x005882d0`).
    pub sound: Option<RbrSoundSettings>,
    /// Decoded first `RAEG` (`'GEAR'`) chunk if present in header (`RBR!0x00589080`).
    pub gears: Option<RbrGearSettings>,
    /// Decoded second `RAEG` (`SForceFeedBackSettings`) chunk if present (`RBR!0x00589310`).
    pub ffb: Option<RbrFfbProfileSettings>,
    /// Per-player active driving camera mode IDs from `PMAC` (`RBR!0x00567d40`; default `[4; 4]`).
    pub player_camera_modes: [u32; 4],
    /// Preserved raw `SMenuSettings` + `FNOC` header block (`plain[12..prof_pos]`, 408 bytes in v5).
    pub header_raw: Vec<u8>,
    /// Preserved raw 800-byte `TLIF..ELIF` input filter curves (`RBR!0x0048c0a0`).
    pub input_filters_raw: Option<[u8; 800]>,
    /// Preserved raw serialized season + setup + damage payload between `has_season` and `PFOE`.
    pub season_tail_raw: Vec<u8>,
}

impl BinaryRbrProfile {
    /// Decrypts, checksum-verifies, and parses a retail 155,648-byte `pf*.rbr` file.
    pub fn parse(encrypted: &[u8]) -> Result<Self> {
        if encrypted.len() != BINARY_RBR_PROFILE_SIZE {
            return Err(FormatError::InvalidData {
                context: "pf*.rbr",
                detail: format!(
                    "expected {} bytes, got {}",
                    BINARY_RBR_PROFILE_SIZE,
                    encrypted.len()
                ),
            });
        }
        let mut plain = encrypted.to_vec();
        decrypt_rbr_save_bytes(&mut plain);
        let stored_crc = u32::from_le_bytes(plain[0..4].try_into().unwrap());
        let computed_crc = rbr_save_checksum(&plain[4..]);
        if stored_crc != computed_crc {
            return Err(FormatError::InvalidData {
                context: "pf*.rbr",
                detail: format!(
                    "checksum mismatch: stored {stored_crc:#010x}, computed {computed_crc:#010x}"
                ),
            });
        }
        let version = u32::from_le_bytes(plain[4..8].try_into().unwrap());
        if version != BINARY_RBR_PROFILE_VERSION {
            return Err(FormatError::UnsupportedVersion {
                format: "pf*.rbr",
                version,
            });
        }
        let game_mode = u32::from_le_bytes(plain[8..12].try_into().unwrap());

        // Locate the `FORP` (`'PROF'`) manager block (offset `420` on vanilla v5 saves, scanned
        // within the first 2 KiB header region for resilience).
        let prof_pos = plain[12..2048]
            .windows(4)
            .position(|w| w == b"FORP")
            .map(|rel| 12 + rel)
            .ok_or_else(|| FormatError::InvalidData {
                context: "pf*.rbr",
                detail: "missing FORP ('PROF') profile block tag".to_string(),
            })?;
        let mut cur = prof_pos + 4;
        let read_u32 = |buf: &[u8], off: &mut usize| -> Result<u32> {
            let end = off.checked_add(4).ok_or(FormatError::UnexpectedEof {
                offset: *off,
                needed: 4,
                available: 0,
            })?;
            if end > buf.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: *off,
                    needed: 4,
                    available: buf.len().saturating_sub(*off),
                });
            }
            let v = u32::from_le_bytes(buf[*off..end].try_into().unwrap());
            *off = end;
            Ok(v)
        };
        let count = read_u32(&plain, &mut cur)? as usize;
        if count > 4 {
            return Err(FormatError::InvalidData {
                context: "pf*.rbr",
                detail: format!("profile count {count} exceeds retail maximum 4"),
            });
        }
        let current_index = read_u32(&plain, &mut cur)?;
        let mut entries = Vec::with_capacity(count);
        for _ in 0..count {
            // `CProfile::Deserialize` (`RBR!0x0059a4d0`, 1016 bytes per entry; writer is `0x0059a380`):
            // 32 B name + 17*4 B school medals + 4 B w468 + 15*4 B counters + 4 B record_count
            // + 37*20 B records + 4 B marker (100) + 100 B unlock flags + 4 B `FORP` end tag.
            if cur + 1016 > plain.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: cur,
                    needed: 1016,
                    available: plain.len().saturating_sub(cur),
                });
            }
            let raw_name = &plain[cur..cur + 32];
            let nul = raw_name.iter().position(|&b| b == 0).unwrap_or(32);
            let name = crate::reader::decode_latin1(&raw_name[..nul]).trim().to_string();
            cur += 32;

            let mut school_medals = [0u8; RALLY_SCHOOL_LESSON_COUNT];
            for slot in &mut school_medals {
                *slot = read_u32(&plain, &mut cur)?.min(4) as u8;
            }
            let raw_w468 = read_u32(&plain, &mut cur)?;
            let mut raw_counters = [0u32; 15];
            for c in &mut raw_counters {
                *c = read_u32(&plain, &mut cur)?;
            }
            let record_count = read_u32(&plain, &mut cur)?;
            let raw_records = plain[cur..cur + 37 * 20].to_vec();
            cur += 37 * 20; // 37 records × 5 words
            let marker = read_u32(&plain, &mut cur)?;
            if marker != 100 {
                return Err(FormatError::InvalidData {
                    context: "pf*.rbr",
                    detail: format!("invalid E69Profile marker {marker}, expected 100"),
                });
            }
            let mut unlocked_mask = [0u8; PROFILE_UNLOCK_SLOT_COUNT];
            unlocked_mask.copy_from_slice(&plain[cur..cur + PROFILE_UNLOCK_SLOT_COUNT]);
            cur += PROFILE_UNLOCK_SLOT_COUNT;
            if &plain[cur..cur + 4] != b"FORP" {
                return Err(FormatError::InvalidData {
                    context: "pf*.rbr",
                    detail: format!(
                        "missing trailing FORP end tag at offset {cur:#x} (got {:02x?})",
                        &plain[cur..cur + 4]
                    ),
                });
            }
            cur += 4;
            entries.push(BinaryRbrProfileEntry {
                name,
                school_medals,
                unlocked_mask,
                record_count,
                raw_w468,
                raw_counters,
                raw_records,
            });
        }
        // Optional `TLIF` + 800 B input filter block + `ELIF` (`RBR!0x0048bd60`,
        // reader counterpart to `0x0048c0a0`).
        let mut input_filters_raw: Option<[u8; 800]> = None;
        if plain.get(cur..cur + 4) == Some(b"TLIF")
            && cur + 808 <= plain.len()
            && plain.get(cur + 804..cur + 808) == Some(b"ELIF")
        {
            let mut filt = [0u8; 800];
            filt.copy_from_slice(&plain[cur + 4..cur + 804]);
            input_filters_raw = Some(filt);
            cur += 808;
        }

        // Check `PMAC` camera block + season flag (`0` = none, nonzero = season present).
        let mut player_camera_modes = [4u32; 4];
        let mut has_season = false;
        let mut season_tail_raw = Vec::new();
        if let Some(rel) = plain[cur..cur.saturating_add(2048).min(plain.len())]
            .windows(4)
            .position(|w| w == b"PMAC")
        {
            let pmac_off = cur + rel;
            if pmac_off + 24 <= plain.len() {
                for (i, slot) in player_camera_modes.iter_mut().enumerate() {
                    let o = pmac_off + 4 + i * 4;
                    *slot = u32::from_le_bytes(plain[o..o + 4].try_into().unwrap());
                }
                let flag_off = pmac_off + 20;
                has_season =
                    u32::from_le_bytes(plain[flag_off..flag_off + 4].try_into().unwrap()) != 0;
                let tail_start = flag_off + 4;
                if has_season
                    && let Some(pfoe_rel) = plain[tail_start..]
                        .windows(4)
                        .rposition(|w| w == b"PFOE")
                {
                    season_tail_raw = plain[tail_start..tail_start + pfoe_rel].to_vec();
                }
            }
        }

        let read_word_u32 = |buf: &[u8], off: usize| -> u32 {
            u32::from_le_bytes(buf[off..off + 4].try_into().unwrap())
        };
        let read_word_f32 = |buf: &[u8], off: usize, default: f32| -> f32 {
            let v = f32::from_le_bytes(buf[off..off + 4].try_into().unwrap());
            if v.is_finite() { v } else { default }
        };

        // Decode optional `SMenuSettings` binary chunks in `plain[12..prof_pos]`.
        // Missing chunks cleanly yield `None` so synthetic minimal test headers stay valid.
        let header = &plain[12..prof_pos];
        let pacenotes = header
            .windows(4)
            .position(|w| w == b"ECAP")
            .filter(|&rel| rel + 60 <= header.len())
            .map(|rel| {
                let b = &header[rel + 4..rel + 60];
                RbrPacenoteSettings {
                    stack_count: read_word_u32(b, 0).min(4) as u8,
                    show_checkpoint_times: read_word_u32(b, 4) != 0,
                    show_clock: read_word_u32(b, 8) != 0,
                    show_hud_sub_element: read_word_u32(b, 12) != 0,
                    show_3d_markers: read_word_u32(b, 16) != 0,
                    enabled: read_word_u32(b, 20) != 0,
                    show_distance: read_word_u32(b, 28) != 0,
                    show_distance_countdown: read_word_u32(b, 32) != 0,
                    // Retail wire-order quirk (`0x00588420`/`0x005887b0`): slot 10 (`+0x38`) precedes slot 11 (`+0x34`).
                    show_2d_stack: read_word_u32(b, 40) != 0,
                    callout_lead_s: read_word_f32(b, 44, 4.0).clamp(0.05, 8.0),
                    min_callout_speed_kmh: read_word_f32(b, 52, 25.0).max(0.0),
                }
            });
        let display = header
            .windows(4)
            .position(|w| w == b"PSID")
            .filter(|&rel| rel + 80 <= header.len())
            .map(|rel| {
                let b = &header[rel + 4..rel + 80];
                RbrDisplaySettings {
                    digidash_enabled: read_word_u32(b, 13 * 4) != 0,
                    digidash_full: read_word_u32(b, 14 * 4) != 0,
                    // Retail `0x005878d7` / `0x00587a75` float-in-int quirk: any nonzero u32 means metric (km/h).
                    metric_units: read_word_u32(b, 18 * 4) != 0,
                }
            });
        let camera = header
            .windows(4)
            .position(|w| w == b"EMAC")
            .filter(|&rel| rel + 48 <= header.len())
            .map(|rel| {
                let b = &header[rel + 4..rel + 48];
                RbrCameraSettings {
                    radius_m: read_word_f32(b, 0, 4.4).clamp(1.5, 12.0),
                    angle_deg: read_word_f32(b, 4, 13.0).clamp(1.0, 45.0),
                    view_angle_deg: read_word_f32(b, 8, 11.0).clamp(0.0, 45.0),
                    orbit_yaw_rad: read_word_f32(b, 12, 0.0),
                    max_dist_slack_m: read_word_f32(b, 16, 1.0).clamp(0.0, 10.0),
                    fov_deg: read_word_f32(b, 24, 75.0).clamp(30.0, 120.0),
                    min_dist_clamp_m: read_word_f32(b, 28, 3.0).clamp(0.5, 10.0),
                    lag_divisor_s: read_word_f32(b, 32, 0.8).clamp(0.05, 5.0),
                    // Trailing u32 slots 9 & 10 (`+0x1c` & `+0x24`, `0x00587b40`/`0x00587e70`).
                    rigid_follow: read_word_u32(b, 36) != 0,
                    debug_overlay: read_word_u32(b, 40) != 0,
                }
            });
        let sound = header
            .windows(4)
            .position(|w| w == b"NUOS")
            .filter(|&rel| rel + 44 <= header.len())
            .map(|rel| {
                let b = &header[rel + 4..rel + 44];
                RbrSoundSettings {
                    eng_vol: read_word_f32(b, 4, 0.90).clamp(0.0, 1.0),
                    codrv_vol: read_word_f32(b, 8, 0.90).clamp(0.0, 1.0),
                    eff_vol: read_word_f32(b, 12, 0.90).clamp(0.0, 1.0),
                    mus_vol: read_word_f32(b, 16, 0.90).clamp(0.0, 1.0),
                    tire_vol: read_word_f32(b, 20, 0.90).clamp(0.0, 1.0),
                    rplmus_vol: read_word_f32(b, 24, 0.90).clamp(0.0, 1.0),
                    audio_filter_mode: read_word_u32(b, 32),
                    language_id: read_word_u32(b, 36),
                    force_in_car_sound: false,
                }
            });
        let gear_pos = header
            .windows(4)
            .position(|w| w == b"RAEG")
            .filter(|&rel| rel + 20 <= header.len());
        let gears = gear_pos.map(|rel| {
            let b = &header[rel + 4..rel + 20];
            RbrGearSettings {
                auto_gears: read_word_u32(b, 0) != 0,
                neutral_lock: read_word_u32(b, 4) != 0,
                clutch_help: read_word_u32(b, 8) != 0,
                gear_protection: read_word_u32(b, 12) != 0,
            }
        });
        let ffb = gear_pos
            .and_then(|first| {
                let after = first + 20;
                header
                    .get(after..)?
                    .windows(4)
                    .position(|w| w == b"RAEG")
                    .map(|rel| after + rel)
            })
            .filter(|&rel| rel + 20 <= header.len())
            .map(|rel| {
                let b = &header[rel + 4..rel + 20];
                RbrFfbProfileSettings {
                    enabled: read_word_u32(b, 0) != 0,
                    strength: read_word_f32(b, 4, 1.0).clamp(0.0, 1.0),
                    invert_direction: read_word_u32(b, 8) == 0,
                    autocenter: read_word_u32(b, 12) != 0,
                }
            });

        Ok(Self {
            version,
            game_mode,
            current_index,
            entries,
            has_season,
            pacenotes,
            display,
            camera,
            sound,
            gears,
            ffb,
            player_camera_modes,
            header_raw: header.to_vec(),
            input_filters_raw,
            season_tail_raw,
        })
    }

    /// Serializes this profile into an exact `0x26000`-byte encrypted retail `SavedGames/pf*.rbr`
    /// save file with `CCRC32` checksum (`RBR!0x0049ec70`, `0x00490c00`, `0x0055cc70`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0049ec70, rbr_sse_non4gb:0x0059a380, rbr_sse_non4gb:0x0048c0a0, rbr_sse_non4gb:0x00567d40
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut plain = vec![0u8; BINARY_RBR_PROFILE_SIZE];
        plain[4..8].copy_from_slice(&self.version.to_le_bytes());
        plain[8..12].copy_from_slice(&self.game_mode.to_le_bytes());

        // Build or patch the 408-byte `SMenuSettings` + `FNOC` header block (`0x000c..0x01a4`).
        let mut hdr = if !self.header_raw.is_empty() {
            self.header_raw.clone()
        } else {
            let mut h = vec![0u8; 408];
            h[0..4].copy_from_slice(&3u32.to_le_bytes()); // settings_ver = 3
            h[12..16].copy_from_slice(b"TESQ");
            h[16..20].copy_from_slice(b"ITPO");
            h[32..36].copy_from_slice(b"LAUD");
            h[40..44].copy_from_slice(b"TNOC");
            h[68..72].copy_from_slice(b"ECAP");
            h[128..132].copy_from_slice(b"PSID");
            h[208..212].copy_from_slice(b"EMAC");
            h[256..260].copy_from_slice(b"NUOS");
            h[300..304].copy_from_slice(b"RAEG");
            h[320..324].copy_from_slice(b"RAEG");
            h[340..344].copy_from_slice(b"NOCP");
            h[352..356].copy_from_slice(b"FNOC");
            h
        };
        let patch_u32 = |buf: &mut [u8], off: usize, v: u32| {
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
        };
        let patch_f32 = |buf: &mut [u8], off: usize, v: f32| {
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
        };
        let patch_bool_preserving = |buf: &mut [u8], off: usize, b: bool| {
            let cur_v = u32::from_le_bytes(buf[off..off + 4].try_into().unwrap());
            if (cur_v != 0) != b {
                patch_u32(buf, off, u32::from(b));
            }
        };

        if let Some(p) = self.pacenotes
            && let Some(rel) = hdr.windows(4).position(|w| w == b"ECAP")
            && rel + 60 <= hdr.len()
        {
            let b = &mut hdr[rel + 4..rel + 60];
            patch_u32(b, 0, u32::from(p.stack_count.min(4)));
            patch_bool_preserving(b, 4, p.show_checkpoint_times);
            patch_bool_preserving(b, 8, p.show_clock);
            patch_bool_preserving(b, 12, p.show_hud_sub_element);
            patch_bool_preserving(b, 16, p.show_3d_markers);
            patch_bool_preserving(b, 20, p.enabled);
            patch_bool_preserving(b, 28, p.show_distance);
            patch_bool_preserving(b, 32, p.show_distance_countdown);
            patch_bool_preserving(b, 40, p.show_2d_stack);
            patch_f32(b, 44, p.callout_lead_s);
            patch_f32(b, 52, p.min_callout_speed_kmh);
        }
        if let Some(d) = self.display
            && let Some(rel) = hdr.windows(4).position(|w| w == b"PSID")
            && rel + 80 <= hdr.len()
        {
            let b = &mut hdr[rel + 4..rel + 80];
            patch_bool_preserving(b, 13 * 4, d.digidash_enabled);
            patch_bool_preserving(b, 14 * 4, d.digidash_full);
            patch_bool_preserving(b, 18 * 4, d.metric_units);
        }
        if let Some(c) = self.camera
            && let Some(rel) = hdr.windows(4).position(|w| w == b"EMAC")
            && rel + 48 <= hdr.len()
        {
            let b = &mut hdr[rel + 4..rel + 48];
            patch_f32(b, 0, c.radius_m);
            patch_f32(b, 4, c.angle_deg);
            patch_f32(b, 8, c.view_angle_deg);
            patch_f32(b, 12, c.orbit_yaw_rad);
            patch_f32(b, 16, c.max_dist_slack_m);
            patch_f32(b, 24, c.fov_deg);
            patch_f32(b, 28, c.min_dist_clamp_m);
            patch_f32(b, 32, c.lag_divisor_s);
            patch_bool_preserving(b, 36, c.rigid_follow);
            patch_bool_preserving(b, 40, c.debug_overlay);
        }
        if let Some(s) = self.sound
            && let Some(rel) = hdr.windows(4).position(|w| w == b"NUOS")
            && rel + 44 <= hdr.len()
        {
            let b = &mut hdr[rel + 4..rel + 44];
            patch_f32(b, 4, s.eng_vol);
            patch_f32(b, 8, s.codrv_vol);
            patch_f32(b, 12, s.eff_vol);
            patch_f32(b, 16, s.mus_vol);
            patch_f32(b, 20, s.tire_vol);
            patch_f32(b, 24, s.rplmus_vol);
            patch_u32(b, 32, s.audio_filter_mode);
            patch_u32(b, 36, s.language_id);
        }
        let first_gear = hdr
            .windows(4)
            .position(|w| w == b"RAEG")
            .filter(|&rel| rel + 20 <= hdr.len());
        if let (Some(g), Some(rel)) = (self.gears, first_gear) {
            let b = &mut hdr[rel + 4..rel + 20];
            patch_bool_preserving(b, 0, g.auto_gears);
            patch_bool_preserving(b, 4, g.neutral_lock);
            patch_bool_preserving(b, 8, g.clutch_help);
            patch_bool_preserving(b, 12, g.gear_protection);
        }
        if let (Some(f), Some(first)) = (self.ffb, first_gear) {
            let after = first + 20;
            if let Some(rel) = hdr
                .get(after..)
                .and_then(|s| s.windows(4).position(|w| w == b"RAEG"))
                .map(|r| after + r)
                .filter(|&r| r + 20 <= hdr.len())
            {
                let b = &mut hdr[rel + 4..rel + 20];
                patch_bool_preserving(b, 0, f.enabled);
                patch_f32(b, 4, f.strength);
                patch_bool_preserving(b, 8, !f.invert_direction);
                patch_bool_preserving(b, 12, f.autocenter);
            }
        }

        let mut cur = 12usize;
        let write_slice = |dst: &mut [u8], pos: &mut usize, src: &[u8]| {
            let end = (*pos + src.len()).min(dst.len());
            let n = end.saturating_sub(*pos);
            dst[*pos..*pos + n].copy_from_slice(&src[..n]);
            *pos += n;
        };
        write_slice(&mut plain, &mut cur, &hdr);

        // `FORP` profile manager block (`0x0059a770` / `0x0059a380`).
        let count = self.entries.len().min(4);
        write_slice(&mut plain, &mut cur, b"FORP");
        write_slice(&mut plain, &mut cur, &(count as u32).to_le_bytes());
        write_slice(&mut plain, &mut cur, &self.current_index.to_le_bytes());
        for entry in self.entries.iter().take(count) {
            let mut name_buf = [0u8; 32];
            let nb: Vec<u8> = entry
                .name
                .chars()
                .map(|c| if (c as u32) <= 0xFF { c as u8 } else { b'?' })
                .collect();
            let copy_len = nb.len().min(31);
            name_buf[..copy_len].copy_from_slice(&nb[..copy_len]);
            write_slice(&mut plain, &mut cur, &name_buf);
            for &m in &entry.school_medals {
                write_slice(&mut plain, &mut cur, &u32::from(m).to_le_bytes());
            }
            write_slice(&mut plain, &mut cur, &entry.raw_w468.to_le_bytes());
            for &c in &entry.raw_counters {
                write_slice(&mut plain, &mut cur, &c.to_le_bytes());
            }
            write_slice(&mut plain, &mut cur, &entry.record_count.to_le_bytes());
            let mut rec_buf = [0u8; 37 * 20];
            let rec_copy = entry.raw_records.len().min(rec_buf.len());
            rec_buf[..rec_copy].copy_from_slice(&entry.raw_records[..rec_copy]);
            write_slice(&mut plain, &mut cur, &rec_buf);
            write_slice(&mut plain, &mut cur, &100u32.to_le_bytes());
            write_slice(&mut plain, &mut cur, &entry.unlocked_mask);
            write_slice(&mut plain, &mut cur, b"FORP");
        }

        // `TLIF` + 800 B input filter curves + `ELIF` (`RBR!0x0048bb70`, `0x0048c0a0`, `A1-O3-5`):
        // default 20 × 40 B channel slots initialize `curve_c1` (`+0x0c`) to `1.0f32` (`0x3f800000`).
        let filt = self
            .input_filters_raw
            .unwrap_or_else(default_tlif_input_filters_raw);
        write_slice(&mut plain, &mut cur, b"TLIF");
        write_slice(&mut plain, &mut cur, &filt);
        write_slice(&mut plain, &mut cur, b"ELIF");

        // `PMAC` per-player camera modes (`0x00567d40`).
        write_slice(&mut plain, &mut cur, b"PMAC");
        for &m in &self.player_camera_modes {
            write_slice(&mut plain, &mut cur, &m.to_le_bytes());
        }

        // Season flag + optional raw season/damage/setup tail.
        let season_flag = u32::from(self.has_season);
        write_slice(&mut plain, &mut cur, &season_flag.to_le_bytes());
        if self.has_season && !self.season_tail_raw.is_empty() {
            write_slice(&mut plain, &mut cur, &self.season_tail_raw);
        }

        // End-of-file-profile marker `PFOE` (`'EOFP'`).
        write_slice(&mut plain, &mut cur, b"PFOE");

        let crc = rbr_save_checksum(&plain[4..]);
        plain[0..4].copy_from_slice(&crc.to_le_bytes());
        encrypt_rbr_save_bytes(&mut plain);
        plain
    }

    /// Returns the currently selected profile entry, falling back to slot 0.
    #[must_use]
    pub fn active_entry(&self) -> Option<&BinaryRbrProfileEntry> {
        self.entries
            .get(self.current_index as usize)
            .or_else(|| self.entries.first())
    }
}

/// Builds the retail default 800-byte `TLIF..ELIF` input filter block (`RBR!0x0048bb70`,
/// `0x0048c0a0`, `A1-O3-5`): 20 × 40-byte channel slots where `curve_c1` at `+0x0c` is initialized
/// to `1.0f32` (`0x3f800000`) and all other fields are zero.
#[must_use]
pub fn default_tlif_input_filters_raw() -> [u8; 800] {
    let mut raw = [0u8; 800];
    let one = 1.0f32.to_le_bytes();
    for slot in 0..20 {
        let off = slot * 40 + 12;
        raw[off..off + 4].copy_from_slice(&one);
    }
    raw
}

/// Retail fixed byte size of `SavedGames/pfresult.rst` (`0x4000` = `16,384` B, `RBR!0x0049dff0`).
pub const BINARY_MENU_RESULT_BYTES: usize = 0x4000;
/// Retail number of stage best-time records written by `CMenuSaving::WriteToBinStream` (`0x00585ad0`).
pub const BINARY_MENU_RESULT_RECORD_COUNT: usize = 37;
/// Retail magic tag bracketing the record table in `pfresult.rst` (`0x00585b0f`/`0x00585c8f`).
pub const BINARY_MENU_RESULT_MAGIC: [u8; 4] = *b"UNEM";

/// Single 52-byte (`0x34` B) stage best-time entry stored inside `SavedGames/pfresult.rst`
/// (`rbr_sse_non4gb:0x00585ad0`, `0x00585c10`, consumed by `0x00567330`).
///
/// Provenance: rbr_sse_non4gb:0x00585ad0, rbr_sse_non4gb:0x00585c10
#[derive(Debug, Clone, PartialEq)]
pub struct BinaryMenuResultRecord {
    pub stage_id: u32,
    pub car_id: u32,
    pub cp1_s: f32,
    pub cp2_s: f32,
    pub finish_s: f32,
    pub driver_name: [u8; 32],
}

impl Default for BinaryMenuResultRecord {
    fn default() -> Self {
        Self {
            stage_id: 0,
            car_id: 0,
            cp1_s: 0.0,
            cp2_s: 0.0,
            finish_s: 0.0,
            driver_name: [0u8; 32],
        }
    }
}

impl BinaryMenuResultRecord {
    /// Returns the NUL-terminated Latin-1 driver name string.
    #[must_use]
    pub fn driver_name_str(&self) -> String {
        let end = self
            .driver_name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.driver_name.len());
        self.driver_name[..end].iter().map(|&b| char::from(b)).collect()
    }

    /// Writes `name` (Latin-1, truncated to 31 bytes + NUL) into `driver_name`.
    pub fn set_driver_name(&mut self, name: &str) {
        self.driver_name = [0u8; 32];
        for (dst, ch) in self.driver_name[..31].iter_mut().zip(name.chars()) {
            let code = ch as u32;
            *dst = if code <= 0xFF { code as u8 } else { b'?' };
        }
    }
}

/// Retail binary `SavedGames/pfresult.rst` (`'UNEM'` 16,384-byte stage records file,
/// `rbr_sse_non4gb:0x00585ad0` writer & `0x00585c10` reader).
///
/// Binary layout:
/// - `0x0000..0x0004`: CRC32 (`rbr_save_checksum(&buf[4..0x4000])`)
/// - `0x0004..0x0008`: `b"UNEM"`
/// - `0x0008..0x000c`: record count (`37u32` = `0x25`)
/// - `0x000c..0x0790`: `count × 52 B` [`BinaryMenuResultRecord`] entries
/// - `0x0790..0x0794`: trailing `b"UNEM"`
/// - `0x0794..0x4000`: zero padding
///
/// Provenance: rbr_sse_non4gb:0x00585ad0, rbr_sse_non4gb:0x00585c10
#[derive(Debug, Clone, PartialEq)]
pub struct BinaryMenuResultFile {
    pub records: Vec<BinaryMenuResultRecord>,
}

impl Default for BinaryMenuResultFile {
    fn default() -> Self {
        Self {
            records: vec![BinaryMenuResultRecord::default(); BINARY_MENU_RESULT_RECORD_COUNT],
        }
    }
}

impl BinaryMenuResultFile {
    /// Parses a binary `pfresult.rst` buffer (`rbr_sse_non4gb:0x00585c10`), verifying the leading
    /// CRC32 over `&data[4..]` and both `'UNEM'` magic tags.
    ///
    /// Provenance: rbr_sse_non4gb:0x00585c10
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 16 {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed: 16,
                available: data.len(),
            });
        }
        let stored_crc = u32::from_le_bytes(data[0..4].try_into().unwrap());
        let expected_crc = rbr_save_checksum(&data[4..]);
        if stored_crc != expected_crc {
            return Err(FormatError::InvalidData {
                context: "pfresult.rst",
                detail: format!(
                    "CRC32 mismatch: stored=0x{stored_crc:08x} computed=0x{expected_crc:08x}"
                ),
            });
        }
        if data[4..8] != BINARY_MENU_RESULT_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "UNEM",
                actual: String::from_utf8_lossy(&data[4..8]).into_owned(),
            });
        }
        let count = u32::from_le_bytes(data[8..12].try_into().unwrap()) as usize;
        let tail_off = 12usize
            .checked_add(count.checked_mul(52).ok_or_else(|| FormatError::InvalidData {
                context: "pfresult.rst",
                detail: format!("record count overflow: {count}"),
            })?)
            .ok_or_else(|| FormatError::InvalidData {
                context: "pfresult.rst",
                detail: "record offset overflow".to_string(),
            })?;
        if tail_off + 4 > data.len() {
            return Err(FormatError::UnexpectedEof {
                offset: tail_off,
                needed: 4,
                available: data.len().saturating_sub(tail_off),
            });
        }
        let mut records = Vec::with_capacity(count);
        for i in 0..count {
            let base = 12 + i * 52;
            let stage_id = u32::from_le_bytes(data[base..base + 4].try_into().unwrap());
            let car_id = u32::from_le_bytes(data[base + 4..base + 8].try_into().unwrap());
            let cp1_s = f32::from_le_bytes(data[base + 8..base + 12].try_into().unwrap());
            let cp2_s = f32::from_le_bytes(data[base + 12..base + 16].try_into().unwrap());
            let finish_s = f32::from_le_bytes(data[base + 16..base + 20].try_into().unwrap());
            let mut driver_name = [0u8; 32];
            driver_name.copy_from_slice(&data[base + 20..base + 52]);
            records.push(BinaryMenuResultRecord {
                stage_id,
                car_id,
                cp1_s,
                cp2_s,
                finish_s,
                driver_name,
            });
        }
        if data[tail_off..tail_off + 4] != BINARY_MENU_RESULT_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "UNEM",
                actual: String::from_utf8_lossy(&data[tail_off..tail_off + 4]).into_owned(),
            });
        }
        Ok(Self { records })
    }

    /// Serializes into retail's exact `0x4000`-byte `pfresult.rst` layout (`rbr_sse_non4gb:0x00585ad0`)
    /// with 37 fixed slots, bracketing `'UNEM'` tags, zero-padding, and leading CRC32.
    ///
    /// Provenance: rbr_sse_non4gb:0x00585ad0
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut buf = vec![0u8; BINARY_MENU_RESULT_BYTES];
        buf[4..8].copy_from_slice(&BINARY_MENU_RESULT_MAGIC);
        buf[8..12].copy_from_slice(&(BINARY_MENU_RESULT_RECORD_COUNT as u32).to_le_bytes());
        for i in 0..BINARY_MENU_RESULT_RECORD_COUNT {
            let rec = self.records.get(i);
            let base = 12 + i * 52;
            if let Some(r) = rec {
                buf[base..base + 4].copy_from_slice(&r.stage_id.to_le_bytes());
                buf[base + 4..base + 8].copy_from_slice(&r.car_id.to_le_bytes());
                buf[base + 8..base + 12].copy_from_slice(&r.cp1_s.to_le_bytes());
                buf[base + 12..base + 16].copy_from_slice(&r.cp2_s.to_le_bytes());
                buf[base + 16..base + 20].copy_from_slice(&r.finish_s.to_le_bytes());
                buf[base + 20..base + 52].copy_from_slice(&r.driver_name);
            }
        }
        let tail_off = 12 + BINARY_MENU_RESULT_RECORD_COUNT * 52;
        buf[tail_off..tail_off + 4].copy_from_slice(&BINARY_MENU_RESULT_MAGIC);
        let crc = rbr_save_checksum(&buf[4..]);
        buf[0..4].copy_from_slice(&crc.to_le_bytes());
        buf
    }
}

/// Number of Rally School exercises in RBR (`0x11 = 17`; `RBR!0x0059a950` lines 528-534).
pub const RALLY_SCHOOL_LESSON_COUNT: usize = 17;
/// Number of stage/car unlock flags in RBR's profile unlock table (`0x19 * 4 = 100`; `RBR!0x0059a950`).
pub const PROFILE_UNLOCK_SLOT_COUNT: usize = 100;

/// Persistent driver career profile supporting both shipped `SavedGames/pf*.rbr` discovery
/// (`RBR!0x004533f0`, `0x0049e230`) and native `.pro` profile persistence.
#[derive(Debug, Clone, PartialEq)]
pub struct DriverProfile {
    pub name: String,
    /// `true` when profile name matches RBR's famous `"mulligatawny"` all-unlock code
    /// (`RBR!0x0059a950`: sets all 100 unlock bytes to `1` and all 17 school medals to `4`).
    pub mulligatawny_unlocked: bool,
    /// Active RSF `Plugins/PaceNote/sounds/<voice_pack>` relative path (e.g. `"english/male/steve"`).
    pub voice_pack: String,
    /// Active RSF `Plugins/PaceNote/config/pacenotes/<style>.ini` style name (e.g. `"Numeric"`).
    pub pacenote_style: String,
    /// Co-driver callout lead time in seconds (`RBR!0x004783b0` `DAT_01660b74`, `0.5 s` per square; default `4.0 s`).
    pub pacenote_lead_s: f32,
    pub season_points: u32,
    pub stages_completed: u32,
    pub total_distance_km: f32,
    /// Per-lesson Rally School medal levels (`0` None .. `3` Gold, `4` Mulligatawny Platinum).
    pub school_medals: [u8; RALLY_SCHOOL_LESSON_COUNT],
    /// Persisted retail onboard/chase preferred camera mode (`{1=Chase, 3=Bumper, 4=Bonnet, 5=Cockpit}`,
    /// `RBR!0x00566340`, default `4`).
    pub preferred_camera_mode: u8,
    /// Per-profile gearbox & transmission settings (`RAEG` `'GEAR'` chunk, `RBR!0x00589080`).
    pub gear_settings: RbrGearSettings,
    /// Car & stage unlock flags (`1` = unlocked).
    pub unlocked_mask: [u8; PROFILE_UNLOCK_SLOT_COUNT],
    /// Pending newly unlocked item IDs queued by `unlock_item` (`RBR!0x0059a250`, `[esi+0x11c0]`).
    pub pending_unlock_ids: Vec<u8>,
    /// Source file path (`SavedGames/pf*.rbr` or `saves/profiles/*.pro`).
    pub source_path: Option<PathBuf>,
}

impl Default for DriverProfile {
    fn default() -> Self {
        Self::new("DRIVER")
    }
}

impl DriverProfile {
    /// Creates a new career profile, applying RBR's `"mulligatawny"` unlock table automatically
    /// when `name` matches case-insensitively (`RBR!0x0059a950`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0059a950
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let clean_name: String = name
            .into()
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-' || *c == ' ')
            .take(31)
            .collect();
        let final_name = if clean_name.trim().is_empty() {
            "DRIVER".to_string()
        } else {
            clean_name.trim().to_string()
        };
        let is_mull = final_name.eq_ignore_ascii_case("mulligatawny");
        let mut unlocked_mask = [0u8; PROFILE_UNLOCK_SLOT_COUNT];
        let mut school_medals = [0u8; RALLY_SCHOOL_LESSON_COUNT];
        if is_mull {
            unlocked_mask.fill(1);
            school_medals.fill(4);
        } else {
            // `A1-O5-5` (`RBR!0x0059a5e0` tail `0x0059a6be..0x0059a6ff`): retail initializes every
            // new non-Mulligatawny profile with starter cars `{3, 5, 6}`, starter stages
            // `{13, 20, 32, 41, 54, 62}`, and slots `73..=99` (`0x49..0x64`) unlocked.
            for idx in [3usize, 5, 6, 13, 20, 32, 41, 54, 62] {
                unlocked_mask[idx] = 1;
            }
            unlocked_mask[73..PROFILE_UNLOCK_SLOT_COUNT].fill(1);
        }
        Self {
            name: final_name,
            mulligatawny_unlocked: is_mull,
            voice_pack: "english/male/steve".to_string(),
            pacenote_style: "Numeric".to_string(),
            pacenote_lead_s: 4.0,
            season_points: 0,
            stages_completed: 0,
            total_distance_km: 0.0,
            school_medals,
            preferred_camera_mode: 4,
            gear_settings: RbrGearSettings::default(),
            unlocked_mask,
            pending_unlock_ids: Vec::new(),
            source_path: None,
        }
    }

    /// Marks `item_id` unlocked in [`Self::unlocked_mask`] (`RBR!0x0059a250`,
    /// `CProfile::UnlockItem`), returning `true` only on the initial `0 -> 1` transition and
    /// appending the newly unlocked ID to [`Self::pending_unlock_ids`].
    ///
    /// Provenance: rbr_sse_non4gb:0x0059a250
    pub fn unlock_item(&mut self, item_id: usize) -> bool {
        if item_id >= PROFILE_UNLOCK_SLOT_COUNT {
            return false;
        }
        let was_locked = self.unlocked_mask[item_id] == 0;
        self.unlocked_mask[item_id] = 1;
        if was_locked {
            self.pending_unlock_ids.push(item_id as u8);
            true
        } else {
            false
        }
    }

    /// Unlocks all 6 stage IDs belonging to a completed Career Season rally (`RBR!0x00599bf0`,
    /// `CProfile::UnlockRallyStages`, jump table `0x0059a22c`), returning only the stage IDs that
    /// transitioned `0 -> 1`.
    ///
    /// Mapping:
    /// - `0` (USA): `61..=66`
    /// - `1` (Finland): `10..=15`
    /// - `2` (Britain): `20..=25`
    /// - `3` (Australia): `31..=36`
    /// - `4` (Japan): `51..=56`
    /// - `5` (France): `41..=46`
    ///
    /// Provenance: rbr_sse_non4gb:0x00599bf0
    pub fn unlock_rally_stages(&mut self, rally_id: u8) -> Vec<u8> {
        let range = match rally_id {
            0 => 61u8..=66,
            1 => 10u8..=15,
            2 => 20u8..=25,
            3 => 31u8..=36,
            4 => 51u8..=56,
            5 => 41u8..=46,
            _ => return Vec::new(),
        };
        let mut newly = Vec::new();
        for stage_id in range {
            if self.unlock_item(usize::from(stage_id)) {
                newly.push(stage_id);
            }
        }
        newly
    }

    /// Evaluates Career Season car unlock milestones (`RBR!0x00566540` -> `0x0059a250`,
    /// `CGameflow::CheckSeasonCarUnlocks`), returning only newly unlocked car slot IDs:
    /// - `cumulative_points > 20` -> slot `1` (Hyundai Accent WRC)
    /// - `rally_rank_1based == 1` -> slot `4` (Peugeot 206 WRC)
    /// - `is_final_rally && champ_rank_1based == 1` -> slot `0` (Citroën Xsara WRC)
    ///
    /// Provenance: rbr_sse_non4gb:0x00566540, rbr_sse_non4gb:0x0059a250
    pub fn apply_season_car_unlocks(
        &mut self,
        cumulative_points: u32,
        rally_rank_1based: usize,
        is_final_rally: bool,
        champ_rank_1based: usize,
    ) -> Vec<u8> {
        let mut newly = Vec::new();
        if cumulative_points > 20 && self.unlock_item(1) {
            newly.push(1);
        }
        if rally_rank_1based == 1 && self.unlock_item(4) {
            newly.push(4);
        }
        if is_final_rally && champ_rank_1based == 1 && self.unlock_item(0) {
            newly.push(0);
        }
        newly
    }

    /// Formats RBR's canonical `SavedGames/` filename for a given profile slot kind (`RBR!0x0049e230`).
    ///
    /// Plain alphanumeric/`_` names keep exact retail filenames (`MULLIGATAWNY.pro`); names with
    /// punctuation or spaces (e.g. `"A-B"` vs `"AB"`) append a deterministic `-<crc32>` suffix
    /// using `'-'` (disjoint from plain `[A-Za-z0-9_]` names) so distinct profiles never collide.
    ///
    /// Provenance: rbr_sse_non4gb:0x0049e230
    #[must_use]
    pub fn canonical_rbr_filename(&self, kind: u32) -> String {
        let is_plain = !self.name.is_empty()
            && self
                .name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_');
        let slug = if is_plain {
            self.name.clone()
        } else {
            let base: String = self
                .name
                .chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_')
                .collect();
            let base = if base.is_empty() { "DRIVER" } else { base.as_str() };
            let hash = crate::replay::rbr_crc32(self.name.to_ascii_lowercase().as_bytes());
            format!("{base}-{hash:08x}")
        };
        match kind {
            1 => format!("pf{slug}.rbr"),
            2 => format!("{slug}.rpl"),
            4 => format!("pf{slug}.rst"),
            6 => format!("pf{slug}.acm"),
            _ => format!("{slug}.pro"),
        }
    }

    /// Saves this profile cleanly to a `.pro` INI file (creating parent directories if needed).
    pub fn save_pro(&self, path: &Path) -> std::io::Result<()> {
        let medals_csv: String = self
            .school_medals
            .iter()
            .map(u8::to_string)
            .collect::<Vec<_>>()
            .join(",");
        let unlocked_count: usize = self.unlocked_mask.iter().filter(|&&b| b != 0).count();
        let unlocked_items_csv: String = self
            .unlocked_mask
            .iter()
            .enumerate()
            .filter_map(|(idx, &b)| (b != 0).then_some(idx.to_string()))
            .collect::<Vec<_>>()
            .join(",");
        let out = format!(
            "[PROFILE]\n\
             Name = {}\n\
             Mulligatawny = {}\n\
             VoicePack = {}\n\
             PacenoteStyle = {}\n\
             PacenoteLeadSec = {:.2}\n\
             SeasonPoints = {}\n\
             StagesCompleted = {}\n\
             TotalDistanceKm = {:.2}\n\
             UnlockedCount = {}\n\
             UnlockedItems = {}\n\
             PreferredCameraMode = {}\n\
             GearAuto = {}\n\
             GearNeutralLock = {}\n\
             GearClutchHelp = {}\n\
             GearProtection = {}\n\
             SchoolMedals = {}\n",
            self.name,
            u8::from(self.mulligatawny_unlocked),
            self.voice_pack,
            self.pacenote_style,
            if self.pacenote_lead_s.is_finite() {
                self.pacenote_lead_s.clamp(0.05, 8.0)
            } else {
                2.5
            },
            self.season_points,
            self.stages_completed,
            self.total_distance_km.max(0.0),
            unlocked_count,
            unlocked_items_csv,
            if matches!(self.preferred_camera_mode, 1 | 3 | 4 | 5) {
                self.preferred_camera_mode
            } else {
                4
            },
            u8::from(self.gear_settings.auto_gears),
            u8::from(self.gear_settings.neutral_lock),
            u8::from(self.gear_settings.clutch_help),
            u8::from(self.gear_settings.gear_protection),
            medals_csv,
        );
        crate::ini::write_atomic_bytes(path, out.as_bytes())
    }

    /// Decodes a retail binary `SavedGames/pf*.rbr` buffer (`RBR!0x0049ea80`, `RF-11`).
    #[must_use]
    pub fn from_rbr_bytes(bytes: &[u8]) -> Option<Self> {
        let parsed = BinaryRbrProfile::parse(bytes).ok()?;
        let entry = parsed.active_entry()?;
        let mut prof = Self::new(entry.name.clone());
        prof.school_medals = entry.school_medals;
        prof.unlocked_mask = entry.unlocked_mask;
        // `A1-O5-6` (`RBR!0x00588420` `ECAP`, `0x00567d40` `PMAC`): propagate parsed pacenote lead
        // and player 0 default camera mode from binary `.rbr` profiles.
        if let Some(pn) = parsed.pacenotes {
            prof.pacenote_lead_s = pn.callout_lead_s;
        }
        if let Some(gears) = parsed.gears {
            prof.gear_settings = gears;
        }
        if let Ok(mode) = u8::try_from(parsed.player_camera_modes[0])
            && matches!(mode, 1 | 3 | 4 | 5)
        {
            prof.preferred_camera_mode = mode;
        }
        prof.mulligatawny_unlocked = prof.name.eq_ignore_ascii_case("mulligatawny")
            || prof.unlocked_mask.iter().all(|&b| b != 0);
        Some(prof)
    }

    /// Loads and decrypts a retail binary `SavedGames/pf*.rbr` file from disk (`RF-11`).
    #[must_use]
    pub fn load_rbr(path: &Path) -> Option<Self> {
        let bytes = fs::read(path).ok()?;
        let mut prof = Self::from_rbr_bytes(&bytes)?;
        prof.source_path = Some(path.to_path_buf());
        Some(prof)
    }

    /// Loads a `.pro` profile saved by [`Self::save_pro`].
    #[must_use]
    pub fn load_pro(path: &Path) -> Option<Self> {
        let bytes = fs::read(path).ok()?;
        let mut prof = Self::parse_pro_bytes(&bytes)?;
        prof.source_path = Some(path.to_path_buf());
        Some(prof)
    }

    /// Parses a `.pro` profile from raw bytes (UTF-8 with optional BOM or Latin-1 fallback).
    #[must_use]
    pub fn parse_pro_bytes(bytes: &[u8]) -> Option<Self> {
        let ini = match std::str::from_utf8(bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes))
        {
            Ok(utf8) => IniDoc::parse_str(utf8),
            Err(_) => IniDoc::parse_bytes(bytes),
        };
        let sec = ini.section("PROFILE")?;
        let name = sec.get_unquoted("Name")?.to_string();
        let mut prof = Self::new(name);
        if let Some(v) = sec.get_unquoted("VoicePack")
            && !v.trim().is_empty()
        {
            prof.voice_pack = v.trim().replace('\\', "/");
        }
        if let Some(v) = sec.get_unquoted("PacenoteStyle")
            && !v.trim().is_empty()
        {
            prof.pacenote_style = v.trim().to_string();
        }
        if let Some(v) = sec.get_f32("PacenoteLeadSec").filter(|v| v.is_finite()) {
            prof.pacenote_lead_s = v.clamp(0.05, 8.0);
        }
        if let Some(v) = sec.get_u32("SeasonPoints") {
            prof.season_points = v;
        }
        if let Some(v) = sec.get_u32("StagesCompleted") {
            prof.stages_completed = v;
        }
        if let Some(v) = sec.get_f32("TotalDistanceKm") {
            prof.total_distance_km = v.max(0.0);
        }
        if let Some(v) = sec.get_u32("PreferredCameraMode")
            && let Ok(mode) = u8::try_from(v)
            && matches!(mode, 1 | 3 | 4 | 5)
        {
            prof.preferred_camera_mode = mode;
        }
        if let Some(v) = sec.get_bool("GearAuto") {
            prof.gear_settings.auto_gears = v;
        }
        if let Some(v) = sec.get_bool("GearNeutralLock") {
            prof.gear_settings.neutral_lock = v;
        }
        if let Some(v) = sec.get_bool("GearClutchHelp") {
            prof.gear_settings.clutch_help = v;
        }
        if let Some(v) = sec.get_bool("GearProtection") {
            prof.gear_settings.gear_protection = v;
        }
        if let Some(csv) = sec.get_unquoted("UnlockedItems") {
            for tok in csv.split(',') {
                if let Ok(idx) = tok.trim().parse::<usize>()
                    && idx < PROFILE_UNLOCK_SLOT_COUNT
                {
                    prof.unlocked_mask[idx] = 1;
                }
            }
        }
        if let Some(csv) = sec.get_unquoted("SchoolMedals") {
            for (i, tok) in csv.split(',').enumerate().take(RALLY_SCHOOL_LESSON_COUNT) {
                if let Ok(m) = tok.trim().parse::<u8>() {
                    prof.school_medals[i] = prof.school_medals[i].max(m);
                }
            }
        }
        if sec.get_u32("Mulligatawny").unwrap_or(0) != 0 {
            prof.mulligatawny_unlocked = true;
            prof.unlocked_mask.fill(1);
            for m in &mut prof.school_medals {
                *m = (*m).max(4);
            }
        }
        Some(prof)
    }

    /// Discovers shipped `SavedGames/pf*.rbr` profiles (`RBR!0x004533f0`) and native
    /// `saves_dir/profiles/*.pro` career profiles, deduplicated case-insensitively by name.
    ///
    /// Provenance: rbr_sse_non4gb:0x004533f0, rbr_sse_non4gb:0x0049e230, rbr_sse_non4gb:0x0059a950
    #[must_use]
    pub fn discover_profiles(game_root: &Path, saves_dir: &Path) -> Vec<Self> {
        let mut out: Vec<Self> = Vec::new();
        let is_canonical_pro = |prof: &Self| -> bool {
            let expected = prof.canonical_rbr_filename(0);
            prof.source_path
                .as_deref()
                .and_then(|p| p.file_name())
                .and_then(|f| f.to_str())
                .is_some_and(|f| f.eq_ignore_ascii_case(&expected))
        };
        let mut push_unique = |prof: Self, prefer_canonical: bool| {
            if let Some(existing) = out
                .iter_mut()
                .find(|p| p.name.eq_ignore_ascii_case(&prof.name))
            {
                if prefer_canonical && is_canonical_pro(&prof) && !is_canonical_pro(existing) {
                    *existing = prof;
                }
            } else {
                out.push(prof);
            }
        };

        // 1. Native persisted `.pro` profiles first (they carry updated stats/voice pack prefs).
        let pro_dir = saves_dir.join("profiles");
        if let Ok(entries) = fs::read_dir(&pro_dir) {
            let mut paths: Vec<PathBuf> = entries
                .flatten()
                .map(|e| e.path())
                .filter(|p| {
                    p.extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| e.eq_ignore_ascii_case("pro"))
                })
                .collect();
            paths.sort();
            for p in paths {
                if let Some(prof) = Self::load_pro(&p) {
                    push_unique(prof, true);
                }
            }
        }

        // 2. Shipped retail `SavedGames/pf*.rbr` & `SavedGames/*.pro` profiles (`RBR!0x004533f0`).
        if let Some(sg_dir) = crate::vfs::resolve_path_ci(game_root, "SavedGames")
            && let Ok(entries) = fs::read_dir(&sg_dir)
        {
            let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
            paths.sort();
            for p in paths {
                let Some(ext) = p.extension().and_then(|e| e.to_str()) else {
                    continue;
                };
                if ext.eq_ignore_ascii_case("pro") {
                    if let Some(prof) = Self::load_pro(&p) {
                        push_unique(prof, false);
                    }
                    continue;
                }
                if !ext.eq_ignore_ascii_case("rbr") {
                    continue;
                }
                if let Some(prof) = Self::load_rbr(&p) {
                    push_unique(prof, false);
                    continue;
                }
                let Some(stem) = p.file_stem().and_then(|s| s.to_str()) else {
                    continue;
                };
                let raw_name = stem
                    .strip_prefix("pf")
                    .or_else(|| stem.strip_prefix("PF"))
                    .unwrap_or(stem);
                let mut prof = Self::new(raw_name);
                prof.source_path = Some(p);
                push_unique(prof, false);
            }
        }

        if out.is_empty() {
            out.push(Self::new("MULLIGATAWNY"));
        }
        out
    }
}

/// Interactive rebindable driving & mechanical actions (`RBR!0x0055d220`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BindAction {
    Throttle,
    Brake,
    SteerLeft,
    SteerRight,
    Handbrake,
    Clutch,
    ShiftUp,
    ShiftDown,
    IgnitionStarter,
    SpareTyre,
    CallForHelp,
    Wipers,
    Headlights,
    CycleCamera,
}

impl BindAction {
    pub const ALL: [Self; 14] = [
        Self::Throttle,
        Self::Brake,
        Self::SteerLeft,
        Self::SteerRight,
        Self::Handbrake,
        Self::Clutch,
        Self::ShiftUp,
        Self::ShiftDown,
        Self::IgnitionStarter,
        Self::SpareTyre,
        Self::CallForHelp,
        Self::Wipers,
        Self::Headlights,
        Self::CycleCamera,
    ];

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Throttle => "Key: Throttle",
            Self::Brake => "Key: Brake",
            Self::SteerLeft => "Key: Steer Left",
            Self::SteerRight => "Key: Steer Right",
            Self::Handbrake => "Key: Handbrake",
            Self::Clutch => "Key: Clutch Pedal",
            Self::ShiftUp => "Key: Shift Up",
            Self::ShiftDown => "Key: Shift Down",
            Self::IgnitionStarter => "Key: Ignition Starter",
            Self::SpareTyre => "Key: Change Spare Tyre",
            Self::CallForHelp => "Key: Call For Help",
            Self::Wipers => "Key: Windshield Wipers",
            Self::Headlights => "Key: Headlights",
            Self::CycleCamera => "Key: Cycle Camera",
        }
    }

    #[must_use]
    pub const fn ini_key(self) -> &'static str {
        match self {
            Self::Throttle => "Throttle",
            Self::Brake => "Brake",
            Self::SteerLeft => "SteerLeft",
            Self::SteerRight => "SteerRight",
            Self::Handbrake => "Handbrake",
            Self::Clutch => "Clutch",
            Self::ShiftUp => "ShiftUp",
            Self::ShiftDown => "ShiftDown",
            Self::IgnitionStarter => "IgnitionStarter",
            Self::SpareTyre => "SpareTyre",
            Self::CallForHelp => "CallForHelp",
            Self::Wipers => "Wipers",
            Self::Headlights => "Headlights",
            Self::CycleCamera => "CycleCamera",
        }
    }
}

/// Persisted keyboard/controller binding map (`saves/keybindings.ini`, `RBR!0x0055d220`).
///
/// Key identifiers match `winit::keyboard::KeyCode` debug names (e.g. `"KeyW"`, `"Space"`,
/// `"ShiftLeft"`, `"ArrowUp"`) so bindings remain portable across platforms.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlBindings {
    pub throttle: String,
    pub brake: String,
    pub steer_left: String,
    pub steer_right: String,
    pub handbrake: String,
    pub clutch: String,
    pub shift_up: String,
    pub shift_down: String,
    pub ignition_starter: String,
    pub spare_tyre: String,
    pub call_for_help: String,
    pub wipers: String,
    pub headlights: String,
    pub cycle_camera: String,
}

impl Default for ControlBindings {
    fn default() -> Self {
        Self {
            throttle: "KeyW".to_string(),
            brake: "KeyS".to_string(),
            steer_left: "KeyA".to_string(),
            steer_right: "KeyD".to_string(),
            handbrake: "Space".to_string(),
            clutch: "ShiftLeft".to_string(),
            shift_up: "KeyE".to_string(),
            shift_down: "KeyQ".to_string(),
            ignition_starter: "KeyX".to_string(),
            spare_tyre: "KeyP".to_string(),
            call_for_help: "KeyF".to_string(),
            wipers: "KeyV".to_string(),
            headlights: "KeyL".to_string(),
            cycle_camera: "KeyC".to_string(),
        }
    }
}

impl ControlBindings {
    #[must_use]
    pub fn get(&self, action: BindAction) -> &str {
        match action {
            BindAction::Throttle => &self.throttle,
            BindAction::Brake => &self.brake,
            BindAction::SteerLeft => &self.steer_left,
            BindAction::SteerRight => &self.steer_right,
            BindAction::Handbrake => &self.handbrake,
            BindAction::Clutch => &self.clutch,
            BindAction::ShiftUp => &self.shift_up,
            BindAction::ShiftDown => &self.shift_down,
            BindAction::IgnitionStarter => &self.ignition_starter,
            BindAction::SpareTyre => &self.spare_tyre,
            BindAction::CallForHelp => &self.call_for_help,
            BindAction::Wipers => &self.wipers,
            BindAction::Headlights => &self.headlights,
            BindAction::CycleCamera => &self.cycle_camera,
        }
    }

    fn set_raw(&mut self, action: BindAction, v: String) {
        match action {
            BindAction::Throttle => self.throttle = v,
            BindAction::Brake => self.brake = v,
            BindAction::SteerLeft => self.steer_left = v,
            BindAction::SteerRight => self.steer_right = v,
            BindAction::Handbrake => self.handbrake = v,
            BindAction::Clutch => self.clutch = v,
            BindAction::ShiftUp => self.shift_up = v,
            BindAction::ShiftDown => self.shift_down = v,
            BindAction::IgnitionStarter => self.ignition_starter = v,
            BindAction::SpareTyre => self.spare_tyre = v,
            BindAction::CallForHelp => self.call_for_help = v,
            BindAction::Wipers => self.wipers = v,
            BindAction::Headlights => self.headlights = v,
            BindAction::CycleCamera => self.cycle_camera = v,
        }
    }

    /// Assigns `key_name` to `action`, clearing any other action currently bound to the same key
    /// so no two actions collide on one physical key.
    pub fn set(&mut self, action: BindAction, key_name: impl Into<String>) {
        let v = key_name.into().trim().to_string();
        if !v.is_empty() {
            for other in BindAction::ALL {
                if other != action && self.get(other) == v {
                    self.set_raw(other, String::new());
                }
            }
        }
        self.set_raw(action, v);
    }

    /// Returns `true` when any action is currently bound to `key_name`.
    #[must_use]
    pub fn is_key_bound(&self, key_name: &str) -> bool {
        let needle = key_name.trim();
        !needle.is_empty() && BindAction::ALL.iter().any(|&a| self.get(a) == needle)
    }

    /// Saves bindings atomically to an INI file (`RBR!0x0055d220`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0055d220
    pub fn save_ini(&self, path: &Path) -> std::io::Result<()> {
        let mut out = String::from("[KEYBINDINGS]\n");
        for act in BindAction::ALL {
            let val = self.get(act);
            let stored = if val.is_empty() { "UNBOUND" } else { val };
            out.push_str(&format!("{} = {}\n", act.ini_key(), stored));
        }
        crate::ini::write_atomic_bytes(path, out.as_bytes())
    }

    /// Loads bindings from `path`, falling back cleanly to defaults for missing keys.
    #[must_use]
    pub fn load_ini(path: &Path) -> Self {
        let mut out = Self::default();
        let Ok(bytes) = fs::read(path) else {
            return out;
        };
        let ini = IniDoc::parse_utf8_or_latin1(&bytes);
        let Some(sec) = ini.section("KEYBINDINGS") else {
            return out;
        };
        for act in BindAction::ALL {
            if let Some(v) = sec.get_unquoted(act.ini_key()) {
                let trimmed = v.trim();
                if trimmed.eq_ignore_ascii_case("UNBOUND") {
                    out.set_raw(act, String::new());
                } else if !trimmed.is_empty() {
                    out.set(act, trimmed);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mulligatawny_profile_unlocks_all_slots_and_roundtrips_pro() {
        let mut p = DriverProfile::new("Mulligatawny");
        assert!(p.mulligatawny_unlocked);
        assert!(p.unlocked_mask.iter().all(|&b| b == 1));
        assert!(p.school_medals.iter().all(|&m| m == 4));
        assert_eq!(p.canonical_rbr_filename(1), "pfMulligatawny.rbr");
        assert_eq!(p.canonical_rbr_filename(6), "pfMulligatawny.acm");

        p.voice_pack = "french/male/christophe".to_string();
        p.pacenote_style = "Descriptive".to_string();
        p.season_points = 42;
        let tmp = std::env::temp_dir().join("rbr_test_mulligatawny.pro");
        p.save_pro(&tmp).unwrap();
        let loaded = DriverProfile::load_pro(&tmp).expect("load saved .pro");
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.name, "Mulligatawny");
        assert!(loaded.mulligatawny_unlocked);
        assert_eq!(loaded.voice_pack, "french/male/christophe");
        assert_eq!(loaded.pacenote_style, "Descriptive");
        assert_eq!(loaded.season_points, 42);
    }

    #[test]
    fn control_bindings_roundtrip_ini_and_discover_shipped_savedgames() {
        let mut b = ControlBindings::default();
        b.set(BindAction::ShiftUp, "KeyU");
        b.set(BindAction::IgnitionStarter, "KeyZ");
        let tmp = std::env::temp_dir().join("rbr_test_keybindings.ini");
        b.save_ini(&tmp).unwrap();
        let loaded = ControlBindings::load_ini(&tmp);
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.get(BindAction::ShiftUp), "KeyU");
        assert_eq!(loaded.get(BindAction::IgnitionStarter), "KeyZ");
        assert_eq!(loaded.get(BindAction::Throttle), "KeyW");

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("SavedGames").is_dir() {
            let profs = DriverProfile::discover_profiles(&root, &std::env::temp_dir().join("rbr_empty_saves"));
            assert!(
                profs.iter().any(|p| p.mulligatawny_unlocked),
                "expected shipped SavedGames/pfMULLIGATAWNY.rbr to be discovered: {profs:?}"
            );
        }
    }

    #[test]
    fn control_bindings_set_clears_conflicts_and_persists_unbound() {
        let mut b = ControlBindings::default();
        assert_eq!(b.get(BindAction::Headlights), "KeyL");
        assert!(b.is_key_bound("KeyL"));
        assert!(b.is_key_bound("KeyD"));

        // Rebinding SteerRight to KeyL must clear Headlights instead of keeping a duplicate.
        b.set(BindAction::SteerRight, "KeyL");
        assert_eq!(b.get(BindAction::SteerRight), "KeyL");
        assert_eq!(b.get(BindAction::Headlights), "");
        assert!(!b.is_key_bound("KeyD"));
        assert!(b.is_key_bound("KeyL"));

        let tmp = std::env::temp_dir().join(format!(
            "rbr_test_keybindings_unbound_{}.ini",
            std::process::id()
        ));
        b.save_ini(&tmp).unwrap();
        let loaded = ControlBindings::load_ini(&tmp);
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.get(BindAction::SteerRight), "KeyL");
        assert_eq!(
            loaded.get(BindAction::Headlights),
            "",
            "cleared conflict must persist as UNBOUND rather than reverting to default KeyL"
        );
    }

    #[test]
    fn stage1b2_l2_binary_profile_enforces_forp_end_tag() {
        // Build valid `BINARY_RBR_PROFILE_SIZE` decrypted profile with 1 entry ending in "FORP".
        let mut plain = vec![0u8; BINARY_RBR_PROFILE_SIZE];
        plain[4..8].copy_from_slice(&BINARY_RBR_PROFILE_VERSION.to_le_bytes());
        let mut cur = 420usize;
        plain[cur..cur + 4].copy_from_slice(b"FORP");
        cur += 4;
        plain[cur..cur + 4].copy_from_slice(&1u32.to_le_bytes()); // count
        cur += 4;
        plain[cur..cur + 4].copy_from_slice(&0u32.to_le_bytes()); // current_index
        cur += 4;
        plain[cur..cur + 4].copy_from_slice(b"TEST");
        let marker_off = cur + 32 + RALLY_SCHOOL_LESSON_COUNT * 4 + 4 + 15 * 4 + 4 + 37 * 20;
        plain[marker_off..marker_off + 4].copy_from_slice(&100u32.to_le_bytes());
        let end_tag_off = marker_off + 4 + PROFILE_UNLOCK_SLOT_COUNT;
        plain[end_tag_off..end_tag_off + 4].copy_from_slice(b"FORP");
        let crc = rbr_save_checksum(&plain[4..]);
        plain[0..4].copy_from_slice(&crc.to_le_bytes());

        let mut valid_enc = plain.clone();
        encrypt_rbr_save_bytes(&mut valid_enc);
        assert!(BinaryRbrProfile::parse(&valid_enc).is_ok());

        let mut bad_plain = plain;
        bad_plain[end_tag_off + 3] = b'X'; // "FORX"
        let bad_crc = rbr_save_checksum(&bad_plain[4..]);
        bad_plain[0..4].copy_from_slice(&bad_crc.to_le_bytes());
        encrypt_rbr_save_bytes(&mut bad_plain);
        assert!(
            BinaryRbrProfile::parse(&bad_plain).is_err(),
            "0x0059a4d0 must reject missing/corrupted FORP end tag"
        );
    }

    #[test]
    fn stage1d_b3_shipped_mulligatawny_profile_decodes_soun_pace_came_disp_gear_ffb_chunks() {
        let cam_def = RbrCameraSettings::default();
        // Exact `RBR!0x00486530` law-of-sines aim offset: `4.4 * sin(11°) / sin(270° - 13° + 11°)`.
        let expected_aim = 4.4f32 * 11.0f32.to_radians().sin()
            / (1.5 * std::f32::consts::PI - 13.0f32.to_radians() + 11.0f32.to_radians()).sin();
        assert!((cam_def.aim_y_offset_m() - expected_aim).abs() < 1e-6);

        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SavedGames/pfMULLIGATAWNY.rbr");
        if !path.is_file() {
            return;
        }
        let raw = fs::read(&path).expect("read shipped pfMULLIGATAWNY.rbr");
        let parsed = BinaryRbrProfile::parse(&raw).expect("parse shipped pfMULLIGATAWNY.rbr");

        let sound = parsed.sound.expect("NUOS (SOUN) chunk present");
        assert!((sound.eng_vol - 1.0).abs() < 1e-5);
        assert!((sound.codrv_vol - 0.90).abs() < 1e-5);
        assert!((sound.eff_vol - 0.20).abs() < 1e-5);
        assert!((sound.mus_vol - 0.15).abs() < 1e-5);
        assert!((sound.tire_vol - 0.25).abs() < 1e-5);
        assert!((sound.rplmus_vol - 0.0).abs() < 1e-5);
        assert_eq!(sound.audio_filter_mode, 2);
        assert_eq!(sound.language_id, 0);
        assert!(!sound.force_in_car_sound);

        let cam = parsed.camera.expect("EMAC (CAME) chunk present");
        assert!((cam.radius_m - 4.4).abs() < 1e-5);
        assert!((cam.angle_deg - 13.0).abs() < 1e-5);
        assert!((cam.view_angle_deg - 11.0).abs() < 1e-5);
        assert!((cam.fov_deg - 75.0).abs() < 1e-5);
        assert!((cam.min_dist_clamp_m - 3.0).abs() < 1e-5);
        assert!((cam.lag_divisor_s - 0.8).abs() < 1e-5);
        assert!(!cam.rigid_follow);
        assert!(!cam.debug_overlay);

        let disp = parsed.display.expect("PSID (DISP) chunk present");
        assert!(disp.metric_units, "DISP[18] = 0x4e9d3a75 nonzero must decode metric_units = true");

        let pace = parsed.pacenotes.expect("ECAP (PACE) chunk present");
        assert!(pace.enabled);
        assert!((pace.callout_lead_s - 4.0).abs() < 1e-5);
        assert!((pace.min_callout_speed_kmh - 25.0).abs() < 1e-5);

        let gears = parsed.gears.expect("first RAEG (SGearSettings) chunk present");
        assert!(gears.auto_gears);
        assert!(!gears.neutral_lock);

        let ffb = parsed.ffb.expect("second RAEG (SForceFeedBackSettings) chunk present");
        assert!(ffb.enabled);
        assert!((ffb.strength - 1.0).abs() < 1e-5);
        assert!(!ffb.invert_direction);
        assert!(!ffb.autocenter);
    }

    #[test]
    fn bundle4_binary_profile_exact_roundtrip_pama_acm_and_save_filenames() {
        // 1. All 6 retail filename format kinds (`RBR!0x0049e230`).
        assert_eq!(
            format_retail_save_filename(RetailSaveKind::Profile { name: "DRIVER" }),
            "pfDRIVER.rbr"
        );
        assert_eq!(
            format_retail_save_filename(RetailSaveKind::Replay { name: "demo1" }),
            "demo1.rpl"
        );
        assert_eq!(
            format_retail_save_filename(RetailSaveKind::SetupSlot {
                car_slot: 3,
                slot_index: 2,
                name: "gravel"
            }),
            "3slot2_gravel.lsp"
        );
        assert_eq!(
            format_retail_save_filename(RetailSaveKind::MenuResult { name: "result" }),
            "pfresult.rst"
        );
        assert_eq!(
            format_retail_save_filename(RetailSaveKind::GhostCar {
                name: "pb",
                stage_id: 7
            }),
            "pb_07.ghc"
        );
        assert_eq!(
            format_retail_save_filename(RetailSaveKind::ActionMap { name: "DRIVER" }),
            "pfDRIVER.acm"
        );

        // 2. Bit-for-bit 155,648-byte round-trip of shipped `pfMULLIGATAWNY.rbr`!
        let saved_dir =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/SavedGames");
        let rbr_path = saved_dir.join("pfMULLIGATAWNY.rbr");
        if rbr_path.is_file() {
            let raw = fs::read(&rbr_path).expect("read pfMULLIGATAWNY.rbr");
            let parsed = BinaryRbrProfile::parse(&raw).expect("parse pfMULLIGATAWNY.rbr");
            assert_eq!(parsed.player_camera_modes, [4, 4, 4, 4]);
            let reencoded = parsed.encode();
            assert_eq!(reencoded.len(), BINARY_RBR_PROFILE_SIZE);
            assert_eq!(
                reencoded, raw,
                "BinaryRbrProfile::encode must round-trip pfMULLIGATAWNY.rbr bit-for-bit (155,648/155,648 B)"
            );
            // Mutate camera mode, Latin-1 name (`Mäkinen`), & display metric_units -> verify roundtrip.
            let mut mutated = parsed.clone();
            mutated.player_camera_modes[0] = 5;
            if let Some(e) = mutated.entries.first_mut() {
                e.name = "Mäkinen".to_string();
            }
            if let Some(d) = mutated.display.as_mut() {
                d.metric_units = false;
            }
            let reparsed = BinaryRbrProfile::parse(&mutated.encode()).expect("reparse mutated");
            assert_eq!(reparsed.player_camera_modes[0], 5);
            assert_eq!(reparsed.entries[0].name, "Mäkinen");
            assert!(!reparsed.display.unwrap().metric_units);
        }

        // 3. Bit-for-bit 500-byte round-trip of shipped `pfMULLIGATAWNY.acm` (`PAMA` v0x300)!
        let acm_path = saved_dir.join("pfMULLIGATAWNY.acm");
        if acm_path.is_file() {
            let raw = fs::read(&acm_path).expect("read pfMULLIGATAWNY.acm");
            assert_eq!(raw.len(), 500);
            let mut parsed = ActionMapFile::parse(&raw).expect("parse pfMULLIGATAWNY.acm");
            assert_eq!(parsed.version, PAMA_VERSION);
            assert_eq!(parsed.groups.len(), 3);
            assert_eq!(parsed.groups[0].device_guids.len(), 2);
            assert_eq!(parsed.groups[0].bindings.len(), 12);
            assert_eq!(parsed.groups[1].device_guids.len(), 1);
            assert_eq!(parsed.groups[1].bindings.len(), 9);
            assert_eq!(parsed.groups[2].device_guids.len(), 2);
            assert_eq!(parsed.groups[2].bindings.len(), 11);
            let reencoded = parsed.encode();
            assert_eq!(
                reencoded, raw,
                "ActionMapFile::encode must round-trip pfMULLIGATAWNY.acm bit-for-bit (500/500 B)"
            );
            // Upsert replaces matching GUID group instead of duplicating.
            let mut updated = parsed.groups[1].clone();
            updated.bindings.pop();
            parsed.upsert_group(updated);
            assert_eq!(parsed.groups.len(), 3);
            assert_eq!(parsed.groups[1].bindings.len(), 8);
        }

        // Negative PAMA validation tests.
        assert!(ActionMapFile::parse(b"NOPE\x00\x03\x00\x00\x00\x00\x00\x00").is_err());
        assert!(ActionMapFile::parse(b"PAMA\x01\x03\x00\x00\x00\x00\x00\x00").is_err());
        let mut bad_idx = ActionMapFile {
            version: PAMA_VERSION,
            groups: vec![ActionMapGroup {
                device_guids: vec![[1u8; 16]],
                bindings: vec![ActionMapBinding {
                    device_index: 5,
                    object_id: 0xCB04,
                    action_id: 1,
                }],
            }],
        }
        .encode();
        assert!(ActionMapFile::parse(&bad_idx).is_err());
        bad_idx[36..40].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(ActionMapFile::parse(&bad_idx).is_err());
    }

    #[test]
    fn residual_profile_unlock_item_rally_stages_and_season_cars() {
        let mut p = DriverProfile::new("CAREER");
        // `A1-O5-5` (`RBR!0x0059a5e0`): starter cars `{3,5,6}`, starter stages `{13,20,32,41,54,62}`,
        // and slots `73..=99` start unlocked (`1`); all other slots start locked (`0`).
        let starters = [3usize, 5, 6, 13, 20, 32, 41, 54, 62];
        for i in 0..PROFILE_UNLOCK_SLOT_COUNT {
            let expected = u8::from(starters.contains(&i) || i >= 73);
            assert_eq!(
                p.unlocked_mask[i], expected,
                "A1-O5-5: starter unlock slot {i} mismatch"
            );
        }

        // `0x0059a250`: idempotent 0 -> 1 transition and pending queue.
        assert!(p.unlock_item(7));
        assert!(!p.unlock_item(7));
        assert_eq!(p.unlocked_mask[7], 1);
        assert_eq!(p.pending_unlock_ids, vec![7]);

        // `0x00599bf0`: all 6 rallies unlock their 5 remaining locked stages (starter stage already unlocked).
        assert_eq!(p.unlock_rally_stages(0), vec![61, 63, 64, 65, 66]);
        assert!(p.unlock_rally_stages(0).is_empty());
        assert_eq!(p.unlock_rally_stages(1), vec![10, 11, 12, 14, 15]);
        assert_eq!(p.unlock_rally_stages(2), vec![21, 22, 23, 24, 25]);
        assert_eq!(p.unlock_rally_stages(3), vec![31, 33, 34, 35, 36]);
        assert_eq!(p.unlock_rally_stages(4), vec![51, 52, 53, 55, 56]);
        assert_eq!(p.unlock_rally_stages(5), vec![42, 43, 44, 45, 46]);
        assert!(p.unlock_rally_stages(6).is_empty());

        // `0x00566540`: pts == 20 does NOT unlock slot 1; pts == 21 does.
        assert!(p.apply_season_car_unlocks(20, 2, false, 2).is_empty());
        assert_eq!(p.apply_season_car_unlocks(21, 2, false, 2), vec![1]);

        // `A1-O5-6`: `DriverProfile::from_rbr_bytes` propagates `ECAP` `callout_lead_s` and
        // `PMAC` `player_camera_modes[0]` from binary `.rbr` files.
        let mut rbr_bin = BinaryRbrProfile {
            version: 5,
            game_mode: 0,
            current_index: 0,
            entries: vec![BinaryRbrProfileEntry {
                name: "IMPORTED".to_string(),
                school_medals: [0; RALLY_SCHOOL_LESSON_COUNT],
                unlocked_mask: [0; PROFILE_UNLOCK_SLOT_COUNT],
                record_count: 0,
                raw_w468: 0,
                raw_counters: [0; 15],
                raw_records: vec![0u8; 37 * 20],
            }],
            has_season: false,
            pacenotes: Some(RbrPacenoteSettings {
                callout_lead_s: 2.5,
                ..RbrPacenoteSettings::default()
            }),
            display: None,
            camera: None,
            sound: None,
            gears: None,
            ffb: None,
            player_camera_modes: [5, 4, 4, 4],
            header_raw: Vec::new(),
            input_filters_raw: None,
            season_tail_raw: Vec::new(),
        };
        let encoded = rbr_bin.encode();
        let imported = DriverProfile::from_rbr_bytes(&encoded).expect("from_rbr_bytes");
        assert!(
            (imported.pacenote_lead_s - 2.5).abs() < 1e-4,
            "A1-O5-6: expected callout_lead_s=2.5, got {}",
            imported.pacenote_lead_s
        );
        assert_eq!(
            imported.preferred_camera_mode, 5,
            "A1-O5-6: expected preferred_camera_mode=5"
        );
        // Invalid camera mode (e.g. 99) must stay at default `4`.
        rbr_bin.player_camera_modes[0] = 99;
        let imported_bad_cam = DriverProfile::from_rbr_bytes(&rbr_bin.encode()).expect("from_rbr_bytes");
        assert_eq!(imported_bad_cam.preferred_camera_mode, 4);
        assert!(p.apply_season_car_unlocks(25, 2, false, 2).is_empty());
        // Winning a rally unlocks slot 4; winning final rally championship unlocks slot 0.
        assert_eq!(p.apply_season_car_unlocks(30, 1, false, 1), vec![4]);
        assert_eq!(p.apply_season_car_unlocks(50, 2, true, 1), vec![0]);
        assert!(p.apply_season_car_unlocks(50, 1, true, 1).is_empty());

        // `.pro` save/load persists unlocked items.
        let tmp = std::env::temp_dir().join("rbr_test_profile_unlocks.pro");
        p.save_pro(&tmp).expect("save pro");
        let loaded = DriverProfile::load_pro(&tmp).expect("load pro");
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.unlocked_mask, p.unlocked_mask);
    }

    #[test]
    fn playtest_driver_profile_gear_settings_rbr_hydration_and_pro_roundtrip() {
        // 1a. Synthetic `.rbr` `RAEG` round-trip (always executes even without external retail assets,
        //     and sets `neutral_lock: true` + all 4 fields inverted from `RbrGearSettings::default()`!).
        let synth_gears = RbrGearSettings {
            auto_gears: true,
            neutral_lock: true,
            clutch_help: false,
            gear_protection: false,
        };
        let synth_bin = BinaryRbrProfile {
            version: 5,
            game_mode: 0,
            current_index: 0,
            entries: vec![BinaryRbrProfileEntry {
                name: "SynthGear".to_string(),
                school_medals: [0; RALLY_SCHOOL_LESSON_COUNT],
                unlocked_mask: [0; PROFILE_UNLOCK_SLOT_COUNT],
                record_count: 0,
                raw_w468: 0,
                raw_counters: [0; 15],
                raw_records: vec![0u8; 37 * 20],
            }],
            has_season: false,
            pacenotes: None,
            display: None,
            camera: None,
            sound: None,
            gears: Some(synth_gears),
            ffb: None,
            player_camera_modes: [4; 4],
            header_raw: Vec::new(),
            input_filters_raw: None,
            season_tail_raw: Vec::new(),
        };
        let synth_prof =
            DriverProfile::from_rbr_bytes(&synth_bin.encode()).expect("hydrate synthetic .rbr");
        assert_eq!(
            synth_prof.gear_settings, synth_gears,
            "PT-R2-A1-1: DriverProfile::from_rbr_bytes must hydrate all 4 RAEG fields incl. neutral_lock=true"
        );

        // 1b. Shipped `.rbr` hydration (`pfMULLIGATAWNY.rbr` RAEG: auto=1, neutral_lock=0, clutch_help=0, gear_prot=0).
        let mull_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SavedGames/pfMULLIGATAWNY.rbr");
        if mull_path.is_file() {
            let raw = fs::read(&mull_path).expect("read pfMULLIGATAWNY.rbr");
            let prof = DriverProfile::from_rbr_bytes(&raw).expect("hydrate pfMULLIGATAWNY.rbr");
            assert_eq!(
                prof.gear_settings,
                RbrGearSettings {
                    auto_gears: true,
                    neutral_lock: false,
                    clutch_help: false,
                    gear_protection: false,
                },
                "PT-R1-A1-1: DriverProfile::from_rbr_bytes must hydrate all 4 RAEG gear_settings fields"
            );
        }

        // 2. `.pro` INI round-trip preserves explicit `0`/`false` overriding `true` defaults,
        //    and missing Gear* keys preserve `RbrGearSettings::default()`.
        let mut p = DriverProfile::new("GearRoundTrip");
        p.gear_settings = RbrGearSettings {
            auto_gears: true,
            neutral_lock: true,
            clutch_help: false,
            gear_protection: false,
        };
        let tmp = std::env::temp_dir().join(format!(
            "rbr_test_gear_roundtrip_{}.pro",
            std::process::id()
        ));
        p.save_pro(&tmp).expect("save pro with gear_settings");
        let loaded = DriverProfile::load_pro(&tmp).expect("load pro with gear_settings");
        assert_eq!(
            loaded.gear_settings, p.gear_settings,
            "PT-R1-A1-1: save_pro/load_pro must round-trip all 4 Gear* keys"
        );

        // Missing Gear* keys must retain RbrGearSettings::default() (clutch_help=true, gear_protection=true).
        fs::write(&tmp, "[Profile]\nName = LegacyNoGearKeys\n").expect("write legacy pro");
        let legacy = DriverProfile::load_pro(&tmp).expect("load legacy pro");
        let _ = fs::remove_file(&tmp);
        assert_eq!(
            legacy.gear_settings,
            RbrGearSettings::default(),
            "PT-R1-A1-1: missing Gear* keys in .pro must retain RbrGearSettings::default()"
        );
    }

    #[test]
    fn phase2_binary_menu_result_pfresult_rst_unem_roundtrip_0x00585ad0_0x00585c10() {
        let mut f = BinaryMenuResultFile::default();
        f.records[0].stage_id = 41;
        f.records[0].car_id = 5;
        f.records[0].cp1_s = 58.25;
        f.records[0].cp2_s = 121.5;
        f.records[0].finish_s = 214.75;
        f.records[0].set_driver_name("MULLIGATAWNY");
        f.records[36].stage_id = 66;
        f.records[36].finish_s = 310.0;
        f.records[36].set_driver_name("BURNS");

        let bytes = f.encode();
        assert_eq!(bytes.len(), BINARY_MENU_RESULT_BYTES);
        assert_eq!(&bytes[4..8], b"UNEM");
        assert_eq!(u32::from_le_bytes(bytes[8..12].try_into().unwrap()), 37);
        assert_eq!(&bytes[0x0790..0x0794], b"UNEM");

        let decoded = BinaryMenuResultFile::parse(&bytes).expect("parse pfresult.rst");
        assert_eq!(decoded, f);
        assert_eq!(decoded.records[0].driver_name_str(), "MULLIGATAWNY");
        assert_eq!(decoded.records[36].driver_name_str(), "BURNS");

        // Corrupt payload byte -> CRC32 must reject.
        let mut bad_crc = bytes.clone();
        bad_crc[0x100] ^= 0x55;
        assert!(BinaryMenuResultFile::parse(&bad_crc).is_err());

        // Corrupt trailing UNEM with recomputed CRC -> magic check must reject.
        let mut bad_tail = bytes;
        bad_tail[0x0790] = b'X';
        let new_crc = rbr_save_checksum(&bad_tail[4..]);
        bad_tail[0..4].copy_from_slice(&new_crc.to_le_bytes());
        assert!(BinaryMenuResultFile::parse(&bad_tail).is_err());
    }

    #[test]
    fn outer_r3_a1_o3_5_encode_default_tlif_initializes_curve_c1_to_one() {
        // Retail `RBR!0x0048bb70` + `0x0048c0a0`: all 20 × 40 B `TLIF` channel slots must default
        // `curve_c1` (`+0x0c`) to `1.0f32` (`0x3f800000`), not zeroed bytes.
        let prof = BinaryRbrProfile {
            version: 5,
            game_mode: 0,
            current_index: 0,
            entries: vec![BinaryRbrProfileEntry {
                name: "TEST".to_string(),
                school_medals: [0; RALLY_SCHOOL_LESSON_COUNT],
                unlocked_mask: [0; PROFILE_UNLOCK_SLOT_COUNT],
                record_count: 0,
                raw_w468: 0,
                raw_counters: [0; 15],
                raw_records: Vec::new(),
            }],
            has_season: false,
            pacenotes: None,
            display: None,
            camera: None,
            sound: None,
            gears: None,
            ffb: None,
            player_camera_modes: [4; 4],
            header_raw: Vec::new(),
            input_filters_raw: None,
            season_tail_raw: Vec::new(),
        };
        let encoded = prof.encode();
        let decoded = BinaryRbrProfile::parse(&encoded).expect("parse encoded default profile");
        let tlif = decoded.input_filters_raw.expect("TLIF block present");
        for slot in 0..20 {
            let off = slot * 40 + 12;
            let c1 = f32::from_le_bytes(tlif[off..off + 4].try_into().unwrap());
            assert_eq!(
                c1.to_bits(),
                0x3f80_0000,
                "A1-O3-5: TLIF slot {slot} curve_c1 (+0x0c) must default to 1.0f32, got {c1}"
            );
        }
    }
}
