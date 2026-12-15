//! Case-insensitive INI and RSF texture remap parsers.
//!
//! Covers:
//! - `Cars/Cars.ini` (`[Car00]`..`[Car07]`)
//! - `Maps/Tracks*.ini` (`[Map127]`, `TrackName`, `Particles`, `StageName`)
//! - `Maps/TrackSettings*.ini` (`[127N_crisp_clear]`, weather/lighting keys)
//! - `Maps/**/track-*_*.ini` (`[TextureInfo]`, `NumTextures`, `Texture0`, `ShadowTexture0`)
//! - `Cars/*/*.ini` (including decorative separator lines like `----extralight----`)
//! - `Maps/**/TextureFilenameMap*.ini` (tab-separated RSF texture deduplication maps)
//! - `RichardBurnsRally.ini` (including `[NGP]` section documented in `ReadMe.NGP.txt`)

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::FormatError;
use crate::reader::decode_latin1;

static ATOMIC_TMP_SEQ: AtomicU64 = AtomicU64::new(0);

/// Atomically writes `bytes` to `path` via sibling temp file + `sync_all` + `fs::rename`,
/// cleaning up the temp file on any I/O failure.
pub fn write_atomic_bytes(path: &Path, bytes: &[u8]) -> io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let file_name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("config.ini");
    let seq = ATOMIC_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_path = parent.join(format!(".{file_name}.tmp.{}.{seq}", std::process::id()));

    let write_res = (|| -> io::Result<()> {
        let mut file = File::create(&tmp_path)?;
        file.write_all(bytes)?;
        file.sync_all()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    if let Err(err) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    Ok(())
}

/// Quotes and escapes a UTF-8 INI string value so embedded `;`, `"`, `\`, whitespace, or Unicode
/// round-trip losslessly through [`IniDoc::parse_utf8_or_latin1`] + [`IniSection::get_unescaped`].
#[must_use]
pub fn encode_ini_quoted(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len() + 2);
    out.push('"');
    for ch in raw.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\0' => {}
            other => out.push(other),
        }
    }
    out.push('"');
    out
}

/// Decodes an INI string value, unescaping `"..."` sequences when quoted.
#[must_use]
pub fn decode_ini_unescaped(raw: &str) -> String {
    let t = raw.trim();
    let Some(inner) = t.strip_prefix('"').and_then(|s| s.strip_suffix('"')) else {
        return t.to_string();
    };
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    while let Some(ch) = chars.next() {
        if ch == '\\' {
            match chars.next() {
                Some('\\') => out.push('\\'),
                Some('"') => out.push('"'),
                Some('n') => out.push('\n'),
                Some('r') => out.push('\r'),
                Some(other) => {
                    out.push('\\');
                    out.push(other);
                }
                None => out.push('\\'),
            }
        } else {
            out.push(ch);
        }
    }
    out
}

/// Case-insensitive INI document preserving original section and key names.
#[derive(Debug, Clone, Default)]
pub struct IniDoc {
    /// Lowercased section name -> section data. Global (pre-section) keys live under `""`.
    sections: BTreeMap<String, IniSection>,
}

#[derive(Debug, Clone)]
pub struct IniSection {
    pub name: String,
    /// Lowercased key -> (original key, value).
    entries: BTreeMap<String, (String, String)>,
}

impl IniSection {
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&str> {
        self.entries
            .get(&key.to_ascii_lowercase())
            .map(|(_, v)| v.as_str())
    }

    /// Returns a value with surrounding double quotes stripped if present.
    #[must_use]
    pub fn get_unquoted(&self, key: &str) -> Option<&str> {
        self.get(key).map(strip_quotes)
    }

    /// Returns a value with surrounding double quotes and escape sequences decoded.
    #[must_use]
    pub fn get_unescaped(&self, key: &str) -> Option<String> {
        self.get(key).map(decode_ini_unescaped)
    }

    #[must_use]
    pub fn get_u32(&self, key: &str) -> Option<u32> {
        self.get_unquoted(key)?.trim().parse().ok()
    }

    #[must_use]
    pub fn get_f32(&self, key: &str) -> Option<f32> {
        self.get_unquoted(key)?
            .trim()
            .replace(',', ".")
            .parse::<f32>()
            .ok()
            .filter(|v| v.is_finite())
    }

    /// Parses a whitespace-separated 3D vector (`x y z`), handling comma-decimal locales.
    #[must_use]
    pub fn get_vec3(&self, key: &str) -> Option<[f32; 3]> {
        let raw = self.get_unquoted(key)?;
        let mut parts = raw.split_whitespace();
        let x: f32 = parts.next()?.replace(',', ".").parse().ok()?;
        let y: f32 = parts.next()?.replace(',', ".").parse().ok()?;
        let z: f32 = parts.next()?.replace(',', ".").parse().ok()?;
        if x.is_finite() && y.is_finite() && z.is_finite() {
            Some([x, y, z])
        } else {
            None
        }
    }

    #[must_use]
    pub fn get_bool(&self, key: &str) -> Option<bool> {
        let v = self.get_unquoted(key)?.trim().to_ascii_lowercase();
        match v.as_str() {
            "1" | "true" | "yes" => Some(true),
            "0" | "false" | "no" => Some(false),
            _ => None,
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = (&str, &str)> {
        self.entries
            .values()
            .map(|(k, v)| (k.as_str(), v.as_str()))
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

impl IniDoc {
    /// Parses raw bytes (Latin-1 / Windows-1252 safe, handles UTF-8 BOM and CRLF).
    #[must_use]
    pub fn parse_bytes(bytes: &[u8]) -> Self {
        let bytes = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
        let text = decode_latin1(bytes);
        Self::parse_str(&text)
    }

    /// Parses raw bytes as UTF-8 when valid (preserving Unicode device names and paths), falling
    /// back cleanly to Latin-1 for legacy retail INI files.
    #[must_use]
    pub fn parse_utf8_or_latin1(bytes: &[u8]) -> Self {
        let bytes = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
        if let Ok(text) = std::str::from_utf8(bytes) {
            Self::parse_str(text)
        } else {
            let text = decode_latin1(bytes);
            Self::parse_str(&text)
        }
    }

    /// Parses an INI string following RBR / Windows `GetPrivateProfileString` conventions
    /// (stripping any leading UTF-8 BOM `\u{feff}`, matching `DirectorsCut.dll!0x1001f529`).
    #[must_use]
    pub fn parse_str(input: &str) -> Self {
        let input = input.strip_prefix('\u{feff}').unwrap_or(input);
        let mut doc = Self::default();
        let mut current_key = String::new();

        for raw_line in input.lines() {
            let line = raw_line.trim();
            if line.is_empty()
                || line.starts_with(';')
                || line.starts_with('#')
                || line.starts_with("//")
            {
                continue;
            }
            if let Some(rest) = line.strip_prefix('[')
                && let Some(end) = rest.find(']')
            {
                let sec_name = rest[..end].trim();
                current_key = sec_name.to_ascii_lowercase();
                doc.sections
                    .entry(current_key.clone())
                    .or_insert_with(|| IniSection {
                        name: sec_name.to_string(),
                        entries: BTreeMap::new(),
                    });
                continue;
            }
            if let Some(eq) = line.find('=') {
                let k = line[..eq].trim();
                if k.is_empty() {
                    continue;
                }
                let raw_val = line[eq + 1..].trim();
                let val = strip_inline_comment(raw_val).trim();
                let section = doc
                    .sections
                    .entry(current_key.clone())
                    .or_insert_with(|| IniSection {
                        name: current_key.clone(),
                        entries: BTreeMap::new(),
                    });
                // Retail RBR INI lookup is first-wins per key across duplicate section headers
                // (`RF-4`): preserve the first non-empty key definition while still merging
                // duplicate sections so an empty first `[TSDefault]` is populated by a later one.
                let key_low = k.to_ascii_lowercase();
                match section.entries.entry(key_low) {
                    std::collections::btree_map::Entry::Vacant(v) => {
                        v.insert((k.to_string(), val.to_string()));
                    }
                    std::collections::btree_map::Entry::Occupied(mut o) => {
                        if o.get().1.is_empty() && !val.is_empty() {
                            o.insert((k.to_string(), val.to_string()));
                        }
                    }
                }
            }
        }

        doc
    }

    #[must_use]
    pub fn section(&self, name: &str) -> Option<&IniSection> {
        self.sections.get(&name.to_ascii_lowercase())
    }

    #[must_use]
    pub fn get(&self, section: &str, key: &str) -> Option<&str> {
        self.section(section)?.get(key)
    }

    #[must_use]
    pub fn get_unquoted(&self, section: &str, key: &str) -> Option<&str> {
        self.section(section)?.get_unquoted(key)
    }

    pub fn sections(&self) -> impl Iterator<Item = &IniSection> {
        self.sections.values()
    }

    #[must_use]
    pub fn section_count(&self) -> usize {
        self.sections.len()
    }

    /// Returns a new [`IniDoc`] with every `(section, key)` pair from `overlay` merged on top
    /// of `self` (case-insensitive section and key match, preserving untouched base sections
    /// and keys — matching `RBRHUD.dll!0x102cbcc0` non-destructively in memory).
    #[must_use]
    pub fn merge_overlay(&self, overlay: &Self) -> Self {
        let mut merged = self.clone();
        for (sec_key, ov_sec) in &overlay.sections {
            let target = merged
                .sections
                .entry(sec_key.clone())
                .or_insert_with(|| IniSection {
                    name: ov_sec.name.clone(),
                    entries: BTreeMap::new(),
                });
            for (k_low, (k_orig, val)) in &ov_sec.entries {
                target
                    .entries
                    .insert(k_low.clone(), (k_orig.clone(), val.clone()));
            }
        }
        merged
    }
}

/// Typed entry from `Cars/Cars.ini` (`[Car00]`..`[Car07]`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CarSlotEntry {
    pub slot: u32,
    /// Optional non-negative RSF `RSFCarID = <N>` stored inside `[Car00]`..`[Car07]`
    /// (`RBRControls.dll!0x1001a539..0x1001a5cb`: signed `stoi`, default/negative `-1` -> `None`).
    pub rsf_car_id: Option<u32>,
    pub section: String,
    pub model_file: String,
    pub ini_file: String,
    pub shader_file: Option<String>,
    pub shader_settings: Option<String>,
    pub texture_path: Option<String>,
}

/// Extracts `[CarNN]` slots from a parsed `Cars.ini`.
#[must_use]
pub fn parse_cars_ini(doc: &IniDoc) -> Vec<CarSlotEntry> {
    let mut out = Vec::new();
    for sec in doc.sections() {
        let lower = sec.name.to_ascii_lowercase();
        let Some(num_str) = lower.strip_prefix("car") else {
            continue;
        };
        let Ok(slot) = num_str.parse::<u32>() else {
            continue;
        };
        let Some(model_file) = sec.get_unquoted("FileName") else {
            continue;
        };
        let ini_file = sec.get_unquoted("IniFile").unwrap_or("").to_string();
        let rsf_car_id = sec
            .get_unquoted("RSFCarID")
            .and_then(|v| v.trim().parse::<i32>().ok())
            .and_then(|v| u32::try_from(v).ok());
        out.push(CarSlotEntry {
            slot,
            rsf_car_id,
            section: sec.name.clone(),
            model_file: model_file.to_string(),
            ini_file,
            shader_file: sec.get_unquoted("ShaderFile").map(str::to_string),
            shader_settings: sec.get_unquoted("ShaderSettings").map(str::to_string),
            texture_path: sec.get_unquoted("TexturePath").map(str::to_string),
        });
    }
    out.sort_by_key(|c| c.slot);
    out
}

/// Typed entry from `Maps/Tracks*.ini` (`[MapNNN]`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrackCatalogEntry {
    pub map_id: u32,
    pub track_name: String,
    pub stage_name: Option<String>,
    pub particles: Option<String>,
    /// Optional NGP `Surface` override (`0` = Tarmac, `1` = Gravel, `2` = Snow, `99` = built-in
    /// `map_id` fallback; `NGP!0x100d1280` `0x100d1501..0x100d1522`).
    pub surface: Option<u32>,
}

/// Resolves a stage's retail surface code (`0 = Gravel`, `1 = Tarmac`, `2 = Snow`) matching
/// `ngp_dll:0x100d1280` (`0x100d1501..0x100d1522`) & `rbr_sse_non4gb:0x004a1330`:
/// - `Maps/Tracks.ini [Map%02d] Surface == 0` -> `1` (**Tarmac**)
/// - `Maps/Tracks.ini [Map%02d] Surface == 1` -> `0` (**Gravel**)
/// - `Maps/Tracks.ini [Map%02d] Surface == 2` -> `2` (**Snow**)
/// - `99`, `>= 3`, or `None` -> built-in `map_id` fallback (`10..=18 -> 2`, `41..=49|73|85|86 -> 1`, else `0`).
///
/// Provenance: ngp_dll:0x100d1280, rbr_sse_non4gb:0x004a1330
#[must_use]
pub const fn ngp_resolve_stage_surface_code(map_id: u32, tracks_ini_surface: Option<u32>) -> u32 {
    match tracks_ini_surface {
        Some(0) => 1, // Tarmac
        Some(1) => 0, // Gravel
        Some(2) => 2, // Snow
        _ => match map_id {
            10..=18 => 2,
            41..=49 | 73 | 85 | 86 => 1,
            _ => 0,
        },
    }
}

/// Converts a `Maps/Tracks.ini` `Surface=` value to a catalog surface hint (`"TARMAC"`, `"GRAVEL"`,
/// `"SNOW"`), returning `None` for `99` / `>= 3` / `None` so callers fall back to `map_id`/name.
///
/// Provenance: ngp_dll:0x100d1280
#[must_use]
pub const fn ngp_surface_hint_from_tracks_ini(
    tracks_ini_surface: Option<u32>,
) -> Option<&'static str> {
    match tracks_ini_surface {
        Some(0) => Some("TARMAC"),
        Some(1) => Some("GRAVEL"),
        Some(2) => Some("SNOW"),
        _ => None,
    }
}

/// Extracts `[MapNNN]` entries from a `Tracks*.ini` file.
#[must_use]
pub fn parse_tracks_ini(doc: &IniDoc) -> Vec<TrackCatalogEntry> {
    let mut out = Vec::new();
    for sec in doc.sections() {
        let lower = sec.name.to_ascii_lowercase();
        let Some(num_str) = lower.strip_prefix("map") else {
            continue;
        };
        let Ok(map_id) = num_str.parse::<u32>() else {
            continue;
        };
        let Some(track_name) = sec.get_unquoted("TrackName") else {
            continue;
        };
        let surface = sec
            .get_unquoted("Surface")
            .and_then(|s| s.trim().parse::<u32>().ok());
        out.push(TrackCatalogEntry {
            map_id,
            track_name: track_name.to_string(),
            stage_name: sec.get_unquoted("StageName").map(str::to_string),
            particles: sec.get_unquoted("Particles").map(str::to_string),
            surface,
        });
    }
    out.sort_by_key(|t| t.map_id);
    out
}

/// Stock car specification entry decoded from `misc.rbz:Misc/carinfo.ini` (`RBR!0x00545d00`,
/// `0x00545f00`, `0x00545670`).
///
/// Provenance: rbr_sse_non4gb:0x00545d00, rbr_sse_non4gb:0x00545f00, rbr_sse_non4gb:0x00545670
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RetailCarInfoSpec {
    pub cc: u16,
    pub bhp: u16,
    /// Raw cylinder count: `> 10` indicates flat/boxer engine (e.g. `14` = Flat-4).
    pub cylinders_raw: u8,
    pub doors: u8,
    pub driving_wheels: u8,
    pub gears: u8,
    pub weight_kg: u16,
    pub torque_nm: u16,
    pub torque_rpm: u16,
    pub bhp_rpm: u16,
    /// `0` = Michelin, `1` = Pirelli.
    pub tyre_brand: u8,
    /// Localized suspension description key (e.g. `"C0STRUTS"`, clamped to 31 chars per `0x00545ec2`).
    pub suspension_key: String,
}

impl RetailCarInfoSpec {
    #[must_use]
    pub const fn is_flat_engine(&self) -> bool {
        self.cylinders_raw > 10
    }

    #[must_use]
    pub const fn cylinder_count(&self) -> u8 {
        if self.cylinders_raw > 10 {
            self.cylinders_raw - 10
        } else {
            self.cylinders_raw
        }
    }

    #[must_use]
    pub const fn tyre_brand_name(&self) -> &'static str {
        if self.tyre_brand == 1 {
            "Pirelli"
        } else {
            "Michelin"
        }
    }
}

/// Parses `Misc/carinfo.ini` (`RBR!0x00545f00`, `0x00545d00`) supporting `$` EOF sentinel,
/// `;` line comments, and retail's 31-character `suspension_key` clamp (`0x00545ec2`).
///
/// Provenance: rbr_sse_non4gb:0x00545d00, rbr_sse_non4gb:0x00545f00
pub fn parse_retail_carinfo_ini(text: &str) -> crate::Result<Vec<RetailCarInfoSpec>> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let body = text.split('$').next().unwrap_or(text);
    let mut lines = Vec::new();
    for raw in body.lines() {
        let stripped = raw.split(';').next().unwrap_or("").trim();
        if !stripped.is_empty() {
            lines.push(stripped);
        }
    }
    if lines.is_empty() {
        return Err(FormatError::InvalidData {
            context: "carinfo.ini",
            detail: "empty carinfo.ini".to_string(),
        });
    }
    let count: usize = lines[0].parse().map_err(|_| FormatError::Syntax {
        format: "carinfo.ini",
        line: 1,
        detail: format!("invalid car count '{}'", lines[0]),
    })?;
    // `A1-O1-9`: Bound preallocation by remaining lines so a malformed count cannot OOM-panic.
    let mut out = Vec::with_capacity(count.min(lines.len().saturating_sub(1)));
    let mut idx = 1usize;
    let parse_u16 = |s: &str, line: usize| -> crate::Result<u16> {
        s.parse::<u16>().map_err(|_| FormatError::Syntax {
            format: "carinfo.ini",
            line,
            detail: format!("invalid integer '{s}'"),
        })
    };
    let parse_u8 = |s: &str, line: usize| -> crate::Result<u8> {
        s.parse::<u8>().map_err(|_| FormatError::Syntax {
            format: "carinfo.ini",
            line,
            detail: format!("invalid byte integer '{s}'"),
        })
    };
    for _ in 0..count {
        if idx + 12 > lines.len() {
            return Err(FormatError::InvalidData {
                context: "carinfo.ini",
                detail: format!("truncated carinfo entry at token {idx}"),
            });
        }
        let cc = parse_u16(lines[idx], idx + 1)?;
        let bhp = parse_u16(lines[idx + 1], idx + 2)?;
        let cylinders_raw = parse_u8(lines[idx + 2], idx + 3)?;
        let doors = parse_u8(lines[idx + 3], idx + 4)?;
        let driving_wheels = parse_u8(lines[idx + 4], idx + 5)?;
        let gears = parse_u8(lines[idx + 5], idx + 6)?;
        let weight_kg = parse_u16(lines[idx + 6], idx + 7)?;
        let torque_nm = parse_u16(lines[idx + 7], idx + 8)?;
        let torque_rpm = parse_u16(lines[idx + 8], idx + 9)?;
        let bhp_rpm = parse_u16(lines[idx + 9], idx + 10)?;
        let tyre_brand = parse_u8(lines[idx + 10], idx + 11)?;
        let suspension_key: String = lines[idx + 11].chars().take(31).collect();
        out.push(RetailCarInfoSpec {
            cc,
            bhp,
            cylinders_raw,
            doors,
            driving_wheels,
            gears,
            weight_kg,
            torque_nm,
            torque_rpm,
            bhp_rpm,
            tyre_brand,
            suspension_key,
        });
        idx += 12;
    }
    Ok(out)
}

/// Weather precipitation emitter placement config from `Misc/track_w.ini` (`RBR!0x004a97e0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrecipEmitterConfig {
    pub fall_height_m: f32,
    pub forward_dist_m: f32,
    pub add_car_velocity: bool,
}

/// Per-stage wind & precipitation emitter parameters from `Misc/track_w.ini` `[Track%02d]`
/// (`RBR!0x004a0910`, `0x004a97e0`).
///
/// Provenance: rbr_sse_non4gb:0x004a0910, rbr_sse_non4gb:0x004a97e0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackWindConfig {
    pub track_id: u32,
    /// Base wind vector `(WindX, WindY, WindZ)` in RBR RH Z-up m/s.
    pub wind_base_phys: [f32; 3],
    /// Random gust perturbation amplitude `(WindPerturbationX/Y/Z)` in m/s.
    pub wind_perturb_phys: [f32; 3],
    /// Seconds between gust target picks (`WindPerturbationTime`, retail default `1.0 s`).
    pub wind_period_s: f32,
    pub rain_emitter: PrecipEmitterConfig,
    pub rain2_emitter: PrecipEmitterConfig,
    pub snow_emitter: PrecipEmitterConfig,
    pub snow2_emitter: PrecipEmitterConfig,
}

impl Default for TrackWindConfig {
    fn default() -> Self {
        Self {
            track_id: 0,
            wind_base_phys: [0.0; 3],
            wind_perturb_phys: [0.0; 3],
            wind_period_s: 1.0,
            rain_emitter: PrecipEmitterConfig {
                fall_height_m: 13.0,
                forward_dist_m: 0.5,
                add_car_velocity: true,
            },
            rain2_emitter: PrecipEmitterConfig {
                fall_height_m: 13.0,
                forward_dist_m: 0.5,
                add_car_velocity: true,
            },
            snow_emitter: PrecipEmitterConfig {
                fall_height_m: 13.0,
                forward_dist_m: 0.5,
                add_car_velocity: true,
            },
            snow2_emitter: PrecipEmitterConfig {
                fall_height_m: 13.0,
                forward_dist_m: 0.5,
                add_car_velocity: true,
            },
        }
    }
}

/// Parses `[Track%02d]` from `Misc/track_w.ini` (`RBR!0x004a97e0`), returning `None` when the
/// track section is absent.
///
/// Provenance: rbr_sse_non4gb:0x004a97e0
#[must_use]
pub fn parse_track_wind_ini(bytes: &[u8], track_id: u32) -> Option<TrackWindConfig> {
    let doc = IniDoc::parse_bytes(bytes);
    let sec_name = format!("Track{track_id:02}");
    let sec = doc.section(&sec_name)?;
    let f = |k: &str, d: f32| sec.get_f32(k).filter(|v| v.is_finite()).unwrap_or(d);
    let b = |k: &str, d: bool| sec.get_bool(k).unwrap_or(d);
    // Exact retail `0x004a0910`: all 4 emitters default independently to `(13.0, 0.5, true)` with
    // no cascading from primary (`Rain*`/`Snow*`) into distant (`Rain*D`/`Snow*D`).
    let rain_primary = PrecipEmitterConfig {
        fall_height_m: f("RainFallHeight", 13.0),
        forward_dist_m: f("RainForwardDistance", 0.5),
        add_car_velocity: b("RainAddCarVelocity", true),
    };
    let snow_primary = PrecipEmitterConfig {
        fall_height_m: f("SnowFallHeight", 13.0),
        forward_dist_m: f("SnowForwardDistance", 0.5),
        add_car_velocity: b("SnowAddCarVelocity", true),
    };
    Some(TrackWindConfig {
        track_id,
        wind_base_phys: [f("WindX", 0.0), f("WindY", 0.0), f("WindZ", 0.0)],
        wind_perturb_phys: [
            f("WindPerturbationX", 0.0),
            f("WindPerturbationY", 0.0),
            f("WindPerturbationZ", 0.0),
        ],
        wind_period_s: f("WindPerturbationTime", 1.0).max(0.05),
        rain_emitter: rain_primary,
        rain2_emitter: PrecipEmitterConfig {
            fall_height_m: f("RainFallHeightD", 13.0),
            forward_dist_m: f("RainForwardDistanceD", 0.5),
            add_car_velocity: b("RainAddCarVelocityD", true),
        },
        snow_emitter: snow_primary,
        snow2_emitter: PrecipEmitterConfig {
            fall_height_m: f("SnowFallHeightD", 13.0),
            forward_dist_m: f("SnowForwardDistanceD", 0.5),
            add_car_velocity: b("SnowAddCarVelocityD", true),
        },
    })
}

/// One row of retail RBR's 319-entry master weather preset table at `rbr_sse_non4gb:0x007d34c8`
/// (`(track_id, sky, cloud, tod, weather, surface_cond)`, verified via `0x004aa630` + `0x004a9650`).
///
/// Provenance: rbr_sse_non4gb:0x004aa630, rbr_sse_non4gb:0x004a9650, rbr_sse_non4gb:0x005b53b0
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WeatherPresetRow {
    pub track_id: u8,
    /// `0=M, 1=N, 2=E, 3=O, 4=S`.
    pub sky: u8,
    /// `0=clear, 1=partcloud, 2=lightcloud, 3=heavycloud`.
    pub cloud: u8,
    /// `0=M (08:15), 1=N (12:22), 2=E (17:23)`.
    pub tod: u8,
    /// `0=crisp, 1=hazy, 2=norain, 3=lightrain, 4=heavyrain, 5=nosnow, 6=lightsnow, 7=heavysnow, 8=lightfog, 9=heavyfog`.
    pub weather: u8,
    /// `0=dry, 1=damp, 2=wet`.
    pub surface_cond: u8,
}

impl WeatherPresetRow {
    /// Retail base precipitation intensity `{0.0, 50.0, 100.0}` (`RBR!0x005b5560`/`0x005b5590`).
    #[must_use]
    pub const fn initial_precip(&self) -> f32 {
        match self.weather {
            3 | 6 => 50.0,  // lightrain / lightsnow
            4 | 7 => 100.0, // heavyrain / heavysnow
            _ => 0.0,
        }
    }

    #[must_use]
    pub const fn is_snow(&self) -> bool {
        matches!(self.weather, 5..=7)
    }
}

/// Exact 319-row retail master weather preset table extracted from `rbr_sse_non4gb:0x007d34c8`
/// (`(track_id, sky, cloud, tod, weather, surface_cond)`).
pub const RETAIL_WEATHER_TABLE: [(u8, u8, u8, u8, u8, u8); 319] = [
    (10,3,1,1,1,0), (10,3,2,1,5,0), (10,3,3,1,5,0), (10,3,3,1,6,0), (10,3,3,1,7,0), (11,3,1,1,1,0), (11,3,2,1,5,0), (11,3,3,1,5,0),
    (11,3,3,1,6,0), (11,3,3,1,7,0), (12,3,1,2,1,0), (12,3,2,2,5,0), (12,3,3,2,5,0), (12,3,3,2,6,0), (12,3,3,2,7,0), (13,3,1,2,1,0),
    (13,3,2,2,5,0), (13,3,3,2,5,0), (13,3,3,2,6,0), (13,3,3,2,7,0), (14,3,1,0,1,0), (14,3,2,0,5,0), (14,3,3,0,5,0), (14,3,3,0,6,0),
    (14,3,3,0,7,0), (15,3,1,0,1,0), (15,3,2,0,5,0), (15,3,3,0,5,0), (15,3,3,0,6,0), (15,3,3,0,7,0), (20,1,0,1,0,0), (20,1,0,1,1,0),
    (20,1,1,1,0,0), (20,3,2,1,2,0), (20,3,3,1,3,2), (20,3,3,1,4,2), (20,3,3,1,8,1), (20,3,3,1,9,1), (21,3,2,1,2,0), (21,3,3,1,3,2),
    (21,3,3,1,4,2), (21,3,3,1,8,1), (21,3,3,1,9,1), (21,3,2,2,2,0), (21,3,3,2,3,2), (21,3,3,2,4,2), (21,3,3,2,8,1), (21,3,3,2,9,1),
    (22,1,0,1,0,0), (22,1,0,1,1,0), (22,1,1,1,0,0), (22,3,2,1,2,0), (22,3,3,1,3,2), (22,3,3,1,4,2), (22,3,3,1,8,1), (22,3,3,1,9,1),
    (23,2,0,2,0,0), (23,2,0,2,1,0), (23,2,1,2,0,0), (23,3,2,2,2,0), (23,3,3,2,3,2), (23,3,3,2,4,2), (23,3,3,2,8,1), (23,3,3,2,9,1),
    (24,3,2,0,2,0), (24,3,3,0,3,2), (24,3,3,0,4,2), (24,3,3,0,8,1), (24,3,3,0,9,1), (25,3,2,0,2,0), (25,3,3,0,3,2), (25,3,3,0,4,2),
    (25,3,3,0,8,1), (25,3,3,0,9,1), (31,2,0,2,0,0), (31,2,1,2,0,0), (31,2,0,2,1,0), (31,2,1,2,1,0), (32,0,0,0,0,0), (32,0,1,0,0,0),
    (32,0,0,0,1,0), (32,0,1,0,1,0), (33,1,0,1,0,0), (33,1,1,1,0,0), (33,1,0,1,1,0), (33,1,1,1,1,0), (34,2,0,2,0,0), (34,2,1,2,0,0),
    (34,2,0,2,1,0), (34,2,1,2,1,0), (35,1,0,1,0,0), (35,1,1,1,0,0), (35,1,0,1,1,0), (35,1,1,1,1,0), (36,0,0,0,0,0), (36,0,1,0,0,0),
    (36,0,0,0,1,0), (36,0,1,0,1,0), (41,0,0,0,0,0), (41,0,0,0,1,0), (41,0,1,0,0,0), (41,3,2,0,2,0), (41,3,3,0,3,2), (41,3,3,0,4,2),
    (41,3,3,0,8,1), (42,0,0,0,0,0), (42,0,0,0,1,0), (42,0,1,0,0,0), (42,3,2,0,2,0), (42,3,3,0,3,2), (42,3,3,0,4,2), (42,3,3,0,8,1),
    (43,1,0,1,0,0), (43,1,0,1,1,0), (43,1,1,1,0,0), (43,3,2,1,2,0), (43,3,3,1,3,2), (43,3,3,1,4,2), (43,3,3,1,8,1), (44,2,0,2,0,0),
    (44,2,0,2,1,0), (44,2,1,2,0,0), (44,3,2,2,2,0), (44,3,3,2,3,2), (44,3,3,2,4,2), (44,3,3,2,8,1), (45,1,0,1,0,0), (45,1,0,1,1,0),
    (45,1,1,1,0,0), (45,3,2,1,2,0), (45,3,3,1,3,2), (45,3,3,1,4,2), (45,3,3,1,8,1), (46,2,0,2,0,0), (46,2,0,2,1,0), (46,2,1,2,0,0),
    (46,3,2,2,2,0), (46,3,3,2,3,2), (46,3,3,2,4,2), (46,3,3,2,8,1), (51,1,0,1,0,1), (51,1,0,1,1,1), (51,1,1,1,0,1), (51,3,2,1,2,1),
    (51,3,3,1,3,2), (51,3,3,1,4,2), (51,3,3,1,8,1), (52,0,0,0,0,1), (52,0,0,0,1,1), (52,0,1,0,0,1), (52,3,2,0,2,1), (52,3,3,0,3,2),
    (52,3,3,0,4,2), (52,3,3,0,8,1), (53,1,0,1,0,1), (53,1,0,1,1,1), (53,1,1,1,0,1), (53,3,2,1,2,1), (53,3,3,1,3,2), (53,3,3,1,4,2),
    (53,3,3,1,8,1), (54,2,0,2,0,1), (54,2,0,2,0,1), (54,2,0,2,1,1), (54,2,1,2,0,1), (54,3,2,2,2,1), (54,3,3,2,3,2), (54,3,3,2,4,2),
    (54,3,3,2,8,1), (55,3,2,0,2,1), (55,3,3,0,3,2), (55,3,3,0,4,2), (55,3,3,0,8,1), (56,0,0,0,0,1), (56,0,0,0,1,1), (56,0,1,0,0,1),
    (56,3,2,0,2,1), (56,3,3,0,3,2), (56,3,3,0,4,2), (56,3,3,0,8,1), (61,0,0,0,0,0), (61,0,0,0,1,0), (61,0,1,0,0,0), (61,3,2,0,2,0),
    (61,3,3,0,3,2), (61,3,3,0,4,2), (61,3,3,0,8,1), (62,0,0,0,0,0), (62,0,0,0,1,0), (62,0,1,0,0,0), (62,3,2,0,2,0), (62,3,3,0,3,2),
    (62,3,3,0,4,2), (62,3,3,0,8,1), (63,1,0,1,0,0), (63,1,0,1,1,0), (63,1,1,1,0,0), (63,3,2,1,2,0), (63,3,3,1,3,2), (63,3,3,1,4,2),
    (64,2,0,2,0,0), (64,2,0,2,1,0), (64,2,1,2,0,0), (64,3,2,2,2,0), (64,3,3,2,3,2), (64,3,3,2,4,2), (64,3,3,2,8,1), (65,1,0,1,0,0),
    (65,1,0,1,1,0), (65,1,1,1,0,0), (65,3,2,1,2,0), (65,3,3,1,3,2), (65,3,3,1,4,2), (66,2,0,2,0,0), (66,2,0,2,1,0), (66,2,1,2,0,0),
    (66,3,2,2,2,0), (66,3,3,2,3,2), (66,3,3,2,4,2), (66,3,3,2,8,1), (69,0,0,0,0,0), (69,0,0,0,1,0), (69,0,1,0,0,0), (69,3,2,0,2,0),
    (69,3,3,0,3,2), (69,3,3,0,4,2), (69,3,3,0,8,1), (69,3,1,0,1,0), (69,1,0,1,0,0), (69,1,0,1,1,0), (69,1,1,1,0,0), (69,3,2,1,2,0),
    (69,3,3,1,3,2), (69,3,3,1,4,2), (69,3,3,1,8,1), (69,3,1,1,1,0), (69,2,0,2,0,0), (69,2,0,2,1,0), (69,2,1,2,0,0), (69,3,1,2,1,0),
    (69,3,2,2,2,0), (69,3,3,2,3,2), (69,3,3,2,4,2), (69,3,3,2,8,1), (71,0,1,0,0,0), (71,0,1,0,1,0), (72,0,0,0,0,0), (73,0,1,0,1,0),
    (74,0,1,0,0,0), (75,0,1,0,0,0), (76,0,1,0,0,0), (77,0,1,0,0,0), (78,0,1,0,0,0), (79,0,1,0,0,0), (80,0,2,0,1,0), (81,0,2,0,1,0),
    (82,0,2,0,1,0), (83,0,2,0,1,0), (84,0,2,0,1,0), (85,0,2,0,1,0), (86,0,2,0,1,0), (87,0,2,0,1,0), (88,0,2,0,1,0), (89,0,2,0,1,0),
    (94,0,1,0,0,0), (98,0,1,0,0,0), (5,3,0,1,2,0), (68,0,0,0,0,0), (4,0,0,0,0,0), (4,0,0,0,1,0), (4,0,1,0,0,0), (4,0,1,0,1,0),
    (4,3,1,0,1,0), (4,3,2,0,2,0), (4,3,3,0,3,0), (4,3,3,0,4,0), (4,3,3,0,8,0), (4,1,0,1,0,0), (4,1,0,1,1,0), (4,1,1,1,0,0),
    (4,1,1,1,1,0), (4,3,1,1,1,0), (4,3,2,1,2,0), (4,3,3,1,3,0), (4,3,3,1,4,0), (4,3,3,1,8,0), (4,2,0,2,0,0), (4,2,0,2,1,0),
    (4,2,1,2,0,0), (4,2,1,2,1,0), (4,3,1,2,1,0), (4,3,2,2,2,0), (4,3,3,2,3,0), (4,3,3,2,4,0), (4,3,3,2,8,0), (69,4,0,0,0,0),
    (69,4,0,0,1,0), (69,4,1,0,0,0), (69,4,1,0,1,0), (69,4,2,0,2,0), (69,4,3,0,3,2), (69,4,3,0,4,2), (69,4,3,0,8,1), (69,4,0,1,0,0),
    (69,4,0,1,1,0), (69,4,1,1,0,0), (69,4,1,1,1,0), (69,4,2,1,2,0), (69,4,3,1,3,2), (69,4,3,1,4,2), (69,4,3,1,8,1), (69,4,0,2,0,0),
    (69,4,0,2,1,0), (69,4,1,2,0,0), (69,4,1,2,1,0), (69,4,2,2,2,0), (69,4,3,2,3,2), (69,4,3,2,4,2), (69,4,3,2,8,1),
];

/// Looks up one row of [`RETAIL_WEATHER_TABLE`] by 0-based index (`0..319`, `RBR!0x005b5460`).
#[must_use]
pub const fn retail_weather_row(index: u16) -> Option<WeatherPresetRow> {
    let idx = index as usize;
    if idx >= RETAIL_WEATHER_TABLE.len() {
        return None;
    }
    let (track_id, sky, cloud, tod, weather, surface_cond) = RETAIL_WEATHER_TABLE[idx];
    Some(WeatherPresetRow {
        track_id,
        sky,
        cloud,
        tod,
        weather,
        surface_cond,
    })
}

/// Parsed index list from `Misc/nice_w.ini` or `Misc/bad_w.ini` (`RBR!0x004aa970`, `0x004aa8c0`).
///
/// Provenance: rbr_sse_non4gb:0x004aa970, rbr_sse_non4gb:0x004aa8c0
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct WeatherPoolIndices {
    pub indices: Vec<u16>,
}

impl WeatherPoolIndices {
    /// Finds the first pool row matching `track_id` (`RBR!0x004a9650` / `0x004a96f0`).
    #[must_use]
    pub fn find_for_track(&self, track_id: u32) -> Option<WeatherPresetRow> {
        let tid = u8::try_from(track_id).ok()?;
        for &idx in &self.indices {
            if let Some(row) = retail_weather_row(idx)
                && row.track_id == tid
            {
                return Some(row);
            }
        }
        None
    }
}

/// Parses `Misc/nice_w.ini` or `Misc/bad_w.ini` (`$`-terminated, `;` comments, `123456` sentinel).
///
/// Provenance: rbr_sse_non4gb:0x004aa970, rbr_sse_non4gb:0x004aa8c0
#[must_use]
pub fn parse_weather_pool_ini(bytes: &[u8]) -> WeatherPoolIndices {
    let raw = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    let text = decode_latin1(raw);
    let body = text.split('$').next().unwrap_or(&text);
    let mut indices = Vec::new();
    for raw in body.lines() {
        let stripped = raw.split(';').next().unwrap_or("").trim();
        if stripped.is_empty() {
            continue;
        }
        for tok in stripped.split_whitespace() {
            if let Ok(v) = tok.parse::<u32>() {
                if v == 123_456 {
                    return WeatherPoolIndices { indices };
                }
                if let Ok(idx) = u16::try_from(v) {
                    indices.push(idx);
                }
            }
        }
    }
    WeatherPoolIndices { indices }
}

/// Parsed `Misc/particletextures.ini` sprite index table (`RBR!0x005ef450`, 61 `.dds` stems).
///
/// Provenance: rbr_sse_non4gb:0x005ef450
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ParticleTextureTable {
    /// Lowercased `.dds` filenames (mapped from `Textures\<stem>.tga` -> `<stem>.dds`).
    pub dds_names: Vec<String>,
}

/// Parses `Misc/particletextures.ini` (`RBR!0x005ef450`), mapping `Textures\<stem>.tga` entries to
/// lowercase `<stem>.dds` names matching `Textures/particles.dat`.
///
/// Provenance: rbr_sse_non4gb:0x005ef450
#[must_use]
pub fn parse_particle_textures_ini(bytes: &[u8]) -> ParticleTextureTable {
    let raw = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    let text = decode_latin1(raw);
    let body = text.split('$').next().unwrap_or(&text);
    let mut lines = Vec::new();
    for raw in body.lines() {
        let stripped = raw.split(';').next().unwrap_or("").trim();
        if !stripped.is_empty() {
            lines.push(stripped);
        }
    }
    if lines.is_empty() {
        return ParticleTextureTable::default();
    }
    let expected = lines[0].parse::<usize>().unwrap_or(0);
    let count = expected.min(lines.len().saturating_sub(1));
    let mut dds_names = Vec::with_capacity(count);
    for line in lines.iter().skip(1).take(count) {
        let base = line
            .replace('\\', "/")
            .rsplit('/')
            .next()
            .unwrap_or(line)
            .to_ascii_lowercase();
        let dds = if let Some(stem) = base.strip_suffix(".tga") {
            format!("{stem}.dds")
        } else {
            base
        };
        dds_names.push(dds);
    }
    ParticleTextureTable { dds_names }
}

/// One 2D windscreen effect channel configuration parsed from `Misc/Part2D.ini` (`RBR!0x005f7d40`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part2DChannelConfig {
    pub buffer_size: usize,
    pub min_emit_delay_s: f32,
    pub max_emit_delay_s: f32,
    pub life_time_s: f32,
    pub fadeout_time_s: f32,
    pub size: f32,
    pub min_move_size: f32,
    pub min_tilt_size: f32,
    pub rgba: [f32; 4],
    pub particle_speed: f32,
    pub u_step: f32,
    pub v_step: f32,
}

impl Default for Part2DChannelConfig {
    fn default() -> Self {
        Self {
            buffer_size: 64,
            min_emit_delay_s: 0.05,
            max_emit_delay_s: 0.5,
            life_time_s: 1.5,
            fadeout_time_s: 0.5,
            size: 0.01,
            min_move_size: 0.011,
            min_tilt_size: 0.010,
            rgba: [1.0, 1.0, 1.0, 0.25],
            particle_speed: 0.0008,
            u_step: 1.0,
            v_step: 0.1,
        }
    }
}

/// Full 12-channel 2D windscreen / camera-lens particle configuration parsed from `Misc/Part2D.ini`
/// (`RBR!0x005f7d40`):
/// - `0`: `[Effect Rain]`, `1`: `[Effect Rain Mid]`, `2`: `[Effect Rain Max]`,
/// - `3`: `[Effect Rain Move]`, `4`: `[Effect Wiper Top]`, `5`: `[Effect Wiper Edge]`,
/// - `6`: `[Effect Wiper Trail]`, `7`: `[Effect Bug Splash]` (`0x005f2080..0x005f23e0`),
/// - `8`: `RainTrailEnd` (`CParticleEffectRainTrailEnd`, vt `0x0074f010`),
/// - `9`: `RainTrailMid` (`CParticleEffectRainTrailMid`, vt `0x0074f02c`),
/// - `10`: `RainBackground` (`CParticleEffectRainBackground`, vt `0x0074f048`, `WS_Rain_Background.dds`),
/// - `11`: `[Effect Camera Dirt]`.
///
/// Provenance: rbr_sse_non4gb:0x005f7d40, rbr_sse_non4gb:0x00452020, rbr_sse_non4gb:0x005f2080
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part2DConfig {
    /// `[Particle System] Minimum Car Speed` converted from km/h to m/s (`* 0.277778`, def `25 km/h`).
    pub min_car_speed_mps: f32,
    /// `[Particle System] Medium Car Speed` converted from km/h to m/s (def `75 km/h`; unreferenced by retail exe).
    pub medium_car_speed_mps: f32,
    pub channels: [Part2DChannelConfig; 12],
    /// 4 `[Effect Bug Splash]` RGBA palette colors (`Alpha/Red/Green/Blue`..`3`, `RBR!0x005f2080`).
    pub bug_splash_palette: [[f32; 4]; 4],
}

impl Default for Part2DConfig {
    fn default() -> Self {
        let mut channels = [Part2DChannelConfig::default(); 12];
        channels[0].buffer_size = 150;
        channels[0].min_emit_delay_s = 0.005;
        channels[0].size = 0.004;
        channels[1].buffer_size = 150;
        channels[1].min_emit_delay_s = 0.0015;
        channels[1].size = 0.0045;
        channels[2].buffer_size = 150;
        channels[2].min_emit_delay_s = 0.0015;
        channels[2].size = 0.005;
        channels[3].buffer_size = 10;
        channels[3].min_emit_delay_s = 0.5;
        channels[3].life_time_s = 5.0;
        channels[4].buffer_size = 100;
        channels[4].size = 0.0075;
        channels[4].rgba = [1.0, 1.0, 1.0, 12.0 / 255.0];
        channels[5].buffer_size = 20;
        channels[5].size = 0.01;
        channels[5].rgba = [1.0, 1.0, 1.0, 12.0 / 255.0];
        channels[6].buffer_size = 50;
        channels[6].life_time_s = 0.6;
        channels[6].fadeout_time_s = 0.6;
        channels[6].rgba = [1.0, 1.0, 1.0, 16.0 / 255.0];
        channels[7].buffer_size = 20;
        channels[7].min_emit_delay_s = 0.2;
        channels[7].life_time_s = 10.0;
        channels[7].size = 0.02;
        channels[7].rgba = [166.0 / 255.0, 153.0 / 255.0, 54.0 / 255.0, 1.0];
        channels[10].buffer_size = 1;
        channels[10].size = 0.3;
        channels[10].rgba = [1.0, 1.0, 1.0, 1.0];
        channels[11].buffer_size = 8;
        channels[11].min_emit_delay_s = 0.01;
        channels[11].max_emit_delay_s = 1.0;
        channels[11].size = 0.08;
        channels[11].rgba = [50.0 / 255.0, 45.0 / 255.0, 38.0 / 255.0, 1.0];
        Self {
            min_car_speed_mps: 25.0 * (1.0 / 3.6),
            medium_car_speed_mps: 75.0 * (1.0 / 3.6),
            channels,
            bug_splash_palette: [
                [166.0 / 255.0, 153.0 / 255.0, 54.0 / 255.0, 1.0],
                [116.0 / 255.0, 67.0 / 255.0, 40.0 / 255.0, 1.0],
                [131.0 / 255.0, 106.0 / 255.0, 40.0 / 255.0, 1.0],
                [152.0 / 255.0, 131.0 / 255.0, 76.0 / 255.0, 1.0],
            ],
        }
    }
}

/// Parses `Misc/Part2D.ini` into [`Part2DConfig`] (`RBR!0x005f7d40`).
///
/// Provenance: rbr_sse_non4gb:0x005f7d40
#[must_use]
pub fn parse_part2d_ini(bytes: &[u8]) -> Part2DConfig {
    let doc = IniDoc::parse_bytes(bytes);
    let mut cfg = Part2DConfig::default();
    if let Some(ps) = doc.section("Particle System") {
        if let Some(v) = ps.get_f32("Minimum Car Speed").filter(|v| v.is_finite() && *v >= 0.0) {
            cfg.min_car_speed_mps = v * 0.277_778;
        }
        if let Some(v) = ps.get_f32("Medium Car Speed").filter(|v| v.is_finite() && *v >= 0.0) {
            cfg.medium_car_speed_mps = v * 0.277_778;
        }
    }
    let section_map: [(usize, &str); 9] = [
        (0, "Effect Rain"),
        (1, "Effect Rain Mid"),
        (2, "Effect Rain Max"),
        (3, "Effect Rain Move"),
        (4, "Effect Wiper Top"),
        (5, "Effect Wiper Edge"),
        (6, "Effect Wiper Trail"),
        (7, "Effect Bug Splash"),
        (11, "Effect Camera Dirt"),
    ];
    for (slot, sec_name) in section_map {
        let Some(sec) = doc.section(sec_name) else {
            continue;
        };
        let ch = &mut cfg.channels[slot];
        if let Some(n) = sec
            .get_unquoted("Buffer Size")
            .and_then(|s| s.trim().parse::<usize>().ok())
        {
            ch.buffer_size = n.min(512);
        }
        if let Some(v) = sec.get_f32("Min Emit Delay").or_else(|| sec.get_f32("Emit Delay"))
            && v.is_finite()
        {
            ch.min_emit_delay_s = v.max(0.0005);
        }
        if let Some(v) = sec.get_f32("Max Emit Delay")
            && v.is_finite()
        {
            ch.max_emit_delay_s = v.max(ch.min_emit_delay_s);
        }
        if let Some(v) = sec.get_f32("Life Time") && v.is_finite() {
            ch.life_time_s = v.max(0.0);
        }
        if let Some(v) = sec.get_f32("Fadeout Time") && v.is_finite() {
            ch.fadeout_time_s = v.max(0.0);
        }
        if let Some(v) = sec.get_f32("Size") && v.is_finite() {
            ch.size = v.max(0.0005);
        }
        if let Some(v) = sec.get_f32("Min Move Size") && v.is_finite() {
            ch.min_move_size = v.max(0.0005);
        }
        if let Some(v) = sec.get_f32("Min Tilt Size") && v.is_finite() {
            ch.min_tilt_size = v.max(0.0005);
        }
        if let Some(v) = sec.get_f32("Particle Speed") && v.is_finite() {
            ch.particle_speed = v.max(0.0);
        }
        if let Some(v) = sec.get_f32("U Step") && v.is_finite() {
            ch.u_step = v;
        }
        if let Some(v) = sec.get_f32("V Step") && v.is_finite() {
            ch.v_step = v;
        }
        let c = |k: &str, def: f32| {
            sec.get_f32(k)
                .filter(|v| v.is_finite())
                .map_or(def, |v| (v / 255.0).clamp(0.0, 1.0))
        };
        ch.rgba = [
            c("Red", ch.rgba[0]),
            c("Green", ch.rgba[1]),
            c("Blue", ch.rgba[2]),
            c("Alpha", ch.rgba[3]),
        ];
    }
    // Load all 4 `[Effect Bug Splash]` RGBA palette colors (`RBR!0x005f2080`: `Alpha/Red/Green/Blue`..`3`).
    if let Some(bug) = doc.section("Effect Bug Splash") {
        let suffixes = ["", "1", "2", "3"];
        for (idx, sfx) in suffixes.iter().enumerate() {
            let mut rgba = cfg.bug_splash_palette[idx];
            let k_r = format!("Red{sfx}");
            let k_g = format!("Green{sfx}");
            let k_b = format!("Blue{sfx}");
            let k_a = format!("Alpha{sfx}");
            if let Some(v) = bug.get_f32(&k_r).filter(|v| v.is_finite()) {
                rgba[0] = (v / 255.0).clamp(0.0, 1.0);
            }
            if let Some(v) = bug.get_f32(&k_g).filter(|v| v.is_finite()) {
                rgba[1] = (v / 255.0).clamp(0.0, 1.0);
            }
            if let Some(v) = bug.get_f32(&k_b).filter(|v| v.is_finite()) {
                rgba[2] = (v / 255.0).clamp(0.0, 1.0);
            }
            if let Some(v) = bug.get_f32(&k_a).filter(|v| v.is_finite()) {
                rgba[3] = (v / 255.0).clamp(0.0, 1.0);
            }
            cfg.bug_splash_palette[idx] = rgba;
        }
    }
    // Slot 8 (`RainTrailEnd`) & Slot 9 (`RainTrailMid`) inherit drop color/lifetime from slot 3 (`Effect Rain Move`).
    cfg.channels[8] = cfg.channels[3];
    cfg.channels[9] = cfg.channels[3];
    // Slot 10 (`RainBackground`, `WS_Rain_Background.dds`) inherits rain defaults but hardcodes
    // `buffer_size = 1` (`RBR!0x005f8179`: `push 1; call 0x5f1c10`, single fullscreen quad).
    cfg.channels[10] = cfg.channels[0];
    cfg.channels[10].buffer_size = 1;
    cfg
}

/// Retail `CSkidmarkPreset` (`80` bytes; `RBR!0x005e30d0`, `NGP!0x10038ba0`, `Maps/PS_*.ini`).
///
/// Provenance: rbr_sse_non4gb:0x005e30d0, ngp_dll:0x10038ba0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkidmarkPreset {
    pub material_id: u32,
    /// Texture column index (`0..7`) in `skidmarks.dds`.
    pub texture_index: u32,
    pub rgb: [f32; 3],
    pub size_modifier: f32,
    /// Elapsed-time skidmark segment flush interval in seconds (`RBR!0x005e2a30`, `0x005e333d`, `[+0x24]`).
    pub flush_interval_s: f32,
    pub general_add: f32,
    pub rubber_reduction: f32,
    pub rubber_multiplier: f32,
    pub depth_reduction: f32,
    pub depth_multiplier: f32,
    pub dirt_reduction: f32,
    pub dirt_multiplier: f32,
}

impl SkidmarkPreset {
    /// Exact retail skidmark alpha formula (`RBR!0x005e3143..0x005e31aa`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005e3143
    #[must_use]
    pub fn eval_alpha(&self, rubber: f32, depth: f32, dirt: f32) -> f32 {
        ((dirt + self.dirt_reduction) * self.dirt_multiplier
            + (depth + self.depth_reduction) * self.depth_multiplier
            + (rubber + self.rubber_reduction) * self.rubber_multiplier
            + self.general_add)
            .clamp(0.0, 1.0)
    }
}

/// 13-float color keyframe block for a `Maps/PS_*.ini` `; Particle Classes` entry
/// (`rbr_sse_non4gb:0x005dfb50` `CParticleClass::ReadColorKeyframeBlock`).
///
/// Provenance: rbr_sse_non4gb:0x005dfb50
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PsColorKeyframeBlock {
    pub start_rgba: [f32; 4],
    pub im_color_setin: f32,
    pub im_rgba: [f32; 4],
    pub end_rgba: [f32; 4],
}

impl Default for PsColorKeyframeBlock {
    fn default() -> Self {
        Self {
            start_rgba: [1.0, 1.0, 1.0, 1.0],
            im_color_setin: 0.5,
            im_rgba: [1.0, 1.0, 1.0, 1.0],
            end_rgba: [1.0, 1.0, 1.0, 0.0],
        }
    }
}

/// Parses 13 sequential floats (`start_rgba[4], im_color_setin, im_rgba[4], end_rgba[4]`)
/// matching `rbr_sse_non4gb:0x005dfb50` (`CParticleClass::ReadColorKeyframeBlock`).
///
/// Provenance: rbr_sse_non4gb:0x005dfb50
#[must_use]
pub fn parse_ps_color_keyframe_block(lines: &[String]) -> Option<PsColorKeyframeBlock> {
    if lines.len() < 4 {
        return None;
    }
    let mut vals = Vec::with_capacity(13);
    for line in &lines[..4] {
        for tok in line.split_whitespace() {
            vals.push(
                tok.parse::<f32>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.0),
            );
        }
    }
    if vals.len() < 13 {
        return None;
    }
    Some(PsColorKeyframeBlock {
        start_rgba: [vals[0], vals[1], vals[2], vals[3]],
        im_color_setin: vals[4],
        im_rgba: [vals[5], vals[6], vals[7], vals[8]],
        end_rgba: [vals[9], vals[10], vals[11], vals[12]],
    })
}

/// One particle visual/physics class from `Maps/PS_*.ini` `; Particle Classes`
/// (`rbr_sse_non4gb:0x005dffd0` `0x5e0154..0x5e0552`, `0x005dfb50`).
///
/// Provenance: rbr_sse_non4gb:0x005dffd0, rbr_sse_non4gb:0x005dfb50
#[derive(Debug, Clone, PartialEq)]
pub struct PsParticleClassDef {
    pub name: String,
    pub sprite_id: u32,
    pub color: PsColorKeyframeBlock,
    pub start_size: [f32; 2],
    pub im_size: [f32; 2],
    pub end_size: [f32; 2],
    pub im_size_setin: f32,
    pub size_variance: f32,
    pub life_time: f32,
    /// Particle mass used by wind affector type 4 (`RBR!0x005d8b00`).
    pub weight: f32,
    pub trail_length: f32,
    pub trail_variance: f32,
    pub cam_atten_start: f32,
    pub cam_atten_end: f32,
    /// `true` for `BLEND_ADD`, `false` for `BLEND_BLEND`.
    pub blend_add: bool,
    pub ground_z_push: f32,
    pub offset_width: f32,
    pub offset_height: f32,
    pub car_space: bool,
    /// `true` when `name` contains `"headlights"` (case-insensitive, `0x005e01fb`).
    pub is_headlight: bool,
}

/// Emitter geometry union from `Maps/PS_*.ini` `; Emittor Classes` (`0x005e0552..0x005e0a8a`).
#[derive(Debug, Clone, PartialEq)]
pub enum PsEmitterShape {
    Point,
    Sphere {
        speed: f32,
        diversion: f32,
    },
    Box {
        base_size: [f32; 2],
        force: f32,
        deviation: f32,
        shear: [f32; 2],
    },
    Strip {
        token: String,
        speed: f32,
        deviation: f32,
        custom_points: Vec<[f32; 3]>,
    },
    Type4 {
        param0: f32,
        param1: f32,
    },
}

/// One emitter class entry from `Maps/PS_*.ini` `; Emittor Classes` (`rbr_sse_non4gb:0x005dffd0`).
#[derive(Debug, Clone, PartialEq)]
pub struct PsEmitterClassDef {
    pub name: String,
    pub shape: PsEmitterShape,
    pub only_emit_in_view_frustum: bool,
    pub cam_back_plane_kill_dist: f32,
    pub emitter_force_variance: f32,
    pub particle_class_names: Vec<String>,
}

/// One 3D rigid debris particle class from `Maps/PS_*.ini` `; 3D Particles` (`0x005e0e9f..0x005e121b`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PsParticle3DDef {
    pub lifetime: f32,
    pub weight: f32,
    pub restitution: f32,
    pub friction: f32,
    pub collision_radius: f32,
    pub inertia: f32,
    pub gravity_scale: f32,
    pub mesh_id: u32,
    pub color_rgba: [f32; 4],
}

/// One named particle emitter entry from `Maps/PS_*.ini` `; Emittors`.
#[derive(Debug, Clone, PartialEq)]
pub struct PsEmitterDef {
    pub name: String,
    pub class_name: String,
    pub max_particles: u32,
    pub emit_rate: f32,
    pub cam_speed_mod: f32,
    pub wind_strength: Option<f32>,
}

/// One wheel-surface signal handler entry from `Maps/PS_*.ini` `; Signal Handlers` (`RBR!0x005ddba0`).
#[derive(Debug, Clone, PartialEq)]
pub struct PsSignalHandler {
    pub material_id: u32,
    pub emitter_name: String,
    pub mass_flow_reduction: f32,
    pub mass_flow_modifier: f32,
    pub mass_flow_perturbation: f32,
    pub smoke_flow_reduction: f32,
    pub smoke_flow_modifier: f32,
    pub smoke_flow_perturbation: f32,
    pub equalization: f32,
    pub velocity_modifier: f32,
    pub velocity_perturbation: f32,
    pub flags: u32,
    pub car_speed_factor: f32,
    pub speed_reduction: f32,
    pub speed_modifier: f32,
    pub limit: f32,
}

/// One fake-smoke rear wake handler from `Maps/PS_*.ini` `; Fake Smoke Signal Handlers` (`RBR!0x005dfcc0`).
#[derive(Debug, Clone, PartialEq)]
pub struct PsFakeSmokeHandler {
    pub material_id: u32,
    pub dirt_add: f32,
    pub dirt_mod: f32,
    pub smoke_add: f32,
    pub smoke_mod: f32,
    pub speed_add: f32,
    pub speed_mod: f32,
    pub speed_factor: f32,
    pub emitter_name: String,
}

/// One foliage/bush damping-volume particle handler from `Maps/PS_*.ini` `; Damping Signal Handlers`
/// (`rbr_sse_non4gb:0x005dffd0` `0x5e1eea..0x5e20b6`).
#[derive(Debug, Clone, PartialEq)]
pub struct PsDampingSignalHandler {
    pub material_id: u32,
    pub emitter_name: String,
    pub penetration_add: f32,
    pub penetration_mod: f32,
    pub velocity_mod: f32,
}

/// Exact retail volumetric precipitation box parameters initialized by
/// `CParticleSystem::InitFromFile` (`0x005e247a..0x005e27a0` -> `CPrecipBox::Init` `0x005daa90`).
///
/// Provenance: rbr_sse_non4gb:0x005dffd0, rbr_sse_non4gb:0x005daa90
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetailPrecipBoxSpec {
    pub particle_class: &'static str,
    pub count: u32,
    pub box_span_m: f32,
    pub fall_speed_mps: f32,
    pub spread_mps: f32,
    pub wind_scale: f32,
}

/// Returns the exact retail volumetric precipitation box layers (`0x005e247a..0x005e27a0`).
///
/// - Rain (`span = 15.0 m`, `wind_scale = 0.2`): `low` = `500` drops (`25.0 m/s`);
///   `med/high` = `1000` (`g_rain_particleclass`, `25.0 m/s`) + `100` (`g_rain2_particleclass`, `8.0 m/s`).
/// - Snow (`span = 10.0 m`, `wind_scale = 0.3`): `low` = `100` (`g_snow`) + `50` (`g_snow3`);
///   `med/high` = `200` (`g_snow`, `5.0 m/s`) + (`10` `g_snow2` at `4.0 m/s` if `intensity_0_100 > 75.0`)
///   + `100` (`g_snow3`, `5.0 m/s`).
///
/// Provenance: rbr_sse_non4gb:0x005dffd0, rbr_sse_non4gb:0x005daa90
#[must_use]
pub fn retail_precip_box_tiers(
    is_snow: bool,
    intensity_0_100: f32,
    high_quality: bool,
) -> Vec<RetailPrecipBoxSpec> {
    if !(intensity_0_100.is_finite() && intensity_0_100 > 0.0) {
        return Vec::new();
    }
    if is_snow {
        if !high_quality {
            vec![
                RetailPrecipBoxSpec {
                    particle_class: "g_snow_particleclass",
                    count: 100,
                    box_span_m: 10.0,
                    fall_speed_mps: 5.0,
                    spread_mps: 2.0,
                    wind_scale: 0.3,
                },
                RetailPrecipBoxSpec {
                    particle_class: "g_snow3_particleclass",
                    count: 50,
                    box_span_m: 10.0,
                    fall_speed_mps: 5.0,
                    spread_mps: 2.0,
                    wind_scale: 0.3,
                },
            ]
        } else {
            let mut out = vec![RetailPrecipBoxSpec {
                particle_class: "g_snow_particleclass",
                count: 200,
                box_span_m: 10.0,
                fall_speed_mps: 5.0,
                spread_mps: 2.0,
                wind_scale: 0.3,
            }];
            if intensity_0_100 > 75.0 {
                out.push(RetailPrecipBoxSpec {
                    particle_class: "g_snow2_particleclass",
                    count: 10,
                    box_span_m: 10.0,
                    fall_speed_mps: 4.0,
                    spread_mps: 1.0,
                    wind_scale: 0.3,
                });
            }
            out.push(RetailPrecipBoxSpec {
                particle_class: "g_snow3_particleclass",
                count: 100,
                box_span_m: 10.0,
                fall_speed_mps: 5.0,
                spread_mps: 2.0,
                wind_scale: 0.3,
            });
            out
        }
    } else if !high_quality {
        vec![RetailPrecipBoxSpec {
            particle_class: "g_rain_particleclass",
            count: 500,
            box_span_m: 15.0,
            fall_speed_mps: 25.0,
            spread_mps: 2.0,
            wind_scale: 0.2,
        }]
    } else {
        vec![
            RetailPrecipBoxSpec {
                particle_class: "g_rain_particleclass",
                count: 1000,
                box_span_m: 15.0,
                fall_speed_mps: 25.0,
                spread_mps: 2.0,
                wind_scale: 0.2,
            },
            RetailPrecipBoxSpec {
                particle_class: "g_rain2_particleclass",
                count: 100,
                box_span_m: 15.0,
                fall_speed_mps: 8.0,
                spread_mps: 1.0,
                wind_scale: 0.2,
            },
        ]
    }
}

/// Parsed stage `Maps/PS_*.ini` particle, emitter, 3D debris, signal-handler, alias,
/// fake-smoke, damping, and skidmark tables (`rbr_sse_non4gb:0x005dffd0`, `0x005dfb50`).
///
/// Provenance: rbr_sse_non4gb:0x005dffd0, rbr_sse_non4gb:0x005dfb50, rbr_sse_non4gb:0x005e30d0, ngp_dll:0x10038ba0, rbr_sse_non4gb:0x005ddba0, rbr_sse_non4gb:0x005dfcc0
#[derive(Debug, Clone, PartialEq)]
pub struct ParticleSystemIni {
    pub leaf_colors: [[f32; 4]; 4],
    pub air_friction: f32,
    pub particle_classes: Vec<PsParticleClassDef>,
    pub emitter_classes: Vec<PsEmitterClassDef>,
    pub emitters: Vec<PsEmitterDef>,
    pub max_live_3d_particles: u32,
    pub particles_3d: Vec<PsParticle3DDef>,
    pub signal_handlers: Vec<PsSignalHandler>,
    pub skidmarks: Vec<SkidmarkPreset>,
    /// 256-entry material-ID -> signal-handler material-ID alias table (`; Material Aliases`,
    /// `0x005e1984..0x005e1b84` — distinct from `skidmark_alias_lut`).
    pub material_alias_lut: [u8; 256],
    /// 256-entry material-ID -> skidmark preset material-ID alias table (`; Skidmark Aliases`,
    /// `CParticleSystem+0x518`).
    pub skidmark_alias_lut: [u8; 256],
    pub fake_smoke_handlers: Vec<PsFakeSmokeHandler>,
    pub damping_signal_handlers: Vec<PsDampingSignalHandler>,
}

impl Default for ParticleSystemIni {
    fn default() -> Self {
        Self {
            leaf_colors: [[0.0; 4]; 4],
            air_friction: 0.0,
            particle_classes: Vec::new(),
            emitter_classes: Vec::new(),
            emitters: Vec::new(),
            max_live_3d_particles: 0,
            particles_3d: Vec::new(),
            signal_handlers: Vec::new(),
            skidmarks: Vec::new(),
            material_alias_lut: std::array::from_fn(|i| i as u8),
            skidmark_alias_lut: std::array::from_fn(|i| i as u8),
            fake_smoke_handlers: Vec::new(),
            damping_signal_handlers: Vec::new(),
        }
    }
}

impl ParticleSystemIni {
    /// Resolves `emitter_name` -> `PsEmitterDef.class_name` -> `PsEmitterClassDef.particle_class_names[0]`
    /// -> [`PsParticleClassDef`] (`rbr_sse_non4gb:0x005dffd0`).
    #[must_use]
    pub fn particle_class_for_emitter(&self, emitter_name: &str) -> Option<&PsParticleClassDef> {
        let em = self
            .emitters
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(emitter_name))?;
        let ec = self
            .emitter_classes
            .iter()
            .find(|c| c.name.eq_ignore_ascii_case(&em.class_name))?;
        let pc_name = ec.particle_class_names.first()?;
        self.particle_classes
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(pc_name))
    }
}

/// Parses all 11 sequential sections of a `Maps/PS_*.ini` file into [`ParticleSystemIni`]
/// (compatible with vanilla 0.35, Kahoo v5, and RSF P.R.I.M.E./E.V.O. `PS_*.ini` exports).
///
/// Provenance: rbr_sse_non4gb:0x005dffd0, rbr_sse_non4gb:0x005dfb50
#[must_use]
pub fn parse_particle_system_ini(bytes: &[u8]) -> ParticleSystemIni {
    let raw = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    let text = decode_latin1(raw);
    let body = text.split('$').next().unwrap_or(&text);
    let all_lines: Vec<&str> = body.lines().collect();

    let extract_section_tokens = |header_needle: &str| -> Vec<String> {
        let needle_low = header_needle.to_ascii_lowercase();
        let Some(start_idx) = all_lines.iter().position(|l| {
            let t = l.trim();
            if !t.starts_with(';') {
                return false;
            }
            let norm = t
                .trim_start_matches(';')
                .trim()
                .to_ascii_lowercase();
            norm == needle_low
        }) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        // Skip the banner divider line immediately after the title.
        let mut i = start_idx + 1;
        while i < all_lines.len() && all_lines[i].trim().starts_with("; ===") {
            i += 1;
        }
        while i < all_lines.len() {
            let trimmed = all_lines[i].trim();
            if trimmed.starts_with("; ===") {
                break;
            }
            let code = trimmed.split(';').next().unwrap_or("").trim();
            if !code.is_empty() {
                out.push(code.to_string());
            }
            i += 1;
        }
        out
    };

    let parse_fin = |s: &str| -> Option<f32> {
        s.trim().parse::<f32>().ok().filter(|v| v.is_finite())
    };
    let parse_fin0 = |s: &str| -> f32 { parse_fin(s).unwrap_or(0.0) };
    let parse_f2 = |s: &str| -> [f32; 2] {
        let mut it = s.split_whitespace();
        [
            it.next().map_or(0.0, parse_fin0),
            it.next().map_or(0.0, parse_fin0),
        ]
    };
    let parse_f3 = |s: &str| -> [f32; 3] {
        let mut it = s.split_whitespace();
        [
            it.next().map_or(0.0, parse_fin0),
            it.next().map_or(0.0, parse_fin0),
            it.next().map_or(0.0, parse_fin0),
        ]
    };
    let parse_f4 = |s: &str| -> [f32; 4] {
        let mut it = s.split_whitespace();
        [
            it.next().map_or(0.0, parse_fin0),
            it.next().map_or(0.0, parse_fin0),
            it.next().map_or(0.0, parse_fin0),
            it.next().map_or(0.0, parse_fin0),
        ]
    };

    let mut result = ParticleSystemIni::default();

    // 1. `; General Settings` (`0x005e00f0..0x005e0148`)
    let gen_lines = extract_section_tokens("general settings");
    if gen_lines.len() >= 5 {
        for (dst, line) in result.leaf_colors.iter_mut().zip(gen_lines.iter()) {
            *dst = parse_f4(line);
        }
        result.air_friction = parse_fin0(&gen_lines[4]);
    }

    // 2. `; Particle Classes` (`0x005e0154..0x005e0552`, `0x005dfb50`, 22 lines/entry)
    let pc_lines = extract_section_tokens("particle classes");
    if let Some(count) = pc_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 22 > pc_lines.len() {
                break;
            }
            let name = pc_lines[idx].clone();
            let is_headlight = name.to_ascii_lowercase().contains("headlights");
            let sprite_id = pc_lines[idx + 1].parse::<u32>().unwrap_or(0);
            let color =
                parse_ps_color_keyframe_block(&pc_lines[idx + 2..idx + 6]).unwrap_or_default();
            let f = |off: usize| parse_fin0(&pc_lines[idx + off]);
            result.particle_classes.push(PsParticleClassDef {
                name,
                sprite_id,
                color,
                start_size: parse_f2(&pc_lines[idx + 6]),
                im_size: parse_f2(&pc_lines[idx + 7]),
                end_size: parse_f2(&pc_lines[idx + 8]),
                im_size_setin: f(9),
                size_variance: f(10),
                life_time: f(11),
                weight: f(12),
                trail_length: f(13),
                trail_variance: f(14),
                cam_atten_start: f(15),
                cam_atten_end: f(16),
                blend_add: pc_lines[idx + 17].eq_ignore_ascii_case("BLEND_ADD"),
                ground_z_push: f(18),
                offset_width: f(19),
                offset_height: f(20),
                car_space: pc_lines[idx + 21].parse::<i32>().unwrap_or(0) != 0,
                is_headlight,
            });
            idx += 22;
        }
    }

    // 3. `; Emittor Classes` (`0x005e0552..0x005e0a8a`)
    let ec_lines = extract_section_tokens("emittor classes");
    if let Some(count) = ec_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 2 > ec_lines.len() {
                break;
            }
            let name = ec_lines[idx].clone();
            let em_type = ec_lines[idx + 1].parse::<u32>().unwrap_or(0);
            idx += 2;
            let shape = match em_type {
                0 => PsEmitterShape::Point,
                1 => {
                    let v = ec_lines.get(idx).map_or([0.0; 2], |s| parse_f2(s));
                    idx = idx.saturating_add(1);
                    PsEmitterShape::Sphere {
                        speed: v[0],
                        diversion: v[1],
                    }
                }
                2 => {
                    let base_size = ec_lines.get(idx).map_or([0.0; 2], |s| parse_f2(s));
                    let fd = ec_lines.get(idx + 1).map_or([0.0; 2], |s| parse_f2(s));
                    let shear = ec_lines.get(idx + 2).map_or([0.0; 2], |s| parse_f2(s));
                    idx = idx.saturating_add(3);
                    PsEmitterShape::Box {
                        base_size,
                        force: fd[0],
                        deviation: fd[1],
                        shear,
                    }
                }
                3 => {
                    // Exact `RBR!0x005e07a2..0x005e08f0` (`A1-O2-1`, `A1-O2-2`): read `token`,
                    // then `speed`/`deviation`, THEN test `CAR_STRIP`/`CAR_ENGINE_STRIP` and
                    // otherwise parse `n_pts` bounded by remaining lines (`else { break; }`).
                    let token = ec_lines.get(idx).cloned().unwrap_or_default();
                    idx = idx.saturating_add(1);
                    let sd = ec_lines.get(idx).map_or([0.0; 2], |s| parse_f2(s));
                    idx = idx.saturating_add(1);
                    let mut custom_points = Vec::new();
                    if !token.eq_ignore_ascii_case("CAR_STRIP")
                        && !token.eq_ignore_ascii_case("CAR_ENGINE_STRIP")
                        && let Ok(n_pts) = token.parse::<usize>()
                    {
                        let avail = ec_lines.len().saturating_sub(idx);
                        let count = n_pts.min(avail);
                        custom_points.reserve(count.min(4096));
                        for _ in 0..count {
                            let Some(pt_line) = ec_lines.get(idx) else {
                                break;
                            };
                            custom_points.push(parse_f3(pt_line));
                            idx += 1;
                        }
                    }
                    PsEmitterShape::Strip {
                        token,
                        speed: sd[0],
                        deviation: sd[1],
                        custom_points,
                    }
                }
                4 => {
                    let v = ec_lines.get(idx).map_or([0.0; 2], |s| parse_f2(s));
                    idx = idx.saturating_add(1);
                    PsEmitterShape::Type4 {
                        param0: v[0],
                        param1: v[1],
                    }
                }
                _ => PsEmitterShape::Point,
            };
            if idx + 4 > ec_lines.len() {
                break;
            }
            let only_emit_in_view_frustum = ec_lines[idx].parse::<i32>().unwrap_or(0) != 0;
            let cam_back_plane_kill_dist = parse_fin0(&ec_lines[idx + 1]);
            let emitter_force_variance = parse_fin0(&ec_lines[idx + 2]);
            let n_pc = ec_lines[idx + 3].parse::<usize>().unwrap_or(0);
            idx += 4;
            // `A1-O1-9`: Bound preallocation by remaining lines so a malformed `n_pc` cannot OOM-panic.
            let mut particle_class_names =
                Vec::with_capacity(n_pc.min(ec_lines.len().saturating_sub(idx)));
            for _ in 0..n_pc {
                if idx >= ec_lines.len() {
                    break;
                }
                particle_class_names.push(ec_lines[idx].clone());
                idx += 1;
            }
            result.emitter_classes.push(PsEmitterClassDef {
                name,
                shape,
                only_emit_in_view_frustum,
                cam_back_plane_kill_dist,
                emitter_force_variance,
                particle_class_names,
            });
        }
    }

    // 4. `; Emittors`
    let em_lines = extract_section_tokens("emittors");
    if let Some(count) = em_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 5 > em_lines.len() {
                break;
            }
            let name = em_lines[idx].clone();
            let class_name = em_lines[idx + 1].clone();
            let max_particles = em_lines[idx + 2].parse::<u32>().unwrap_or(0);
            let emit_rate = parse_fin0(&em_lines[idx + 3]);
            let cam_speed_mod = parse_fin0(&em_lines[idx + 4]);
            idx += 5;
            let mut wind_strength = None;
            for _ in 0..4 {
                if idx >= em_lines.len() {
                    break;
                }
                let ftype = em_lines[idx]
                    .trim()
                    .parse::<i32>()
                    .ok()
                    .or_else(|| parse_fin(&em_lines[idx]).map(|v| v as i32))
                    .unwrap_or(0);
                idx += 1;
                if ftype != 0 && idx < em_lines.len() {
                    if ftype == 4 {
                        wind_strength = parse_fin(&em_lines[idx]);
                    }
                    idx += 1;
                }
            }
            result.emitters.push(PsEmitterDef {
                name,
                class_name,
                max_particles,
                emit_rate,
                cam_speed_mod,
                wind_strength,
            });
        }
    }

    // 5. `; More General Settings...` & `; 3D Particles` (`0x005e0dc8..0x005e121b`)
    let more_gen = extract_section_tokens("more general settings...");
    if let Some(max3d) = more_gen.first().and_then(|s| s.parse::<u32>().ok()) {
        result.max_live_3d_particles = max3d;
    }
    let p3d_lines = extract_section_tokens("3d particles");
    if let Some(count) = p3d_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 9 > p3d_lines.len() {
                break;
            }
            let f = |off: usize| parse_fin0(&p3d_lines[idx + off]);
            result.particles_3d.push(PsParticle3DDef {
                lifetime: f(0),
                weight: f(1),
                restitution: f(2),
                friction: f(3),
                collision_radius: f(4),
                inertia: f(5),
                gravity_scale: f(6),
                mesh_id: p3d_lines[idx + 7].parse::<u32>().unwrap_or(0),
                color_rgba: parse_f4(&p3d_lines[idx + 8]),
            });
            idx += 9;
        }
    }

    // 6. `; Signal Handlers` (16 lines per entry)
    let sh_lines = extract_section_tokens("signal handlers");
    if let Some(count) = sh_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 16 > sh_lines.len() {
                break;
            }
            let f = |off: usize| parse_fin0(&sh_lines[idx + off]);
            result.signal_handlers.push(PsSignalHandler {
                material_id: sh_lines[idx].parse::<u32>().unwrap_or(0),
                emitter_name: sh_lines[idx + 1].clone(),
                mass_flow_reduction: f(2),
                mass_flow_modifier: f(3),
                mass_flow_perturbation: f(4),
                smoke_flow_reduction: f(5),
                smoke_flow_modifier: f(6),
                smoke_flow_perturbation: f(7),
                equalization: f(8),
                velocity_modifier: f(9),
                velocity_perturbation: f(10),
                flags: sh_lines[idx + 11].parse::<u32>().unwrap_or(0),
                car_speed_factor: f(12),
                speed_reduction: f(13),
                speed_modifier: f(14),
                limit: f(15),
            });
            idx += 16;
        }
    }

    // 7. `; Skidmarks` (12 lines per entry)
    let sk_lines = extract_section_tokens("skidmarks");
    if let Some(count) = sk_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 12 > sk_lines.len() {
                break;
            }
            let mut rgb_it = sk_lines[idx + 2].split_whitespace();
            let rgb = match (rgb_it.next(), rgb_it.next(), rgb_it.next()) {
                (Some(r), Some(g), Some(b)) => [parse_fin0(r), parse_fin0(g), parse_fin0(b)],
                _ => [0.5, 0.5, 0.5],
            };
            let f = |off: usize| parse_fin0(&sk_lines[idx + off]);
            let mat_id = sk_lines[idx].parse::<u32>().unwrap_or(0);
            if mat_id < 256 {
                result.skidmark_alias_lut[mat_id as usize] = mat_id as u8;
            }
            result.skidmarks.push(SkidmarkPreset {
                material_id: mat_id,
                texture_index: sk_lines[idx + 1].parse::<u32>().unwrap_or(0),
                rgb,
                size_modifier: f(3),
                flush_interval_s: f(4).max(0.05),
                general_add: f(5),
                rubber_reduction: f(6),
                rubber_multiplier: f(7),
                depth_reduction: f(8),
                depth_multiplier: f(9),
                dirt_reduction: f(10),
                dirt_multiplier: f(11),
            });
            idx += 12;
        }
    }

    // 8. `; Material Aliases` (`src_mat_id dst_mat_id` pairs for `; Signal Handlers`,
    //    `0x005e1984..0x005e1b84`, distinct from `; Skidmark Aliases`)
    let mat_alias_lines = extract_section_tokens("material aliases");
    if let Some(count) = mat_alias_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        for line in mat_alias_lines.iter().skip(1).take(count) {
            let mut it = line.split_whitespace();
            if let (Some(src), Some(dst)) = (
                it.next().and_then(|t| t.parse::<usize>().ok()),
                it.next().and_then(|t| t.parse::<u8>().ok()),
            ) && src < 256
            {
                result.material_alias_lut[src] = dst;
            }
        }
    }

    // 9. `; Skidmark Aliases` (`src_mat_id dst_mat_id` pairs)
    let alias_lines = extract_section_tokens("skidmark aliases");
    if let Some(count) = alias_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        for line in alias_lines.iter().skip(1).take(count) {
            let mut it = line.split_whitespace();
            if let (Some(src), Some(dst)) = (
                it.next().and_then(|t| t.parse::<usize>().ok()),
                it.next().and_then(|t| t.parse::<u8>().ok()),
            ) && src < 256
            {
                result.skidmark_alias_lut[src] = dst;
            }
        }
    }

    // 10. `; Fake Smoke Signal Handlers` (9 lines per entry)
    let fs_lines = extract_section_tokens("fake smoke signal handlers");
    if let Some(count) = fs_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 9 > fs_lines.len() {
                break;
            }
            let f = |off: usize| parse_fin0(&fs_lines[idx + off]);
            result.fake_smoke_handlers.push(PsFakeSmokeHandler {
                material_id: fs_lines[idx].parse::<u32>().unwrap_or(0),
                dirt_add: f(1),
                dirt_mod: f(2),
                smoke_add: f(3),
                smoke_mod: f(4),
                speed_add: f(5),
                speed_mod: f(6),
                speed_factor: f(7),
                emitter_name: fs_lines[idx + 8].clone(),
            });
            idx += 9;
        }
    }

    // 11. `; Damping Signal Handlers` (`0x005e1eea..0x005e20b6`, 5 lines per entry)
    let damp_lines = extract_section_tokens("damping signal handlers");
    if let Some(count) = damp_lines.first().and_then(|s| s.parse::<usize>().ok()) {
        let mut idx = 1usize;
        for _ in 0..count {
            if idx + 5 > damp_lines.len() {
                break;
            }
            let f = |off: usize| parse_fin0(&damp_lines[idx + off]);
            result.damping_signal_handlers.push(PsDampingSignalHandler {
                material_id: damp_lines[idx].parse::<u32>().unwrap_or(0),
                emitter_name: damp_lines[idx + 1].clone(),
                penetration_add: f(2),
                penetration_mod: f(3),
                velocity_mod: f(4),
            });
            idx += 5;
        }
    }

    result
}

/// Typed `[TextureInfo]` table from a stage's `track-<id>_<surf>.ini`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct StageTextureInfo {
    pub textures: Vec<String>,
    pub shadow_textures: Vec<String>,
    pub specular_textures: Vec<String>,
}

/// One car camera definition from `<car>.ini` (`[Cam_external]`, `[Cam_bonnet]`, `[Cam_bonnet2]`,
/// `[Cam_internal]`, `[Cam_backseat]`).
///
/// Coordinates `pos` and `target` are in car-local `.sgc` LH Y-up space (`+X` left, `+Y` up,
/// `-Z` forward); `fov_rad` is the vertical field of view in radians (`1.047198` = 60°).
///
/// Provenance: rbr_sse_non4gb:0x00469210
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarCameraDef {
    pub fov_rad: f32,
    pub near: f32,
    pub pos: [f32; 3],
    pub target: [f32; 3],
    pub up: [f32; 3],
    pub show_exterior: bool,
}

impl CarCameraDef {
    /// Returns the raw camera FOV in degrees (4:3 horizontal FOV in stock RBR) per
    /// `HedgeHog3D.dll!0x10066dc0` (`A1-O4-9`: no artificial `[25, 110]` cap, preserving shipped
    /// optional configs like `Favorit` `1.9999 rad = 114.59 deg`; guarded only to projection-safe `(0, 179)`).
    #[must_use]
    pub fn fov_deg(&self) -> f32 {
        let deg = if !self.fov_rad.is_finite() || self.fov_rad <= 0.0 {
            60.0
        } else if self.fov_rad > 3.5 {
            // Some community mods accidentally author FOV in degrees rather than radians.
            self.fov_rad
        } else {
            self.fov_rad.to_degrees()
        };
        deg.clamp(1.0, 179.0)
    }

    /// Converts RBR's authored FOV to Hor+ widescreen horizontal FOV for viewport `aspect`
    /// (`width / height`), matching `HedgeHog3D.dll!0x10066dc0..0x10066e20` (`fovy = FOV * 0.75`).
    #[must_use]
    pub fn widescreen_fov_x_deg(&self, aspect: f32) -> f32 {
        let fovy_rad = (self.fov_deg() * 0.75).clamp(1.0, 179.0).to_radians();
        let half_tan_y = (fovy_rad * 0.5).tan();
        let safe_aspect = if aspect.is_finite() && aspect > 0.0 {
            aspect
        } else {
            4.0 / 3.0
        };
        let fov_x = 2.0 * (half_tan_y * safe_aspect).atan();
        fov_x.to_degrees().clamp(1.0, 179.0)
    }

    /// Returns the effective near clip plane floored at `0.1 m` unclamped above per
    /// `HedgeHog3D.dll!0x10066dc8..0x10066e04` (`[0x101b42ec] = 0.1f`, `A1-O4-9`).
    ///
    /// Note: `NGP.dll!0x100089db` (`<= 0.01 -> 0.5 m`) applies exclusively to `.dls` stage
    /// cameras inside `rbr_stage_load_dls` (handled in `rbr_formats::dls`), NOT `<car>.ini`
    /// onboard cameras.
    #[must_use]
    pub fn effective_near(&self) -> f32 {
        if self.near.is_finite() {
            self.near.max(0.1)
        } else {
            0.1
        }
    }
}

/// Per-shader material lighting/Fresnel parameters from `<car>_shader_settings_<weather>.ini`
/// (e.g. `[CarPaint]`, `[CarColor]`, `[CarGlass]`, `[CarIntGlass]`, `[CarPlastic]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarShaderMaterialParams {
    pub ka: f32,
    pub kd: f32,
    pub kf: f32,
    pub cook_torrance_b: f32,
    pub cook_torrance_ks: f32,
    pub cook_torrance_m: f32,
    pub fresnel_min: f32,
    pub fresnel_max: f32,
    pub fresnel_power: f32,
}

impl Default for CarShaderMaterialParams {
    /// Exact retail `CShaderCarBase` INI defaults (`HedgeHog3D.dll!0x1007b55d..0x1007b7ce`):
    /// `Ka=1.0`, `Kd=1.0`, `Kf=1.0`, `CookTorranceB=1.3`, `CookTorranceKs=0.55`,
    /// `CookTorranceM=35.0`, `FresnelMin=0.0`, `FresnelMax=1.0`, `FresnelPower=3.0`.
    fn default() -> Self {
        Self {
            ka: 1.0,
            kd: 1.0,
            kf: 1.0,
            cook_torrance_b: 1.3,
            cook_torrance_ks: 0.55,
            cook_torrance_m: 35.0,
            fresnel_min: 0.0,
            fresnel_max: 1.0,
            fresnel_power: 3.0,
        }
    }
}

/// Parsed `<car>_shader_settings_<weather>.ini` table keyed by lowercased shader section name.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CarShaderSettings {
    pub materials: BTreeMap<String, CarShaderMaterialParams>,
}

impl CarShaderSettings {
    /// Looks up material parameters by exact (case-insensitive) shader name or base stem
    /// (e.g. `"CarPaintInt"` falls back to `"carpaint"`).
    #[must_use]
    pub fn lookup(&self, shader_name: &str) -> Option<&CarShaderMaterialParams> {
        let low = shader_name.trim().to_ascii_lowercase();
        if low.is_empty() {
            return None;
        }
        if let Some(m) = self.materials.get(&low) {
            return Some(m);
        }
        if low.contains("intglass") {
            self.materials.get("carintglass")
        } else if low.contains("glass") {
            self.materials.get("carglass")
        } else if low.contains("paint") {
            self.materials.get("carpaint").or_else(|| self.materials.get("carcolor"))
        } else if low.contains("plastic") {
            self.materials.get("carplastic")
        } else if low.contains("chrome") {
            self.materials
                .get("chrome")
                .or_else(|| self.materials.get("carchrome"))
        } else {
            None
        }
    }
}

/// Parses a `<car>_shader_settings_*.ini` document into [`CarShaderSettings`].
#[must_use]
pub fn parse_car_shader_settings(doc: &IniDoc) -> CarShaderSettings {
    let mut materials = BTreeMap::new();
    for sec in doc.sections() {
        let low = sec.name.trim().to_ascii_lowercase();
        if low.is_empty() {
            continue;
        }
        let d = CarShaderMaterialParams::default();
        // Exact `HedgeHog3D.dll!0x1007b5db..0x1007b7ce` (`A1-O4-2`): parsed floats stored unclamped
        // (preserving `CookTorranceM = 0.0` authored by 28 shipped `[CarPaintInt]` presets so
        // `shader.wgsl` takes retail `0x1007b7ba` `inv_m2 = 1.0` instead of `1 / 0.001^2`).
        let params = CarShaderMaterialParams {
            ka: sec
                .get_f32("Ka")
                .filter(|v| v.is_finite())
                .unwrap_or(d.ka),
            kd: sec
                .get_f32("Kd")
                .filter(|v| v.is_finite())
                .unwrap_or(d.kd),
            kf: sec
                .get_f32("Kf")
                .filter(|v| v.is_finite())
                .unwrap_or(d.kf),
            cook_torrance_b: sec
                .get_f32("CookTorranceB")
                .filter(|v| v.is_finite())
                .unwrap_or(d.cook_torrance_b),
            cook_torrance_ks: sec
                .get_f32("CookTorranceKs")
                .filter(|v| v.is_finite())
                .unwrap_or(d.cook_torrance_ks),
            cook_torrance_m: sec
                .get_f32("CookTorranceM")
                .filter(|v| v.is_finite())
                .unwrap_or(d.cook_torrance_m),
            fresnel_min: sec
                .get_f32("FresnelMin")
                .filter(|v| v.is_finite())
                .unwrap_or(d.fresnel_min),
            fresnel_max: sec
                .get_f32("FresnelMax")
                .filter(|v| v.is_finite())
                .unwrap_or(d.fresnel_max),
            fresnel_power: sec
                .get_f32("FresnelPower")
                .filter(|v| v.is_finite())
                .unwrap_or(d.fresnel_power),
        };
        materials.insert(low, params);
    }
    CarShaderSettings { materials }
}

/// Retail `Cars/GhostCarSettings.ini` `[Settings]` parameters (`HedgeHog3D.dll!0x1007ecb0`, `RR-14`).
///
/// Provenance: hedgehog3d_dll:0x1007ecb0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GhostCarSettings {
    /// Flat ghost ambient RGB tint (`Ambient`, binary default `[0.5, 0.5, 0.5]` at `0x101b41d8`;
    /// shipped `Cars/GhostCarSettings.ini` sets `0.5 0.5 0.7`).
    pub ambient: [f32; 3],
    /// Distance-squared divisor (`FadeDistance`, default `100.0`; `0.0` replaced with `1.0` at
    /// `0x1007ef38..0x1007ef5d` -> `alpha = min(dist^2 / FadeDistance, MaxOpacity)`).
    pub fade_distance: f32,
    /// Maximum ghost opacity (`MaxOpacity`, default `0.7`).
    pub max_opacity: f32,
}

impl Default for GhostCarSettings {
    fn default() -> Self {
        Self {
            ambient: [0.5, 0.5, 0.5],
            fade_distance: 100.0,
            max_opacity: 0.7,
        }
    }
}

/// Parses `Cars/GhostCarSettings.ini` into [`GhostCarSettings`] (`HedgeHog3D.dll!0x1007ecb0`, `RR-14`).
///
/// Provenance: hedgehog3d_dll:0x1007ecb0
#[must_use]
pub fn parse_ghost_car_settings(doc: &IniDoc) -> GhostCarSettings {
    let mut out = GhostCarSettings::default();
    let Some(sec) = doc.section("Settings") else {
        return out;
    };
    if let Some(a) = sec.get_vec3("Ambient")
        && a.iter().all(|v| v.is_finite())
    {
        out.ambient = a;
    }
    if let Some(fd) = sec.get_f32("FadeDistance")
        && fd.is_finite()
    {
        // `HedgeHog3D.dll!0x1007ef38..0x1007ef5d`: replaces `== 0.0` with `1.0`, otherwise unclamped.
        out.fade_distance = if fd == 0.0 { 1.0 } else { fd };
    }
    if let Some(mo) = sec.get_f32("MaxOpacity")
        && mo.is_finite()
    {
        out.max_opacity = mo;
    }
    out
}

/// One car-local attachment point (`[Point_dirtspray_*]`, `[Point_exhaust*]`, etc.) in `.sgc` space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarPointDef {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
}

/// Light category matching `HedgeHog3D.dll!0x10068e30` (`PTR_DAT_101da280` / `PTR_DAT_101da26c`)
/// and `<car>_settings.ini` `[LightN]` (`HedgeHog3D.dll!0x10016fd0`).
///
/// Provenance: hedgehog3d_dll:0x10068e30, hedgehog3d_dll:0x10016fd0
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CarLightKind {
    /// Front headlights (`light_lf`, `light_rf`, `light`).
    Headlight,
    /// Rear running / tail lights (`light_lb`, `light_rb`).
    Taillight,
    /// Brake lights (`brake_lb`, `brake_rb`, `brake_m`).
    Brake,
    /// Reverse lights (`reverse_lb`, `reverse_rb`, `reverse_m`).
    Reverse,
    /// Light glass cover (`lightglass_lf`, `lightglass_rf`, `lightglass_lb`, `lightglass_rb`).
    LightGlass,
}

/// Mesh visibility switch rule parsed from `<car>.ini` (`Switch = true`, `SwitchBox = ...`,
/// `Predicate = on|off`) per `HedgeHog3D.dll!0x10068e30`.
///
/// Provenance: hedgehog3d_dll:0x10068e30
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CarLightSwitchRule {
    pub switch_box: String,
    pub kind: CarLightKind,
    /// `true` when mesh is visible while the light is ON (`Predicate = on`), `false` when OFF.
    pub predicate_on: bool,
}

/// One emissive light flare anchor parsed from `<car>_settings.ini` (`[Light0..N]`) + `<car>.ini`
/// (`[Point_light_*]`) per `HedgeHog3D.dll!0x10016fd0`.
///
/// Provenance: hedgehog3d_dll:0x10016fd0
#[derive(Debug, Clone, PartialEq)]
pub struct CarLightFlareDef {
    pub id: u32,
    pub car_part: String,
    pub kind: CarLightKind,
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color_rgb: [f32; 3],
    pub size: f32,
    /// Per-light flare sprite filename (`Texture=`, default `"Light.tga"` at `HedgeHog3D.dll!0x100173ec`).
    pub texture: String,
    /// Fade-in duration in seconds (`Fade In Time=`, default `1.0` at `HedgeHog3D.dll!0x10017691`).
    pub fade_in_time_s: f32,
    /// Fade-out duration in seconds (`Fade Out Time=`, default `1.0` at `HedgeHog3D.dll!0x10017719`).
    pub fade_out_time_s: f32,
}

/// Typed camera, lighting, exhaust, and wheel-spray attachment definitions extracted from `<car>.ini`.
///
/// Provenance: rbr_sse_non4gb:0x00469210, hedgehog3d_dll:0x10068e30, hedgehog3d_dll:0x10016fd0
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CarIniData {
    /// `[Cam_external]` — authentic chase camera behind and above the car.
    pub external: Option<CarCameraDef>,
    /// `[Cam_bonnet2]` — hood/bonnet camera from windscreen base looking over the bonnet.
    pub bonnet2: Option<CarCameraDef>,
    /// `[Cam_bonnet]` — front nose/bumper camera.
    pub bonnet: Option<CarCameraDef>,
    /// `[Cam_internal]` — driver-seat cockpit camera.
    pub internal: Option<CarCameraDef>,
    /// `[Cam_backseat]` — center cabin camera.
    pub backseat: Option<CarCameraDef>,
    /// `[Point_dirtspray_{lf,rf,lb,rb}]` wheel spray emitters in `[LF, RF, LB, RB]` order.
    pub dirtspray: [Option<CarPointDef>; 4],
    /// Lowercased `.sgc` mesh name -> SwitchBox rule (`HedgeHog3D.dll!0x10068e30`).
    pub light_switches: BTreeMap<String, CarLightSwitchRule>,
    /// Lowercased `[Point_light_*]` anchor name -> car-local position/normal.
    pub light_points: BTreeMap<String, CarPointDef>,
    /// `[Point_exhaust1]` / `[Point_exhaust2]` exhaust tips.
    pub exhaust_points: Vec<CarPointDef>,
    /// `[Point_engine]` engine-bay / radiator steam & fire anchor (`RBR!0x005dca90`).
    pub engine_point: Option<[f32; 3]>,
    /// Groups of 4 `[Point_antenna_01..16]` whip nodes (`HedgeHog3D.dll!0x10018b00`).
    pub antenna_chains: Vec<[[f32; 3]; 4]>,
}

impl CarIniData {
    /// Resolves light flares by pairing an optional `<car>_settings.ini` (`[Light0..N]`) with
    /// `self.light_points`. When no settings file exists (or omits a light group), synthesizes
    /// authentic default flares from `[Point_light_brake_*]`, `[Point_light_reverse_*]`, and
    /// `[Point_light_{lf,rf,lb,rb}]` anchors (`HedgeHog3D.dll!0x10016fd0`).
    ///
    /// Provenance: hedgehog3d_dll:0x10016fd0
    #[must_use]
    pub fn resolve_light_flares(&self, settings: Option<&IniDoc>) -> Vec<CarLightFlareDef> {
        let mut flares = Vec::new();
        if let Some(doc) = settings {
            for idx in 0..64u32 {
                let Some(sec) = doc.section(&format!("Light{idx}")) else {
                    break;
                };
                let id = sec.get_u32("Id").unwrap_or(idx);
                let Some(part) = sec.get_unquoted("Car Part") else {
                    continue;
                };
                let part_lower = part.to_ascii_lowercase();
                let Some(&pt) = self.light_points.get(&part_lower) else {
                    continue;
                };
                let Some(kind) = classify_light_point_name(&part_lower) else {
                    continue;
                };
                // Skip disabled optional night-stage extra lightpods (`Active = false`, e.g.
                // `Point_light_bon1..4` / `Point_light1..4_{lf,rf}`) whose meshes are hidden;
                // keep standard headlights/taillights/brake/reverse lamps even when daylight
                // `*_settings.ini` defaults them to `Active = false`.
                let is_extra_lightpod = kind == CarLightKind::Headlight
                    && (part_lower.contains("bon")
                        || part_lower.contains("extra")
                        || part_lower.contains("ramp")
                        || part_lower.contains("pod")
                        || part_lower.starts_with("point_light1")
                        || part_lower.starts_with("point_light2")
                        || part_lower.starts_with("point_light3")
                        || part_lower.starts_with("point_light4"));
                if is_extra_lightpod && sec.get_bool("Active") == Some(false) {
                    continue;
                }
                // Exact `HedgeHog3D.dll!0x100172a5..0x100173ca, 0x10092c70, 0x10017772..0x1001778b`:
                // `Red`/`Green`/`Blue` parse via `sscanf("%d")` (default `255` = `0xff`) and store
                // the low byte (`movb %al`, wrapping mod 256) into `D3DCOLOR` `0x00RRGGBB`.
                let parse_rgb_byte = |key: &str| -> f32 {
                    let byte = sec
                        .get_unquoted(key)
                        .and_then(parse_c_sscanf_i32)
                        .map_or(255u8, |v| v as u8);
                    f32::from(byte) / 255.0
                };
                let r = parse_rgb_byte("Red");
                let g = parse_rgb_byte("Green");
                let b = parse_rgb_byte("Blue");
                // Exact `HedgeHog3D.dll!0x100173fe..0x100177fa` (`A1-O4-3`, `A5-O4-5`):
                // `Size` defaults to `1.0f` (`0x3f800000`) unclamped (preserving `Size = 0` on
                // 170 shipped suppressed flares), `Texture` defaults to `"Light.tga"`, and
                // `Fade In Time` / `Fade Out Time` default to `1.0f`.
                let size = sec
                    .get_f32("Size")
                    .filter(|v| v.is_finite())
                    .unwrap_or(1.0);
                let texture = sec
                    .get_unquoted("Texture")
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("Light.tga")
                    .replace('\\', "/");
                let fade_in_time_s = sec
                    .get_f32("Fade In Time")
                    .filter(|v| v.is_finite())
                    .unwrap_or(1.0);
                let fade_out_time_s = sec
                    .get_f32("Fade Out Time")
                    .filter(|v| v.is_finite())
                    .unwrap_or(1.0);
                flares.push(CarLightFlareDef {
                    id,
                    car_part: part.to_string(),
                    kind,
                    pos: pt.pos,
                    normal: pt.normal,
                    color_rgb: [r, g, b],
                    size,
                    texture,
                    fade_in_time_s,
                    fade_out_time_s,
                });
            }
        }

        if flares.is_empty() {
            // Synthesize authentic defaults from `<car>.ini` `[Point_light_*]` anchors.
            let mut next_id = 0u32;
            for (name, &pt) in &self.light_points {
                let Some(kind) = classify_light_point_name(name) else {
                    continue;
                };
                let (color_rgb, size) = match kind {
                    CarLightKind::Brake => ([1.0, 0.08, 0.04], 0.24),
                    CarLightKind::Reverse => ([1.0, 0.98, 0.92], 0.16),
                    CarLightKind::Headlight => ([1.0, 0.97, 0.88], 0.28),
                    CarLightKind::Taillight => ([0.95, 0.12, 0.06], 0.17),
                    CarLightKind::LightGlass => continue,
                };
                flares.push(CarLightFlareDef {
                    id: next_id,
                    car_part: name.clone(),
                    kind,
                    pos: pt.pos,
                    normal: pt.normal,
                    color_rgb,
                    size,
                    texture: "Light.tga".to_string(),
                    fade_in_time_s: 1.0,
                    fade_out_time_s: 1.0,
                });
                next_id += 1;
            }
        }
        flares
    }
}

fn classify_switch_box(box_name: &str) -> Option<CarLightKind> {
    let lower = box_name.trim().to_ascii_lowercase();
    if lower.starts_with("brake_") || lower == "brake" {
        Some(CarLightKind::Brake)
    } else if lower.starts_with("reverse_") || lower == "reverse" {
        Some(CarLightKind::Reverse)
    } else if lower.starts_with("lightglass") {
        Some(CarLightKind::LightGlass)
    } else if lower == "light_lb" || lower == "light_rb" || lower == "light_b" {
        Some(CarLightKind::Taillight)
    } else if lower == "light_lf" || lower == "light_rf" || lower == "light_f" || lower == "light" {
        Some(CarLightKind::Headlight)
    } else {
        None
    }
}

fn classify_light_point_name(name_lower: &str) -> Option<CarLightKind> {
    if name_lower.contains("brake") {
        Some(CarLightKind::Brake)
    } else if name_lower.contains("reverse") {
        Some(CarLightKind::Reverse)
    } else if name_lower.ends_with("_lb")
        || name_lower.ends_with("_rb")
        || name_lower.contains("tail")
    {
        Some(CarLightKind::Taillight)
    } else if name_lower.ends_with("_lf")
        || name_lower.ends_with("_rf")
        || name_lower.contains("light_bon")
    {
        Some(CarLightKind::Headlight)
    } else {
        None
    }
}

fn default_show_exterior_for_section(section: &str) -> bool {
    !section.eq_ignore_ascii_case("Cam_internal") && !section.eq_ignore_ascii_case("Cam_backseat")
}

fn parse_car_camera_section_backup(sec: &IniSection, default_show_exterior: bool) -> Option<CarCameraDef> {
    let pos = sec.get_vec3("Backup_Pos")?;
    let target = sec.get_vec3("Backup_Target")?;
    let up = sec
        .get_vec3("Backup_Up")
        .or_else(|| sec.get_vec3("Up"))
        .unwrap_or([0.0, 0.0, 1.0]);
    let fov_rad = sec
        .get_f32("Backup_FOV")
        .or_else(|| sec.get_f32("FOV"))
        .unwrap_or(std::f32::consts::FRAC_PI_3);
    // `HedgeHog3D.dll!0x10066dc8..0x10066e04` (`A1-O4-9`): near plane floored at `0.1 m`, unclamped above.
    let near = sec
        .get_f32("Backup_Near")
        .or_else(|| sec.get_f32("Near"))
        .filter(|v| v.is_finite())
        .unwrap_or(0.1)
        .max(0.1);
    let show_exterior = sec
        .get_bool("Backup_showExterior")
        .or_else(|| sec.get_bool("showExterior"))
        .unwrap_or(default_show_exterior);
    Some(CarCameraDef {
        fov_rad,
        near,
        pos,
        target,
        up,
        show_exterior,
    })
}

fn parse_car_camera_section(doc: &IniDoc, section: &str) -> Option<CarCameraDef> {
    let sec = doc.section(section)?;
    let default_ext = default_show_exterior_for_section(section);
    let Some(pos) = sec.get_vec3("Pos") else {
        return parse_car_camera_section_backup(sec, default_ext);
    };
    let Some(target) = sec.get_vec3("Target") else {
        return parse_car_camera_section_backup(sec, default_ext);
    };
    let up = sec.get_vec3("Up").unwrap_or([0.0, 0.0, 1.0]);
    let fov_rad = sec.get_f32("FOV").unwrap_or(std::f32::consts::FRAC_PI_3);
    // `HedgeHog3D.dll!0x10066dc8..0x10066e04` (`A1-O4-9`): near plane floored at `0.1 m`, unclamped above.
    let near = sec
        .get_f32("Near")
        .filter(|v| v.is_finite())
        .unwrap_or(0.1)
        .max(0.1);
    let show_exterior = sec.get_bool("showExterior").unwrap_or(default_ext);
    Some(CarCameraDef {
        fov_rad,
        near,
        pos,
        target,
        up,
        show_exterior,
    })
}

fn parse_car_point_section(doc: &IniDoc, section: &str) -> Option<CarPointDef> {
    let sec = doc.section(section)?;
    let pos = sec.get_vec3("Pos")?;
    let normal = sec.get_vec3("Normal").unwrap_or([0.0, 0.0, 1.0]);
    Some(CarPointDef { pos, normal })
}

/// Parses authentic camera presets (`[Cam_*]`), wheel spray attachment points
/// (`[Point_dirtspray_*]`), light points (`[Point_light_*]`), exhaust points, and mesh
/// `Switch`/`SwitchBox`/`Predicate` light rules from a car's `<car>.ini` document.
///
/// Provenance: rbr_sse_non4gb:0x00469210, hedgehog3d_dll:0x10068e30
#[must_use]
pub fn parse_car_ini(doc: &IniDoc) -> CarIniData {
    let mut light_switches = BTreeMap::new();
    let mut light_points = BTreeMap::new();
    let mut exhaust_named: Vec<(String, CarPointDef)> = Vec::new();

    for sec in doc.sections() {
        let lower = sec.name.to_ascii_lowercase();
        if lower.starts_with("point_light") {
            if let Some(pos) = sec.get_vec3("Pos") {
                let default_normal = match classify_light_point_name(&lower) {
                    Some(CarLightKind::Headlight) => [0.0, 0.0, -1.0],
                    _ => [0.0, 0.0, 1.0],
                };
                let normal = sec.get_vec3("Normal").unwrap_or(default_normal);
                light_points.insert(lower, CarPointDef { pos, normal });
            }
            continue;
        }
        if lower.starts_with("point_exhaust") {
            if let Some(pos) = sec.get_vec3("Pos") {
                let normal = sec.get_vec3("Normal").unwrap_or([0.0, 0.0, 1.0]);
                exhaust_named.push((lower, CarPointDef { pos, normal }));
            }
            continue;
        }
        if sec.get_bool("Switch").unwrap_or(false)
            && let Some(pred_raw) = sec.get_unquoted("Predicate")
            && let Some(sb_raw) = sec.get_unquoted("SwitchBox")
        {
            let pred_lower = pred_raw.trim().to_ascii_lowercase();
            let predicate_on = match pred_lower.as_str() {
                "on" => true,
                "off" => false,
                _ => continue,
            };
            if let Some(kind) = classify_switch_box(sb_raw) {
                light_switches.insert(
                    lower,
                    CarLightSwitchRule {
                        switch_box: sb_raw.trim().to_ascii_lowercase(),
                        kind,
                        predicate_on,
                    },
                );
            }
        }
    }

    // Sort `[Point_exhaust*]` numerically by suffix so `[Point_exhaust1]` is always slot 0
    // (`RBR!0x005dea10`), even when `[Point_exhaust2]` appears first (`208_T16_R5_evo`, `F_Fiesta_R5`,
    // `PORSCHE911GT3RS`) or zero-padded `[Point_exhaust03]`/`04` exist (`MINI_WRC01B`, `E3-R2-L1`).
    exhaust_named.sort_by(|(a, _), (b, _)| {
        let num = |s: &str| {
            s.strip_prefix("point_exhaust")
                .and_then(|n| n.parse::<u32>().ok())
                .unwrap_or(u32::MAX)
        };
        num(a).cmp(&num(b)).then_with(|| a.cmp(b))
    });
    let exhaust_points: Vec<CarPointDef> = exhaust_named.into_iter().map(|(_, p)| p).collect();

    let internal = parse_car_camera_section(doc, "Cam_internal");
    // Some RSF `NGPCarMenu`-edited cars overwrite `[Cam_bonnet]` `Pos`/`Target` with the driver's
    // `[Cam_internal]` pose while preserving the real bumper/bonnet pose in `Backup_Pos`/`Backup_Target`.
    let mut bonnet = parse_car_camera_section(doc, "Cam_bonnet");
    if let (Some(b), Some(int_cam), Some(sec)) = (bonnet, internal, doc.section("Cam_bonnet")) {
        let dx = b.pos[0] - int_cam.pos[0];
        let dy = b.pos[1] - int_cam.pos[1];
        let dz = b.pos[2] - int_cam.pos[2];
        if dx * dx + dy * dy + dz * dz < 0.01
            && let Some(backup) = parse_car_camera_section_backup(sec, true)
        {
            bonnet = Some(backup);
        }
    }

    // Parse `[Point_engine]` and consecutive 4-node `[Point_antenna_%02d]` chains (`HedgeHog3D.dll!0x10018b00`).
    let engine_point = doc
        .section("Point_engine")
        .and_then(|sec| sec.get_vec3("Pos"));
    let mut antenna_chains = Vec::new();
    for group in 0usize.. {
        let mut nodes = [[0.0f32; 3]; 4];
        let mut complete = true;
        for (j, slot) in nodes.iter_mut().enumerate() {
            let idx = group * 4 + j + 1;
            let name = format!("Point_antenna_{idx:02}");
            if let Some(pos) = doc.section(&name).and_then(|sec| sec.get_vec3("Pos")) {
                *slot = pos;
            } else {
                complete = false;
                break;
            }
        }
        if complete {
            antenna_chains.push(nodes);
        } else {
            break;
        }
    }

    CarIniData {
        external: parse_car_camera_section(doc, "Cam_external"),
        bonnet2: parse_car_camera_section(doc, "Cam_bonnet2"),
        bonnet,
        internal,
        backseat: parse_car_camera_section(doc, "Cam_backseat"),
        dirtspray: [
            parse_car_point_section(doc, "Point_dirtspray_lf"),
            parse_car_point_section(doc, "Point_dirtspray_rf"),
            parse_car_point_section(doc, "Point_dirtspray_lb"),
            parse_car_point_section(doc, "Point_dirtspray_rb"),
        ],
        light_switches,
        light_points,
        exhaust_points,
        engine_point,
        antenna_chains,
    }
}

/// Built-in 7 recce / helicopter camera presets hardcoded in `Plugins/PaceNote.dll`
/// (`0x10014200..0x10015100`) and shipped in `Plugins/Pacenote/Cameras.sample.ini`.
pub const BUILTIN_PACENOTE_CAMERAS: [(&str, CarCameraDef); 7] = [
    (
        "CamBird",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [0.0, 1.53429, 2.32514],
            target: [0.0, 1.92929, -5.42067],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
    (
        "CamEagle",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [0.0, 6.0, 2.0],
            target: [0.0, 3.0, -5.0],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
    (
        "CamHawk",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [0.0, 26.0, -14.0],
            target: [0.0, 2.0, -15.0],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
    (
        "CamHeli",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [0.0, 25.0, 28.0],
            target: [0.0, 2.0, -15.0],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
    (
        "CamHeliLeft",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [38.0, 25.0, 28.0],
            target: [0.0, 2.0, -15.0],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
    (
        "CamHeliRight",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [-38.0, 25.0, 28.0],
            target: [0.0, 2.0, -15.0],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
    (
        "CamCondor",
        CarCameraDef {
            fov_rad: 1.309,
            near: 0.15,
            pos: [0.0, 50.0, 0.01],
            target: [0.0, 0.0, -0.01],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        },
    ),
];

/// Parsed `PaceNote.dll` 6-key camera INI (`LoadCamera` `0x1001a630`, `SaveCamera` `0x1001a250`):
/// each `[<CameraName>]` section carries `FOV`, `Near`, `Pos`, `Target`, `Up`, and `showExterior`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CamerasIniDoc {
    /// Ordered `(canonical_name, CarCameraDef)` entries preserving section display casing while
    /// matching case-insensitively on lookup/insert (matching `PaceNote.dll!0x100159fd`).
    pub entries: Vec<(String, CarCameraDef)>,
}

impl CamerasIniDoc {
    /// Parses all valid camera sections (`Pos` + `Target` present) from INI bytes (UTF-8 or Latin-1).
    #[must_use]
    pub fn parse_bytes(bytes: &[u8]) -> Self {
        let doc = IniDoc::parse_utf8_or_latin1(bytes);
        let mut out = Self::default();
        for sec in doc.sections() {
            let name = sec.name.trim();
            if name.is_empty() {
                continue;
            }
            if let Some(def) = parse_car_camera_section(&doc, name) {
                out.insert(name.to_string(), def);
            }
        }
        out
    }

    /// Loads a `cameras.ini` file from disk, returning `None` if absent or unreadable.
    #[must_use]
    pub fn load(path: &Path) -> Option<Self> {
        let bytes = fs::read(path).ok()?;
        Some(Self::parse_bytes(&bytes))
    }

    /// Case-insensitive lookup by camera section name.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<CarCameraDef> {
        self.entries
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(name))
            .map(|(_, v)| *v)
    }

    /// Case-insensitive upsert preserving existing slot ordering when replacing.
    pub fn insert(&mut self, name: String, def: CarCameraDef) {
        if let Some((_, slot)) = self
            .entries
            .iter_mut()
            .find(|(k, _)| k.eq_ignore_ascii_case(&name))
        {
            *slot = def;
        } else {
            self.entries.push((name, def));
        }
    }

    /// Case-insensitive removal, returning `true` if an entry was removed.
    pub fn remove(&mut self, name: &str) -> bool {
        let before = self.entries.len();
        self.entries.retain(|(k, _)| !k.eq_ignore_ascii_case(name));
        self.entries.len() != before
    }

    /// Serializes all camera sections using the exact 6-key `PaceNote.dll` schema (`0x1001a250`).
    #[must_use]
    pub fn to_ini_string(&self) -> String {
        let mut out = String::with_capacity(self.entries.len() * 140);
        for (name, def) in &self.entries {
            let clean_name: String = name
                .chars()
                .filter(|c| !matches!(c, '[' | ']' | '\r' | '\n'))
                .collect();
            if clean_name.is_empty() {
                continue;
            }
            let fov = if def.fov_rad.is_finite() {
                def.fov_rad.clamp(0.1, std::f32::consts::PI)
            } else {
                1.309
            };
            let near = def.effective_near();
            let sanitize = |v: [f32; 3], fallback: [f32; 3]| -> [f32; 3] {
                if v[0].is_finite() && v[1].is_finite() && v[2].is_finite() {
                    v
                } else {
                    fallback
                }
            };
            let pos = sanitize(def.pos, [0.0, 1.0, 0.0]);
            let tgt = sanitize(def.target, [0.0, 1.0, -5.0]);
            let up = sanitize(def.up, [0.0, 1.0, 0.0]);
            out.push_str(&format!(
                "[{clean_name}]\nFOV={fov:.6}\nNear={near:.4}\nPos={:.5} {:.5} {:.5}\nTarget={:.5} {:.5} {:.5}\nUp={:.5} {:.5} {:.5}\nshowExterior={}\n\n",
                pos[0],
                pos[1],
                pos[2],
                tgt[0],
                tgt[1],
                tgt[2],
                up[0],
                up[1],
                up[2],
                u8::from(def.show_exterior)
            ));
        }
        out
    }

    /// Atomically writes this camera INI via sibling temp file + `sync_all` + rename.
    pub fn save_atomic(&self, path: &Path) -> io::Result<()> {
        write_atomic_bytes(path, self.to_ini_string().as_bytes())
    }
}

/// Non-destructive per-car camera overrides + `PaceNote.dll` recce/custom presets layered safely
/// outside read-only `out/rbr_game/` under `<saves_dir>/cameras/<car_slug>.ini`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CarCameraOverrides {
    /// Per-car slot overrides (`Cam_internal`, `Cam_bonnet2`, `Cam_bonnet`, `Cam_backseat`, `Cam_external`).
    pub per_car: CamerasIniDoc,
    /// Ordered recce / helicopter / custom presets (`CamBird`..`CamCondor` + `cameras.ini` + user custom).
    pub custom_presets: CamerasIniDoc,
}

impl CarCameraOverrides {
    /// Sanitizes a car folder or `.sgc` stem into a portable lowercase slug for `<saves_dir>/cameras/`.
    #[must_use]
    pub fn car_slug(car_folder: &str) -> String {
        let s: String = car_folder
            .trim()
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() {
                    c.to_ascii_lowercase()
                } else {
                    '_'
                }
            })
            .take(64)
            .collect();
        if s.is_empty() { "car".to_string() } else { s }
    }

    /// Returns `<saves_dir>/cameras/<car_slug>.ini`.
    #[must_use]
    pub fn per_car_path(saves_dir: &Path, car_folder: &str) -> PathBuf {
        saves_dir
            .join("cameras")
            .join(format!("{}.ini", Self::car_slug(car_folder)))
    }

    /// Returns `<saves_dir>/cameras/custom_cameras.ini`.
    #[must_use]
    pub fn custom_presets_path(saves_dir: &Path) -> PathBuf {
        saves_dir.join("cameras").join("custom_cameras.ini")
    }

    /// Loads read-only default custom camera presets (`BUILTIN_PACENOTE_CAMERAS` +
    /// `Plugins/Pacenote/cameras.ini`, excluding user saves) for `[R]` slot reset (`D1-10`).
    #[must_use]
    pub fn load_default_custom_presets(game_root: Option<&Path>) -> CamerasIniDoc {
        let mut custom_presets = CamerasIniDoc::default();
        for &(name, def) in &BUILTIN_PACENOTE_CAMERAS {
            custom_presets.insert(name.to_string(), def);
        }
        if let Some(root) = game_root
            && let Some(p) = crate::vfs::resolve_path_ci(root, "Plugins/Pacenote/cameras.ini")
            && let Some(doc) = CamerasIniDoc::load(&p)
        {
            for (k, v) in doc.entries {
                // Ignore standard car-slot sections here (per `PaceNote.dll!0x100159fd`,
                // `<car>.ini` wins on car load; custom sections overlay presets).
                if !is_standard_car_camera_section(&k) {
                    custom_presets.insert(k, v);
                }
            }
        }
        custom_presets
    }

    /// Loads the layered camera override set for `car_folder`:
    /// 1. Built-in 7 `PaceNote.dll` recce presets (`CamBird`..`CamCondor`)
    /// 2. Read-only `Plugins/Pacenote/cameras.ini` (if present)
    /// 3. User `<saves_dir>/cameras/custom_cameras.ini` (if present)
    /// 4. User `<saves_dir>/cameras/<car_slug>.ini` (highest precedence for per-car slots)
    #[must_use]
    pub fn load_for_car(game_root: Option<&Path>, saves_dir: &Path, car_folder: &str) -> Self {
        let mut custom_presets = Self::load_default_custom_presets(game_root);
        if let Some(user_custom) = CamerasIniDoc::load(&Self::custom_presets_path(saves_dir)) {
            for (k, v) in user_custom.entries {
                custom_presets.insert(k, v);
            }
        }
        let per_car =
            CamerasIniDoc::load(&Self::per_car_path(saves_dir, car_folder)).unwrap_or_default();
        Self {
            per_car,
            custom_presets,
        }
    }

    /// Applies global cockpit FOV override (`NGPCarMenu` `CockpitOverrideFOV`) and per-car user
    /// slot overrides on top of `base` (`<car>.ini`) without mutating `out/rbr_game/`.
    ///
    /// Precedence (lowest → highest): `<car>.ini` -> global `CockpitOverrideFOV` -> per-car
    /// `<saves_dir>/cameras/<car_slug>.ini`.
    #[must_use]
    pub fn apply_to_car_ini(
        &self,
        base: &CarIniData,
        global_cockpit_fov_rad: Option<f32>,
    ) -> CarIniData {
        let mut out = base.clone();
        if let Some(fov_rad) = global_cockpit_fov_rad
            && fov_rad.is_finite()
            && fov_rad > 0.0
            && let Some(cam) = out.internal.as_mut()
        {
            cam.fov_rad = fov_rad;
        }
        if let Some(c) = self.per_car.get("Cam_external") {
            out.external = Some(c);
        }
        if let Some(c) = self.per_car.get("Cam_bonnet2") {
            out.bonnet2 = Some(c);
        }
        if let Some(c) = self.per_car.get("Cam_bonnet") {
            out.bonnet = Some(c);
        }
        if let Some(c) = self.per_car.get("Cam_internal") {
            out.internal = Some(c);
        }
        if let Some(c) = self.per_car.get("Cam_backseat") {
            out.backseat = Some(c);
        }
        out
    }

    /// Persists the per-car overrides atomically (or removes the file if empty).
    pub fn save_per_car(&self, saves_dir: &Path, car_folder: &str) -> io::Result<PathBuf> {
        let path = Self::per_car_path(saves_dir, car_folder);
        if self.per_car.entries.is_empty() {
            if path.is_file() {
                let _ = fs::remove_file(&path);
            }
            return Ok(path);
        }
        self.per_car.save_atomic(&path)?;
        Ok(path)
    }

    /// Persists the user custom recce/preset overrides atomically.
    pub fn save_custom_presets(&self, saves_dir: &Path) -> io::Result<PathBuf> {
        let path = Self::custom_presets_path(saves_dir);
        self.custom_presets.save_atomic(&path)?;
        Ok(path)
    }
}

fn is_standard_car_camera_section(name: &str) -> bool {
    name.eq_ignore_ascii_case("Cam_external")
        || name.eq_ignore_ascii_case("Cam_bonnet2")
        || name.eq_ignore_ascii_case("Cam_bonnet")
        || name.eq_ignore_ascii_case("Cam_internal")
        || name.eq_ignore_ascii_case("Cam_backseat")
}

/// One steering/pedal filter channel from `PC_InputFilter.ini` (`[STEER::BUTTON_DIGITAL]`,
/// `[STEER::STICK]`, `[STEER::AXIS]`).
///
/// Provenance: rbr_sse_non4gb:0x0048b310, rbr_sse_non4gb:0x0048af90, rbr_sse_non4gb:0x0048a4e0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InputFilterChannelConfig {
    pub active: bool,
    pub parabolic: bool,
    /// Polynomial curvature coefficients `(c1, c2, c3)` evaluated as
    /// `((c3 * x^2 + c2) * x^2 + c1 * |x|) * sign(x)` (`RBR!0x0048af90` line 251).
    pub curve_c1: f32,
    pub curve_c2: f32,
    pub curve_c3: f32,
    /// Rate at which output moves away from zero (units/s; `0.0` = instant).
    pub rise_rate: f32,
    /// Rate at which output returns toward zero / reverses sign (units/s; `0.0` = instant).
    pub fall_rate: f32,
    /// Maximum high-speed steering reduction fraction (`0.0..=0.95`, e.g. `0.5`).
    pub max_speed_fade: f32,
    /// Vehicle speed (m/s) at which `max_speed_fade` reaches saturation (e.g. `27.0` m/s).
    pub max_speed_fade_speed: f32,
}

impl InputFilterChannelConfig {
    /// Retail `RBR!0x004910c0` (`rbr_options_input_filter_normalize_curve`) called by Options
    /// `CURVE1` (`0x0055ce40`, `slot_c2_or_c3 = 1` -> `curve_c2`) and `CURVE2` (`0x0055ce80`,
    /// `slot_c2_or_c3 = 2` -> `curve_c3`):
    /// - Clamps `curve_c1`, `curve_c2`, `curve_c3` into `[0.0, 1.0]`.
    /// - If `curve_c2 + curve_c3 > 1.0`, reduces the *other* curved coefficient to `1.0 - edited`.
    /// - Recomputes `curve_c1 = 1.0 - curve_c2 - curve_c3` so full lock `f(±1.0) == ±1.0` holds.
    ///
    /// Provenance: rbr_sse_non4gb:0x004910c0, rbr_sse_non4gb:0x0055ce40, rbr_sse_non4gb:0x0055ce80
    pub fn set_curve_coeff(&mut self, slot_c2_or_c3: usize, value: f32) {
        let v = if value.is_finite() {
            value.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.curve_c1 = if self.curve_c1.is_finite() {
            self.curve_c1.clamp(0.0, 1.0)
        } else {
            1.0
        };
        self.curve_c2 = if self.curve_c2.is_finite() {
            self.curve_c2.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.curve_c3 = if self.curve_c3.is_finite() {
            self.curve_c3.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if slot_c2_or_c3 == 2 {
            self.curve_c3 = v;
            if self.curve_c2 + self.curve_c3 > 1.0 {
                self.curve_c2 = (1.0 - self.curve_c3).clamp(0.0, 1.0);
            }
        } else {
            self.curve_c2 = v;
            if self.curve_c2 + self.curve_c3 > 1.0 {
                self.curve_c3 = (1.0 - self.curve_c2).clamp(0.0, 1.0);
            }
        }
        self.curve_c1 = (1.0 - self.curve_c2 - self.curve_c3).clamp(0.0, 1.0);
    }

    /// Retail `CCarControlInputFilter::OnCarVelocitySlip` (`rbr_sse_non4gb:0x0048aa10`):
    /// computes the lateral-slip attenuated effective speed `[esi+0x36c]` fed to speed-dependent
    /// steering fade (`0x0048a4e0`) so high-slip drifts do not over-damp rapid counter-steer:
    /// - Returns `0.0` when `2D planar speed <= 0.01 m/s` or when stationary/reversing
    ///   (`local_vel_fwd_mps <= 0.0`).
    /// - When moving forward, scales `|speed_mps|` by `1.0 - clamp(|vx_norm / sin(60°)|, 0.0, 1.0)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0048aa10
    #[must_use]
    pub fn slip_attenuated_speed(
        speed_mps: f32,
        local_vel_left_mps: f32,
        local_vel_fwd_mps: f32,
    ) -> f32 {
        if !speed_mps.is_finite() || !local_vel_left_mps.is_finite() || !local_vel_fwd_mps.is_finite()
        {
            return 0.0;
        }
        let planar = local_vel_left_mps.hypot(local_vel_fwd_mps);
        if planar <= 0.01 || local_vel_fwd_mps <= 0.0 {
            return 0.0;
        }
        let vx_norm = local_vel_left_mps / planar;
        let sin_60_deg = (std::f32::consts::FRAC_PI_3).sin();
        let slip_ratio = (vx_norm / sin_60_deg).abs().clamp(0.0, 1.0);
        speed_mps.abs() * (1.0 - slip_ratio)
    }

    /// Exact RBR speed-fade scale factor (`RBR!0x0048a4e0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048a4e0
    #[must_use]
    pub fn speed_scale(&self, speed_mps: f32) -> f32 {
        if !speed_mps.is_finite()
            || !self.max_speed_fade.is_finite()
            || !self.max_speed_fade_speed.is_finite()
            || self.max_speed_fade <= 0.0
            || self.max_speed_fade_speed <= 0.0
        {
            return 1.0;
        }
        let fade = self.max_speed_fade;
        let speed = speed_mps.abs();
        if speed < self.max_speed_fade_speed {
            1.0 - (speed / self.max_speed_fade_speed) * fade
        } else {
            1.0 - fade
        }
    }

    /// Evaluates one frame of RBR's `CCarControlInputFilter::FilterChannel` (`RBR!0x0048af90`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048af90, rbr_sse_non4gb:0x0048a4e0
    #[must_use]
    pub fn step(&self, raw: f32, prev: f32, speed_mps: f32, dt: f32) -> f32 {
        let raw = if raw.is_finite() {
            raw.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let prev = if prev.is_finite() {
            prev.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        // Native `RBR!0x0048af90`: early-return when inactive OR `raw == prev`, before curvature
        // and speed fade.
        if !self.active || raw == prev {
            return raw;
        }
        let dt = if dt.is_finite() {
            dt.clamp(0.0, 0.2)
        } else {
            0.0
        };

        // 1. Parabolic / polynomial curvature (`RBR!0x0048af90` lines 238-253).
        let sign = if raw < 0.0 { -1.0f32 } else { 1.0f32 };
        let abs_in = raw.abs();
        let mut target = if self.parabolic {
            ((self.curve_c3 * abs_in * abs_in + self.curve_c2) * abs_in * abs_in
                + self.curve_c1 * abs_in)
                * sign
        } else {
            raw
        };

        // 2. Speed-dependent fade (`RBR!0x0048a4e0`, lines 254-265).
        let speed_scale = self.speed_scale(speed_mps);
        target = (target * speed_scale).clamp(-1.0, 1.0);

        if (target - prev).abs() < 1e-7 || (self.rise_rate <= 0.0 && self.fall_rate <= 0.0) {
            return target;
        }

        // 3. Asymmetric RiseRate / FallRate slew-rate limiting in target's sign frame
        //    (`RBR!0x0048af90` lines 271-309).
        let mut tgt = if sign < 0.0 { -target } else { target };
        let mut cur = if sign < 0.0 { -prev } else { prev };

        if cur <= tgt {
            if cur >= 0.0 {
                if cur < tgt && self.rise_rate > 0.0 {
                    let next = cur + self.rise_rate * speed_scale * dt;
                    if next < tgt {
                        tgt = next;
                    }
                }
            } else if self.fall_rate > 0.0 {
                // Reversing direction across zero: unwind at `FallRate * speed_scale` stopping at 0.0.
                let next = cur + self.fall_rate * speed_scale * dt;
                tgt = next.min(0.0);
            }
        } else if self.fall_rate > 0.0 {
            cur -= self.fall_rate * speed_scale * dt;
            if tgt < cur {
                tgt = cur;
            }
        }

        if sign < 0.0 { -tgt } else { tgt }
    }
}

/// Complete steering input filter configuration from `PC_InputFilter.ini` (`RBR!0x0048b310`).
///
/// Provenance: rbr_sse_non4gb:0x0048b310
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InputFilterConfig {
    pub steer_digital: InputFilterChannelConfig,
    pub steer_stick: InputFilterChannelConfig,
    pub steer_axis: InputFilterChannelConfig,
    /// Per-pedal filter channels (`FE[116]` `RBR!0x0055d220` + NGP `EHANDBRAKE`/`CLUTCH`).
    pub throttle_axis: InputFilterChannelConfig,
    pub footbrake_axis: InputFilterChannelConfig,
    pub handbrake_axis: InputFilterChannelConfig,
    pub clutch_axis: InputFilterChannelConfig,
}

impl InputFilterConfig {
    /// Retail linear neutral pedal channel (`RBR!0x0048bb70`: `c1 = 1.0, c2 = 0.0, c3 = 0.0`).
    #[must_use]
    pub const fn default_pedal_channel() -> InputFilterChannelConfig {
        InputFilterChannelConfig {
            active: true,
            parabolic: false,
            curve_c1: 1.0,
            curve_c2: 0.0,
            curve_c3: 0.0,
            rise_rate: 0.0,
            fall_rate: 0.0,
            max_speed_fade: 0.0,
            max_speed_fade_speed: 0.0,
        }
    }
}

impl Default for InputFilterConfig {
    fn default() -> Self {
        Self {
            // Retail `RBR!0x0048bb70` initializes all 20 filter channels to linear
            // `(c1 = 1.0, c2 = 0.0, c3 = 0.0)`, and `RBR!0x0048b310` defaults
            // `[STEER::BUTTON_DIGITAL]` to `RiseRate = 0.3` (`0x3e99999a`), `FallRate = 0.5`
            // (`0x3f000000`), `MaxSpeedFade = 0.5`, `MaxSpeedFadeSpeed = 27.0` (`A1-O3-1`, `A1-O3-2`).
            steer_digital: InputFilterChannelConfig {
                active: true,
                parabolic: false,
                curve_c1: 1.0,
                curve_c2: 0.0,
                curve_c3: 0.0,
                rise_rate: 0.3,
                fall_rate: 0.5,
                max_speed_fade: 0.5,
                max_speed_fade_speed: 27.0,
            },
            // Retail `RBR!0x0048b55c..0x0048b6dc`: `[STEER::STICK]` defaults `Active = true`,
            // `Parabolic = true`, `MaxSpeedFade = 0.5`, `MaxSpeedFadeSpeed = 27.0`, leaving
            // `(curve_c1, curve_c2, curve_c3) = (1.0, 0.0, 0.0)` from `0x0048bb70` untouched.
            steer_stick: InputFilterChannelConfig {
                active: true,
                parabolic: true,
                curve_c1: 1.0,
                curve_c2: 0.0,
                curve_c3: 0.0,
                rise_rate: 0.0,
                fall_rate: 0.0,
                max_speed_fade: 0.5,
                max_speed_fade_speed: 27.0,
            },
            // Retail `RBR!0x0048b6e2..0x0048b862`: `[STEER::AXIS]` defaults `Active = true`,
            // `Parabolic = true`, `MaxSpeedFade = 0.3`, `MaxSpeedFadeSpeed = 35.0`, leaving
            // `(curve_c1, curve_c2, curve_c3) = (1.0, 0.0, 0.0)` from `0x0048bb70` untouched.
            steer_axis: InputFilterChannelConfig {
                active: true,
                parabolic: true,
                curve_c1: 1.0,
                curve_c2: 0.0,
                curve_c3: 0.0,
                rise_rate: 0.0,
                fall_rate: 0.0,
                max_speed_fade: 0.3,
                max_speed_fade_speed: 35.0,
            },
            throttle_axis: Self::default_pedal_channel(),
            footbrake_axis: Self::default_pedal_channel(),
            handbrake_axis: Self::default_pedal_channel(),
            clutch_axis: Self::default_pedal_channel(),
        }
    }
}

/// Parses `PC_InputFilter.ini` (or `PC_InputFilter.ini.bak`) per `RBR!0x0048b310`.
///
/// Provenance: rbr_sse_non4gb:0x0048b310, rbr_sse_non4gb:0x0048bb70
#[must_use]
pub fn parse_input_filter_ini(doc: &IniDoc) -> InputFilterConfig {
    let mut cfg = InputFilterConfig::default();

    if let Some(sec) = doc.section("STEER::BUTTON_DIGITAL") {
        cfg.steer_digital.active = sec.get_bool("Active").unwrap_or(cfg.steer_digital.active);
        cfg.steer_digital.rise_rate = sec
            .get_f32("RiseRate")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_digital.rise_rate);
        cfg.steer_digital.fall_rate = sec
            .get_f32("FallRate")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_digital.fall_rate);
        cfg.steer_digital.max_speed_fade = sec
            .get_f32("MaxSpeedFade")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_digital.max_speed_fade);
        cfg.steer_digital.max_speed_fade_speed = sec
            .get_f32("MaxSpeedFadeSpeed")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_digital.max_speed_fade_speed);
    }

    // Retail `RBR!0x0048b55c..0x0048b6dc`: `[STEER::STICK]` reads only `Active`, `Parabolic`,
    // `MaxSpeedFade`, and `MaxSpeedFadeSpeed` — never `RiseRate`/`FallRate`, and never overwrites
    // the `(c1 = 1.0, c2 = 0.0, c3 = 0.0)` polynomial coefficients initialized by `0x0048bb70`.
    if let Some(sec) = doc.section("STEER::STICK") {
        cfg.steer_stick.active = sec.get_bool("Active").unwrap_or(cfg.steer_stick.active);
        cfg.steer_stick.parabolic = sec
            .get_bool("Parabolic")
            .unwrap_or(cfg.steer_stick.parabolic);
        cfg.steer_stick.max_speed_fade = sec
            .get_f32("MaxSpeedFade")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_stick.max_speed_fade);
        cfg.steer_stick.max_speed_fade_speed = sec
            .get_f32("MaxSpeedFadeSpeed")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_stick.max_speed_fade_speed);
    }

    // Retail `RBR!0x0048b6e2..0x0048b862`: `[STEER::AXIS]` reads only `Active`, `Parabolic`,
    // `MaxSpeedFade`, and `MaxSpeedFadeSpeed` — never `RiseRate`/`FallRate`, and never overwrites
    // `(c1 = 1.0, c2 = 0.0, c3 = 0.0)` initialized by `0x0048bb70`.
    if let Some(sec) = doc.section("STEER::AXIS") {
        cfg.steer_axis.active = sec.get_bool("Active").unwrap_or(cfg.steer_axis.active);
        cfg.steer_axis.parabolic = sec
            .get_bool("Parabolic")
            .unwrap_or(cfg.steer_axis.parabolic);
        cfg.steer_axis.max_speed_fade = sec
            .get_f32("MaxSpeedFade")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_axis.max_speed_fade);
        cfg.steer_axis.max_speed_fade_speed = sec
            .get_f32("MaxSpeedFadeSpeed")
            .filter(|v| v.is_finite())
            .unwrap_or(cfg.steer_axis.max_speed_fade_speed);
    }

    for (sec_name, ch) in [
        ("THROTTLE::AXIS", &mut cfg.throttle_axis),
        ("FOOTBRAKE::AXIS", &mut cfg.footbrake_axis),
        ("HANDBRAKE::AXIS", &mut cfg.handbrake_axis),
        ("CLUTCH::AXIS", &mut cfg.clutch_axis),
    ] {
        if let Some(sec) = doc.section(sec_name) {
            ch.active = sec.get_bool("Active").unwrap_or(ch.active);
            ch.parabolic = sec.get_bool("Parabolic").unwrap_or(ch.parabolic);
            ch.rise_rate = sec
                .get_f32("RiseRate")
                .filter(|v| v.is_finite())
                .unwrap_or(ch.rise_rate);
            ch.fall_rate = sec
                .get_f32("FallRate")
                .filter(|v| v.is_finite())
                .unwrap_or(ch.fall_rate);
        }
    }

    cfg
}

/// Axis inversion flags parsed from `<game_root>/input.ini` (`[Settings]`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct InputSettings {
    pub invert_steering: bool,
    pub invert_throttle: bool,
    pub invert_brake: bool,
    pub invert_combined: bool,
    pub invert_handbrake: bool,
    pub invert_clutch: bool,
}

/// Parses `<game_root>/input.ini` `[Settings]` axis inversion flags.
#[must_use]
pub fn parse_input_ini(doc: &IniDoc) -> InputSettings {
    let Some(sec) = doc.section("Settings") else {
        return InputSettings::default();
    };
    InputSettings {
        invert_steering: sec.get_bool("InvertSteeringAxis").unwrap_or(false),
        invert_throttle: sec.get_bool("InvertThrottleAxis").unwrap_or(false),
        invert_brake: sec.get_bool("InvertBrakeAxis").unwrap_or(false),
        invert_combined: sec.get_bool("InvertCombinedAxis").unwrap_or(false),
        invert_handbrake: sec.get_bool("InvertHandbrakeAxis").unwrap_or(false),
        invert_clutch: sec.get_bool("InvertClutchAxis").unwrap_or(false),
    }
}

/// Extracts `[TextureInfo]` texture, shadow-texture, and specular-texture arrays from a stage INI.
#[must_use]
pub fn parse_stage_texture_info(doc: &IniDoc) -> StageTextureInfo {
    let Some(sec) = doc.section("TextureInfo") else {
        return StageTextureInfo::default();
    };
    let num_tex = sec.get_u32("NumTextures").unwrap_or(0);
    let num_shadow = sec.get_u32("NumShadowTextures").unwrap_or(0);
    let num_spec = sec.get_u32("NumSpecularTextures").unwrap_or(0);
    let mut tex_pairs: Vec<(u32, String)> = Vec::new();
    let mut shadow_pairs: Vec<(u32, String)> = Vec::new();
    let mut spec_pairs: Vec<(u32, String)> = Vec::new();
    for (k, v) in sec.iter() {
        let low = k.to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix("texture")
            && !rest.is_empty()
            && rest.bytes().all(|b| b.is_ascii_digit())
            && (rest == "0" || !rest.starts_with('0'))
            && let Ok(idx) = rest.parse::<u32>()
            && idx < num_tex
        {
            tex_pairs.push((idx, strip_quotes(v).to_string()));
        } else if let Some(rest) = low.strip_prefix("shadowtexture")
            && !rest.is_empty()
            && rest.bytes().all(|b| b.is_ascii_digit())
            && (rest == "0" || !rest.starts_with('0'))
            && let Ok(idx) = rest.parse::<u32>()
            && idx < num_shadow
        {
            shadow_pairs.push((idx, strip_quotes(v).to_string()));
        } else if let Some(rest) = low.strip_prefix("speculartexture")
            && !rest.is_empty()
            && rest.bytes().all(|b| b.is_ascii_digit())
            && (rest == "0" || !rest.starts_with('0'))
            && let Ok(idx) = rest.parse::<u32>()
            && idx < num_spec
        {
            spec_pairs.push((idx, strip_quotes(v).to_string()));
        }
    }
    let collect_sorted = |mut pairs: Vec<(u32, String)>| -> Vec<String> {
        pairs.sort_by_key(|(i, _)| *i);
        pairs.dedup_by_key(|(i, _)| *i);
        pairs.into_iter().map(|(_, v)| v).collect()
    };
    StageTextureInfo {
        textures: collect_sorted(tex_pairs),
        shadow_textures: collect_sorted(shadow_pairs),
        specular_textures: collect_sorted(spec_pairs),
    }
}

/// RSF `TextureFilenameMap*.ini` tab-separated texture deduplication table.
#[derive(Debug, Clone, Default)]
pub struct TextureFilenameMap {
    /// Normalized lowercase relative path (`/`-separated) -> remapped target path.
    mappings: BTreeMap<String, String>,
}

impl TextureFilenameMap {
    #[must_use]
    pub fn parse_bytes(bytes: &[u8]) -> Self {
        let raw = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
        let text = decode_latin1(raw);
        Self::parse_str(&text)
    }

    /// Parses binary RSF `Maps/TextureFilenameMap.dat` (little-endian `u32` pair count followed
    /// by `count` pairs of NUL-terminated Latin-1 `(orig, target)` paths).
    #[must_use]
    pub fn parse_dat_bytes(bytes: &[u8]) -> Self {
        let mut mappings = BTreeMap::new();
        if bytes.len() < 4 {
            return Self { mappings };
        }
        let pair_count = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as usize;
        let mut cursor = 4usize;
        let read_cstr = |buf: &[u8], pos: &mut usize| -> Option<String> {
            if *pos >= buf.len() {
                return None;
            }
            let rel_end = buf[*pos..].iter().position(|&b| b == 0)?;
            let s = decode_latin1(&buf[*pos..*pos + rel_end]);
            *pos += rel_end + 1;
            Some(s)
        };
        for _ in 0..pair_count {
            let Some(orig) = read_cstr(bytes, &mut cursor) else {
                break;
            };
            let Some(target) = read_cstr(bytes, &mut cursor) else {
                break;
            };
            let key = normalize_rel_path(orig.trim());
            let val = normalize_rel_path(target.trim());
            if !key.is_empty() && !val.is_empty() {
                mappings.insert(key, val);
            }
        }
        Self { mappings }
    }

    /// Merges entries from `other` into `self` (overwriting matching keys).
    pub fn extend(&mut self, other: Self) {
        self.mappings.extend(other.mappings);
    }

    /// Iterates over all `(normalized_key, normalized_target)` entries.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str)> {
        self.mappings.iter().map(|(k, v)| (k.as_str(), v.as_str()))
    }

    #[must_use]
    pub fn parse_str(input: &str) -> Self {
        let input = input.strip_prefix('\u{feff}').unwrap_or(input);
        let mut mappings = BTreeMap::new();
        for raw_line in input.lines() {
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with(';') || line.starts_with('#') {
                continue;
            }
            if let Some((orig, target)) = line.split_once('\t') {
                let key = normalize_rel_path(orig.trim());
                let val = normalize_rel_path(target.trim());
                if !key.is_empty() && !val.is_empty() {
                    mappings.insert(key, val);
                }
            }
        }
        Self { mappings }
    }

    #[must_use]
    pub fn resolve(&self, path: &str) -> Option<&str> {
        self.mappings
            .get(&normalize_rel_path(path))
            .map(String::as_str)
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.mappings.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.mappings.is_empty()
    }
}

/// Canonical RBR weather / sky preset kinds matching `Maps/TrackSettings*.ini` section tags
/// (`crisp_clear`, `partcloud`, `overcast`, `lightfog`, `heavyfog`, `lightrain`, `heavyrain`,
/// `lightsnow`, `heavysnow`) and `RBR!0x004a9250` / `0x004a9b80`.
///
/// Provenance: hedgehog3d_dll:0x100526f0, rbr_sse_non4gb:0x004a9250, rbr_sse_non4gb:0x004a9b80
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WeatherPresetKind {
    Clear,
    PartlyCloudy,
    Overcast,
    LightFog,
    HeavyFog,
    LightRain,
    HeavyRain,
    LightSnow,
    HeavySnow,
}

impl WeatherPresetKind {
    /// Parses a CLI/UI weather name (e.g. `"clear"`, `"cloudy"`, `"overcast"`, `"fog"`,
    /// `"heavyfog"`, `"rain"`, `"heavyrain"`, `"snow"`, `"heavysnow"`).
    #[must_use]
    pub fn parse_name(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "clear" | "crisp" | "sunny" | "dry" => Some(Self::Clear),
            "cloudy" | "partcloud" | "partlycloudy" | "hazy" => Some(Self::PartlyCloudy),
            "overcast" | "heavycloud" | "damp" => Some(Self::Overcast),
            "fog" | "lightfog" | "mist" => Some(Self::LightFog),
            "heavyfog" | "densefog" => Some(Self::HeavyFog),
            "rain" | "lightrain" | "wet" => Some(Self::LightRain),
            "heavyrain" | "storm" => Some(Self::HeavyRain),
            "snow" | "lightsnow" => Some(Self::LightSnow),
            "heavysnow" | "blizzard" => Some(Self::HeavySnow),
            _ => None,
        }
    }

    #[must_use]
    pub const fn is_rain(self) -> bool {
        matches!(self, Self::LightRain | Self::HeavyRain)
    }

    #[must_use]
    pub const fn is_snow(self) -> bool {
        matches!(self, Self::LightSnow | Self::HeavySnow)
    }

    /// Normalized precipitation intensity in `[0.0, 1.0]` matching `RBR!0x004a9b80 * 0.01`.
    #[must_use]
    pub const fn default_precipitation(self) -> f32 {
        match self {
            Self::Clear | Self::PartlyCloudy | Self::Overcast | Self::LightFog | Self::HeavyFog => {
                0.0
            }
            Self::LightRain | Self::LightSnow => 0.45,
            Self::HeavyRain | Self::HeavySnow => 0.95,
        }
    }

    /// Default road/surface wetness in `[0.0, 1.0]` implied by this weather preset.
    #[must_use]
    pub const fn default_wetness(self) -> f32 {
        match self {
            Self::Clear | Self::PartlyCloudy => 0.0,
            Self::Overcast | Self::LightFog => 0.12,
            Self::HeavyFog => 0.20,
            Self::LightRain => 0.62,
            Self::HeavyRain => 0.95,
            Self::LightSnow | Self::HeavySnow => 0.18,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Clear => "CLEAR",
            Self::PartlyCloudy => "CLOUDY",
            Self::Overcast => "OVERCAST",
            Self::LightFog => "FOG",
            Self::HeavyFog => "HEAVY FOG",
            Self::LightRain => "RAIN",
            Self::HeavyRain => "HEAVY RAIN",
            Self::LightSnow => "SNOW",
            Self::HeavySnow => "HEAVY SNOW",
        }
    }

    /// Infers `WeatherPresetKind` from a `TrackSettings*.ini` section name such as
    /// `"127N_heavyrain_heavycloud"`, `"127O_N_lightfog_heavycloud"`, or `"10O_N_heavysnow_heavycloud"`.
    #[must_use]
    pub fn from_track_settings_section(section_name: &str) -> Self {
        let low = section_name.to_ascii_lowercase();
        if low.contains("heavyrain") {
            Self::HeavyRain
        } else if low.contains("lightrain") || (low.contains("rain") && !low.contains("norain")) {
            Self::LightRain
        } else if low.contains("heavysnow") {
            Self::HeavySnow
        } else if low.contains("lightsnow") || (low.contains("snow") && !low.contains("nosnow")) {
            Self::LightSnow
        } else if low.contains("heavyfog") {
            Self::HeavyFog
        } else if low.contains("lightfog") || low.contains("fog") {
            Self::LightFog
        } else if low.contains("heavycloud") || low.contains("overcast") || low.contains("norain") {
            Self::Overcast
        } else if low.contains("partcloud") || low.contains("lightcloud") || low.contains("hazy") {
            Self::PartlyCloudy
        } else {
            Self::Clear
        }
    }
}

/// Complete weather, atmospheric fog, lighting, and wet-surface specular preset parsed from
/// `Maps/TrackSettings*.ini` (`HedgeHog3D.dll!0x100526f0`, `0x10067930`).
///
/// Provenance: hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10067930
#[derive(Debug, Clone, PartialEq)]
pub struct TrackWeatherPreset {
    pub section_name: String,
    pub kind: WeatherPresetKind,
    pub sun_dir: [f32; 3],
    pub sun_intensity: f32,
    pub sun_offset: f32,
    pub ambient_rgb: [f32; 3],
    pub diffuse_rgb: [f32; 3],
    pub car_ambient_lighting: f32,
    pub car_diffuse_lighting: f32,
    pub car_shadow_alpha: f32,
    pub car_deep_shadow_alpha: f32,
    pub character_lighting: f32,
    pub particle_lighting: f32,
    pub use_fog: bool,
    pub fog_rgb: [f32; 3],
    pub fog_start: f32,
    pub fog_end: f32,
    pub superbowl_fog_start: f32,
    pub superbowl_fog_end: f32,
    pub superbowl_scale: f32,
    pub specular_alpha: f32,
    pub specular_glossiness: f32,
    pub terrain_reflectance: f32,
    pub terrain_reflectance_rgb: [f32; 3],
    pub skybox_name: String,
    pub skybox_saturation: f32,
    pub skybox_scale: f32,
    pub cloud_name: String,
    pub cloud_scale: f32,
    pub rayleigh_multiplier: f32,
    pub mie_multiplier: f32,
    pub extinction: f32,
    pub inscattering: f32,
    pub turbidity: f32,
    pub greenstein_value: f32,
    /// Derived precipitation intensity (`0.0..=1.0`, matching `RBR!0x004a9b80 * 0.01`).
    pub precipitation_intensity: f32,
    /// Derived surface wetness (`0.0..=1.0`, combining weather preset + stage condition).
    pub wetness: f32,
}

impl TrackWeatherPreset {
    /// Returns an authentic baseline preset for `kind` when no stage-specific `TrackSettings*.ini`
    /// section is present (for example on community BTB stages).
    #[must_use]
    pub fn default_for(kind: WeatherPresetKind, condition_wetness: f32) -> Self {
        let wetness = kind.default_wetness().max(condition_wetness).clamp(0.0, 1.0);
        let (use_fog, fog_rgb, fog_start, fog_end, sky_sat, sun_int, spec_alpha, terr_refl, diffuse) =
            match kind {
                WeatherPresetKind::Clear => (
                    false,
                    [0.54, 0.68, 0.86],
                    260.0,
                    1200.0,
                    0.50,
                    110.0,
                    0.22,
                    0.06,
                    [0.50, 0.50, 0.49],
                ),
                WeatherPresetKind::PartlyCloudy => (
                    false,
                    [0.58, 0.68, 0.80],
                    220.0,
                    950.0,
                    0.42,
                    95.0,
                    0.24,
                    0.08,
                    [0.49, 0.50, 0.49],
                ),
                WeatherPresetKind::Overcast => (
                    true,
                    [0.62, 0.65, 0.70],
                    90.0,
                    580.0,
                    0.18,
                    72.0,
                    0.28,
                    0.10,
                    [0.46, 0.47, 0.48],
                ),
                WeatherPresetKind::LightFog => (
                    true,
                    [0.72, 0.75, 0.78],
                    15.0,
                    240.0,
                    0.12,
                    68.0,
                    0.30,
                    0.10,
                    [0.45, 0.46, 0.47],
                ),
                WeatherPresetKind::HeavyFog => (
                    true,
                    [0.78, 0.79, 0.81],
                    -20.0,
                    110.0,
                    0.08,
                    58.0,
                    0.34,
                    0.10,
                    [0.42, 0.43, 0.45],
                ),
                WeatherPresetKind::LightRain => (
                    true,
                    [0.64, 0.67, 0.71],
                    10.0,
                    300.0,
                    0.12,
                    70.0,
                    0.42,
                    0.14,
                    [0.45, 0.46, 0.48],
                ),
                WeatherPresetKind::HeavyRain => (
                    true,
                    [0.51, 0.53, 0.58],
                    -40.0,
                    220.0,
                    0.08,
                    60.0,
                    0.50,
                    0.18,
                    [0.40, 0.42, 0.46],
                ),
                WeatherPresetKind::LightSnow => (
                    true,
                    [0.72, 0.74, 0.78],
                    20.0,
                    320.0,
                    0.10,
                    75.0,
                    0.20,
                    0.10,
                    [0.46, 0.47, 0.50],
                ),
                WeatherPresetKind::HeavySnow => (
                    true,
                    [0.74, 0.76, 0.80],
                    -10.0,
                    170.0,
                    0.04,
                    62.0,
                    0.18,
                    0.09,
                    [0.40, 0.42, 0.46],
                ),
            };
        Self {
            section_name: format!("default_{}", kind.label().to_ascii_lowercase().replace(' ', "_")),
            kind,
            sun_dir: [-0.55, -0.68, 0.48],
            sun_intensity: sun_int,
            sun_offset: 0.0,
            ambient_rgb: [0.50, 0.50, 0.52],
            diffuse_rgb: diffuse,
            car_ambient_lighting: 1.50,
            car_diffuse_lighting: 1.40,
            car_shadow_alpha: if kind.is_rain() || kind.is_snow() || matches!(kind, WeatherPresetKind::HeavyFog) {
                0.0
            } else {
                0.24
            },
            car_deep_shadow_alpha: 1.0,
            character_lighting: 1.0,
            particle_lighting: 1.0,
            use_fog,
            fog_rgb,
            fog_start,
            fog_end,
            superbowl_fog_start: fog_start,
            superbowl_fog_end: fog_end,
            superbowl_scale: 0.2,
            specular_alpha: spec_alpha,
            specular_glossiness: if wetness > 0.4 { 4.5 } else { 3.2 },
            terrain_reflectance: terr_refl,
            terrain_reflectance_rgb: [0.46, 0.46, 0.48],
            skybox_name: "Evening_clear".to_string(),
            skybox_saturation: sky_sat,
            skybox_scale: 90.0,
            cloud_name: match kind {
                WeatherPresetKind::Clear => "Us_clear02",
                WeatherPresetKind::PartlyCloudy => "Us_partly_clouded",
                WeatherPresetKind::Overcast => "Us_overcast",
                WeatherPresetKind::LightFog | WeatherPresetKind::HeavyFog => "Us_clouded",
                WeatherPresetKind::LightRain
                | WeatherPresetKind::HeavyRain
                | WeatherPresetKind::LightSnow
                | WeatherPresetKind::HeavySnow => "Us_precipitation",
            }
            .to_string(),
            cloud_scale: 8.0,
            rayleigh_multiplier: 0.25,
            mie_multiplier: 0.001,
            extinction: 0.45,
            inscattering: 0.20,
            turbidity: 0.0,
            greenstein_value: 0.8,
            precipitation_intensity: kind.default_precipitation(),
            wetness,
        }
    }
    /// Compiled fallback values pushed by `HedgeHog3D.dll!0x100526f0..0x10053375` (`A1-O4-4`)
    /// whenever an active `TrackSettings*.ini` section omits individual keys.
    ///
    /// Provenance: hedgehog3d_dll:0x100526f0
    #[must_use]
    pub fn hh3d_compiled_defaults(kind: WeatherPresetKind) -> Self {
        Self {
            section_name: format!("hh3d_{}", kind.label().to_ascii_lowercase().replace(' ', "_")),
            kind,
            sun_dir: [0.0, -1.0, 0.0],
            sun_intensity: 82.0,
            sun_offset: 0.0,
            ambient_rgb: [0.0, 0.0, 0.0],
            diffuse_rgb: [1.0, 1.0, 1.0],
            car_ambient_lighting: 1.0,
            car_diffuse_lighting: 1.0,
            car_shadow_alpha: 0.3,
            car_deep_shadow_alpha: 1.0,
            character_lighting: 1.0,
            particle_lighting: 1.0,
            use_fog: false,
            fog_rgb: [0.0, 0.0, 0.0],
            fog_start: 0.0,
            fog_end: 1000.0,
            superbowl_fog_start: 0.0,
            superbowl_fog_end: 1000.0,
            superbowl_scale: 0.8,
            specular_alpha: 0.3,
            specular_glossiness: 2.0,
            terrain_reflectance: 0.5,
            terrain_reflectance_rgb: [0.5, 0.5, 0.5],
            skybox_name: String::new(),
            skybox_saturation: 1.0,
            skybox_scale: 30.6,
            cloud_name: String::new(),
            cloud_scale: 1.2,
            rayleigh_multiplier: 0.46,
            mie_multiplier: 0.005,
            extinction: 0.66,
            inscattering: 0.17,
            turbidity: 1.2,
            greenstein_value: 0.94,
            precipitation_intensity: kind.default_precipitation(),
            wetness: kind.default_wetness(),
        }
    }
}

/// Parses all weather preset sections in a `TrackSettings*.ini` document (`HedgeHog3D.dll!0x100526f0`).
///
/// Provenance: hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10067930
#[must_use]
pub fn parse_track_settings_ini(doc: &IniDoc) -> Vec<TrackWeatherPreset> {
    let mut out = Vec::new();
    for sec in doc.sections() {
        if sec.name.is_empty() {
            continue;
        }
        // Only include genuine TrackSettings weather sections (skipping any stray metadata sections).
        if sec.get("SunDir").is_none()
            && sec.get("FogEnd").is_none()
            && sec.get("AmbientRed").is_none()
        {
            continue;
        }
        let kind = WeatherPresetKind::from_track_settings_section(&sec.name);
        let base = TrackWeatherPreset::hh3d_compiled_defaults(kind);
        let preset = TrackWeatherPreset {
            section_name: sec.name.clone(),
            kind,
            sun_dir: sec.get_vec3("SunDir").unwrap_or(base.sun_dir),
            sun_intensity: sec.get_f32("Sun_Intensity").unwrap_or(base.sun_intensity),
            sun_offset: sec.get_f32("SunOffset").unwrap_or(base.sun_offset),
            ambient_rgb: [
                sec.get_f32("AmbientRed").unwrap_or(base.ambient_rgb[0]),
                sec.get_f32("AmbientGreen").unwrap_or(base.ambient_rgb[1]),
                sec.get_f32("AmbientBlue").unwrap_or(base.ambient_rgb[2]),
            ],
            diffuse_rgb: [
                sec.get_f32("DiffuseRed").unwrap_or(base.diffuse_rgb[0]),
                sec.get_f32("DiffuseGreen").unwrap_or(base.diffuse_rgb[1]),
                sec.get_f32("DiffuseBlue").unwrap_or(base.diffuse_rgb[2]),
            ],
            car_ambient_lighting: sec
                .get_f32("Car_Ambient_Lighting")
                .unwrap_or(base.car_ambient_lighting),
            car_diffuse_lighting: sec
                .get_f32("Car_Diffuse_Lighting")
                .unwrap_or(base.car_diffuse_lighting),
            car_shadow_alpha: sec
                .get_f32("Car_Shadow_Alpha")
                .unwrap_or(base.car_shadow_alpha),
            car_deep_shadow_alpha: sec
                .get_f32("Car_Deep_Shadow_Alpha")
                .unwrap_or(base.car_deep_shadow_alpha),
            character_lighting: sec
                .get_f32("Character_Lighting")
                .unwrap_or(base.character_lighting),
            particle_lighting: sec
                .get_f32("Particle_Lighting")
                .unwrap_or(base.particle_lighting),
            use_fog: sec.get_bool("UseFog").unwrap_or(base.use_fog),
            fog_rgb: [
                sec.get_f32("FogRed").unwrap_or(base.fog_rgb[0]),
                sec.get_f32("FogGreen").unwrap_or(base.fog_rgb[1]),
                sec.get_f32("FogBlue").unwrap_or(base.fog_rgb[2]),
            ],
            fog_start: sec.get_f32("FogStart").unwrap_or(base.fog_start),
            fog_end: sec.get_f32("FogEnd").unwrap_or(base.fog_end),
            superbowl_fog_start: sec
                .get_f32("SuperbowlFogStart")
                .unwrap_or(base.superbowl_fog_start),
            superbowl_fog_end: sec
                .get_f32("SuperbowlFogEnd")
                .unwrap_or(base.superbowl_fog_end),
            superbowl_scale: sec
                .get_f32("Superbowl_Scale")
                .unwrap_or(base.superbowl_scale),
            specular_alpha: sec.get_f32("Specular_Alpha").unwrap_or(base.specular_alpha),
            specular_glossiness: sec
                .get_f32("Specular_Glossiness")
                .unwrap_or(base.specular_glossiness),
            terrain_reflectance: sec
                .get_f32("Terrain_Reflectance")
                .unwrap_or(base.terrain_reflectance),
            terrain_reflectance_rgb: [
                sec.get_f32("Terrain_Reflectance_Red")
                    .unwrap_or(base.terrain_reflectance_rgb[0]),
                sec.get_f32("Terrain_Reflectance_Green")
                    .unwrap_or(base.terrain_reflectance_rgb[1]),
                sec.get_f32("Terrain_Reflectance_Blue")
                    .unwrap_or(base.terrain_reflectance_rgb[2]),
            ],
            skybox_name: sec
                .get_unquoted("SkyboxName")
                .unwrap_or(&base.skybox_name)
                .to_string(),
            skybox_saturation: sec
                .get_f32("SkyboxSaturation")
                .unwrap_or(base.skybox_saturation),
            skybox_scale: sec.get_f32("Skybox_Scale").unwrap_or(base.skybox_scale),
            cloud_name: sec
                .get_unquoted("CloudName")
                .unwrap_or(&base.cloud_name)
                .to_string(),
            cloud_scale: sec.get_f32("Cloud_Scale").unwrap_or(base.cloud_scale),
            rayleigh_multiplier: sec
                .get_f32("Rayleigh_Multiplier")
                .unwrap_or(base.rayleigh_multiplier),
            mie_multiplier: sec.get_f32("Mie_Multiplier").unwrap_or(base.mie_multiplier),
            extinction: sec.get_f32("Extinction").unwrap_or(base.extinction),
            inscattering: sec.get_f32("Inscattering").unwrap_or(base.inscattering),
            turbidity: sec.get_f32("Turbidity").unwrap_or(base.turbidity),
            greenstein_value: sec
                .get_f32("Greenstein_Value")
                .unwrap_or(base.greenstein_value),
            precipitation_intensity: kind.default_precipitation(),
            wetness: kind.default_wetness(),
        };
        out.push(preset);
    }
    out
}

/// Resolves the best-matching `TrackWeatherPreset` for a stage stem (e.g. `"Maps/127-Loch Ard/track-127_N"`
/// or `"Maps/track-10_O"`) and desired `WeatherPresetKind` + surface condition wetness (`0.0..=1.0`).
///
/// Checks sibling `TrackSettings<id>.ini`, `Maps/TrackSettings<id>.ini`, and `Maps/TrackSettings.ini`
/// per `HedgeHog3D.dll!0x10067930`.
///
/// Provenance: hedgehog3d_dll:0x10067930, hedgehog3d_dll:0x100526f0
#[must_use]
pub fn load_track_weather_preset(
    game_root: &std::path::Path,
    stage_stem: &str,
    desired_weather: WeatherPresetKind,
    condition_wetness: f32,
) -> TrackWeatherPreset {
    let norm = stage_stem.replace('\\', "/");
    let stem_name = norm.rsplit('/').next().unwrap_or(&norm);
    // Extract numeric track ID (e.g. `track-127_N` -> `"127"`, `track-10_O` -> `"10"`) and TOD suffix (`N`, `O`, `M`, `E`).
    let mut track_id: Option<String> = None;
    let mut tod_tag: Option<String> = None;
    let low_stem = stem_name.to_ascii_lowercase();
    if let Some(rest) = low_stem.strip_prefix("track-") {
        let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
        if !digits.is_empty() {
            track_id = Some(digits);
        }
        if let Some((_, after_us)) = rest.split_once('_')
            && let Some(ch) = after_us.chars().next()
        {
            tod_tag = Some(ch.to_ascii_lowercase().to_string());
        }
    }

    let mut candidate_files: Vec<std::path::PathBuf> = Vec::new();
    let track_id_padded = track_id
        .as_deref()
        .and_then(|s| s.parse::<u32>().ok())
        .map(|n| format!("{n:02}"));
    let stage_parent = std::path::Path::new(&norm)
        .parent()
        .and_then(|p| p.to_str())
        .filter(|s| !s.is_empty())
        .and_then(|d| crate::vfs::resolve_path_ci(game_root, d))
        .or_else(|| {
            crate::vfs::resolve_path_ci(game_root, &norm)
                .and_then(|p| p.parent().map(std::path::Path::to_path_buf))
        })
        .or_else(|| game_root.join(&norm).parent().map(std::path::Path::to_path_buf));
    if let Some(parent) = stage_parent.as_deref() {
        if let Some(ref id) = track_id {
            if let Some(p) = crate::vfs::resolve_path_ci(parent, &format!("TrackSettings{id}.ini")) {
                candidate_files.push(p);
            }
            if let Some(ref pad) = track_id_padded
                && pad != id
                && let Some(p) =
                    crate::vfs::resolve_path_ci(parent, &format!("TrackSettings{pad}.ini"))
            {
                candidate_files.push(p);
            }
        }
        if let Some(p) = crate::vfs::resolve_path_ci(parent, "TrackSettings.ini") {
            candidate_files.push(p);
        }
    }
    if let Some(ref id) = track_id {
        if let Some(p) =
            crate::vfs::resolve_path_ci(game_root, &format!("Maps/TrackSettings{id}.ini"))
        {
            candidate_files.push(p);
        }
        if let Some(ref pad) = track_id_padded
            && pad != id
            && let Some(p) =
                crate::vfs::resolve_path_ci(game_root, &format!("Maps/TrackSettings{pad}.ini"))
        {
            candidate_files.push(p);
        }
    }
    if let Some(p) = crate::vfs::resolve_path_ci(game_root, "Maps/TrackSettings.ini") {
        candidate_files.push(p);
    }

    let mut all_presets = Vec::new();
    for path in candidate_files {
        if path.is_file()
            && let Ok(bytes) = std::fs::read(&path)
        {
            let doc = IniDoc::parse_bytes(&bytes);
            let parsed = parse_track_settings_ini(&doc);
            if !parsed.is_empty() {
                all_presets = parsed;
                break;
            }
        }
    }

    // Restrict candidate pool strictly to this stage's sections whenever `track_id` matches at
    // least one section (preventing shared `Maps/TrackSettings.ini` weather matches from another
    // stage from outscoring this stage's own `SunDir` / lighting / ambient balance, `A1-O1-5`).
    let matches_track_id = |section_name: &str| -> bool {
        let Some(ref id) = track_id else {
            return false;
        };
        let low = section_name.to_ascii_lowercase();
        let matches_id_prefix = |prefix: &str| {
            low.strip_prefix(prefix)
                .is_some_and(|rest| !rest.starts_with(|c: char| c.is_ascii_digit()))
        };
        matches_id_prefix(id)
            || track_id_padded
                .as_deref()
                .is_some_and(matches_id_prefix)
    };
    let stage_only: Vec<TrackWeatherPreset> = if track_id.is_some() {
        all_presets
            .iter()
            .filter(|p| matches_track_id(&p.section_name))
            .cloned()
            .collect()
    } else {
        Vec::new()
    };
    let candidate_pool = if stage_only.is_empty() {
        all_presets
    } else {
        stage_only
    };

    let best = candidate_pool
        .into_iter()
        .max_by_key(|p| {
            let low = p.section_name.to_ascii_lowercase();
            let mut score = 0i32;
            if p.kind == desired_weather {
                score += 100;
            } else if (p.kind.is_rain() && desired_weather.is_rain())
                || (p.kind.is_snow() && desired_weather.is_snow())
                || (matches!(p.kind, WeatherPresetKind::LightFog | WeatherPresetKind::HeavyFog)
                    && matches!(
                        desired_weather,
                        WeatherPresetKind::LightFog | WeatherPresetKind::HeavyFog
                    ))
            {
                score += 75;
            }
            if matches_track_id(&p.section_name) {
                score += 30;
            }
            if let Some(ref tod) = tod_tag {
                // Match `tod` at token boundaries (`<digits><tod>_` or `_<tod>_`, e.g. `72m_` / `04o_m_`)
                // while rejecting false hits like `10o_n_*` matching `o_` or `m_`.
                let after_digits = low.trim_start_matches(|c: char| c.is_ascii_digit());
                let direct_tod = after_digits
                    .strip_prefix(tod.as_str())
                    .is_some_and(|r| r.starts_with('_'));
                let sep_tod = low.contains(&format!("_{tod}_"));
                if direct_tod || sep_tod {
                    score += 15;
                }
            }
            score
        });

    let mut preset = match best {
        Some(p) if p.kind == desired_weather
            || (p.kind.is_rain() && desired_weather.is_rain())
            || (p.kind.is_snow() && desired_weather.is_snow())
            || (matches!(p.kind, WeatherPresetKind::LightFog | WeatherPresetKind::HeavyFog)
                && matches!(
                    desired_weather,
                    WeatherPresetKind::LightFog | WeatherPresetKind::HeavyFog
                )) =>
        {
            p
        }
        Some(mut p) => {
            // Preserve the stage's authentic sun direction and ambient balance, but apply the
            // requested weather preset's fog, sky saturation, specular sheen, and precipitation.
            let target = TrackWeatherPreset::default_for(desired_weather, condition_wetness);
            p.kind = desired_weather;
            p.use_fog = target.use_fog;
            p.fog_rgb = target.fog_rgb;
            p.fog_start = target.fog_start;
            p.fog_end = target.fog_end;
            p.superbowl_fog_start = target.superbowl_fog_start;
            p.superbowl_fog_end = target.superbowl_fog_end;
            p.cloud_name = target.cloud_name;
            p.car_shadow_alpha = target.car_shadow_alpha;
            p.skybox_saturation = target.skybox_saturation;
            p.specular_alpha = p.specular_alpha.max(target.specular_alpha);
            p.terrain_reflectance = p.terrain_reflectance.max(target.terrain_reflectance);
            p.precipitation_intensity = target.precipitation_intensity;
            p
        }
        None => TrackWeatherPreset::default_for(desired_weather, condition_wetness),
    };

    preset.kind = desired_weather;
    preset.precipitation_intensity = desired_weather.default_precipitation();
    let eff_cond_wet = match desired_weather {
        WeatherPresetKind::Clear | WeatherPresetKind::PartlyCloudy => condition_wetness.min(0.30),
        _ => condition_wetness,
    };
    preset.wetness = desired_weather
        .default_wetness()
        .max(eff_cond_wet)
        .clamp(0.0, 1.0);
    preset
}

pub(crate) fn normalize_rel_path(raw: &str) -> String {
    raw.trim()
        .replace('\\', "/")
        .trim_start_matches("./")
        .trim_start_matches('/')
        .to_ascii_lowercase()
}

fn strip_quotes(s: &str) -> &str {
    let t = s.trim();
    if t.len() >= 2 && t.starts_with('"') && t.ends_with('"') {
        &t[1..t.len() - 1]
    } else {
        t
    }
}

fn strip_inline_comment(s: &str) -> &str {
    // Pass 1: standard backslash-aware scan preserving `encode_ini_quoted` strings containing
    // escaped quotes (`\"`), backslashes (`\\`), and embedded semicolons (`;`).
    let mut in_quotes = false;
    let mut escaped = false;
    for (idx, ch) in s.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        match ch {
            '\\' if in_quotes => escaped = true,
            '"' => in_quotes = !in_quotes,
            ';' if !in_quotes => return &s[..idx],
            _ => {}
        }
    }
    if !in_quotes {
        return s;
    }
    // Pass 2 fallback: when backslash escaping left a quote unclosed, re-scan without backslash
    // escaping so legacy Windows quoted directory paths ending in `\"` followed by `; comment`
    // (e.g. `"Cars\xsara\Textures\" ; comment`) close cleanly and strip the inline comment.
    let mut legacy_in_quotes = false;
    for (idx, ch) in s.char_indices() {
        match ch {
            '"' => legacy_in_quotes = !legacy_in_quotes,
            ';' if !legacy_in_quotes => return &s[..idx],
            _ => {}
        }
    }
    s
}

/// Default NGP 7.5 shift-light step (`NGP.dll!0x100f1682`: `gearChangeIndicatorDeltaRPM=200`).
pub const DEFAULT_NGP_SHIFT_DELTA_RPM: f32 = 200.0;

/// Parses `[NGP] gearChangeIndicatorDeltaRPM` from a parsed `RichardBurnsRally.ini` document
/// (`NGP.dll!0x100f0820` `0x100f15f4..0x100f169a`, `0x1007aea0`).
///
/// Matches NGP's C `atoi` helper (`0x100735f0`, default `200` when absent): negative parsed values
/// fall back to [`DEFAULT_NGP_SHIFT_DELTA_RPM`] (`200.0`); non-numeric present values parse as `0`
/// via `atoi`; positive values are unclamped (`0` collapses the 7-stage indicator to binary off/red).
///
/// Provenance: ngp_dll:0x100f0820, ngp_dll:0x1007aea0
#[must_use]
pub fn parse_ngp_shift_delta_rpm(doc: &IniDoc) -> f32 {
    let Some(raw) = doc.get_unquoted("NGP", "gearChangeIndicatorDeltaRPM") else {
        return DEFAULT_NGP_SHIFT_DELTA_RPM;
    };
    let val = parse_c_atoi(raw);
    if val < 0 {
        DEFAULT_NGP_SHIFT_DELTA_RPM
    } else {
        val as f32
    }
}

/// Loads `[NGP] gearChangeIndicatorDeltaRPM` from `<game_root>/RichardBurnsRally.ini` if present
/// (`NGP.dll!0x100f1682..0x100f169a`), otherwise returns [`DEFAULT_NGP_SHIFT_DELTA_RPM`] (`200.0`).
#[must_use]
pub fn load_ngp_shift_delta_rpm(game_root: &Path) -> f32 {
    let Some(path) = crate::vfs::resolve_path_ci(game_root, "RichardBurnsRally.ini") else {
        return DEFAULT_NGP_SHIFT_DELTA_RPM;
    };
    let Ok(bytes) = fs::read(&path) else {
        return DEFAULT_NGP_SHIFT_DELTA_RPM;
    };
    let doc = IniDoc::parse_bytes(&bytes);
    parse_ngp_shift_delta_rpm(&doc)
}

/// Exact C `sscanf(raw, "%d", &out)` decimal integer parse (`HedgeHog3D.dll!0x10092c70`):
/// trims leading ASCII whitespace, reads optional `+`/`-` and one or more ASCII digits,
/// returning `None` when no leading integer exists (so callers keep their retail default).
fn parse_c_sscanf_i32(raw: &str) -> Option<i32> {
    let s = raw.trim_start();
    let mut chars = s.chars().peekable();
    let sign = match chars.peek().copied() {
        Some('-') => {
            chars.next();
            -1i64
        }
        Some('+') => {
            chars.next();
            1i64
        }
        _ => 1i64,
    };
    let mut acc: i64 = 0;
    let mut any_digit = false;
    for ch in chars {
        if let Some(d) = ch.to_digit(10) {
            any_digit = true;
            acc = acc.saturating_mul(10).saturating_add(i64::from(d));
        } else {
            break;
        }
    }
    if !any_digit {
        return None;
    }
    Some((sign.saturating_mul(acc)).clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32)
}

/// Exact C `atoi` leading-integer parser (`NGP.dll!0x100735f0` / `0x100e7457`, `A1-O1-11`):
/// skips leading whitespace, consumes an optional `+`/`-` sign and consecutive ASCII digits,
/// stops at the first non-digit suffix, and returns `0` when empty or non-numeric.
fn parse_c_atoi(raw: &str) -> i32 {
    parse_c_sscanf_i32(raw).unwrap_or(0)
}

/// Parses `[NGP] headGasketDurability` from `RichardBurnsRally.ini` (`NGP.dll!0x100735f0` `atoi`
/// -> `0x100e7457` `cmp edi, 1; jle`, `0x100e73a0`; `ReadMe.NGP.txt:126,718`).
///
/// Matches C `atoi` leading-integer truncation: values `<= 1` or unparseable return `1.0`
/// (unpatched retail behavior), and positive values `>= 2` are returned unclamped.
#[must_use]
pub fn parse_ngp_head_gasket_durability(doc: &IniDoc) -> f32 {
    let Some(raw) = doc.get_unquoted("NGP", "headGasketDurability") else {
        return 1.0;
    };
    let val = parse_c_atoi(raw);
    if val <= 1 { 1.0 } else { val as f32 }
}

/// Default NGP 7.5 tyre skid sound threshold when `[NGP]` keys are omitted from
/// `RichardBurnsRally.ini` (`NGP.dll!0x100f1510..0x100f15ee`: `100` -> `100 / 100.0 = 1.0`,
/// unconditionally overwriting `.data` `1.25` placeholders at init).
pub const DEFAULT_NGP_SKID_SOUND_THRESHOLD: f32 = 1.0;

/// Parses `[NGP] tarmacSkidSoundThreshold` and `[NGP] skidSoundThreshold` from
/// `RichardBurnsRally.ini` (`NGP.dll!0x100f1510..0x100f15ee` patching `RBR!0x004d619b` &
/// `0x004d62a6`).
///
/// Each integer percentage is parsed via C `atoi` semantics (`NGP.dll!0x100735f0`: default `100`
/// when key absent, `0` when present empty/non-numeric), clamped to `[10, 200]`, and divided by
/// `100.0` (so absent -> `1.0`, `"80%"` -> `0.80`, `""`/`"abc"`/`"1e2"` -> `0.10`).
///
/// Provenance: ngp_dll:0x100f1510, ngp_dll:0x100735f0, rbr_sse_non4gb:0x004d5fd0
#[must_use]
pub fn parse_ngp_skid_sound_thresholds(doc: &IniDoc) -> (f32, f32) {
    let parse_one = |key: &str| -> f32 {
        let Some(raw) = doc.get_unquoted("NGP", key) else {
            return DEFAULT_NGP_SKID_SOUND_THRESHOLD;
        };
        parse_c_atoi(raw).clamp(10, 200) as f32 / 100.0
    };
    (
        parse_one("tarmacSkidSoundThreshold"),
        parse_one("skidSoundThreshold"),
    )
}

/// Loads `(tarmac_threshold, loose_threshold)` from `<game_root>/RichardBurnsRally.ini`
/// (`NGP.dll!0x100f1510..0x100f15ee`), defaulting to `(1.0, 1.0)` when absent.
#[must_use]
pub fn load_ngp_skid_sound_thresholds(game_root: &Path) -> (f32, f32) {
    let Some(path) = crate::vfs::resolve_path_ci(game_root, "RichardBurnsRally.ini") else {
        return (
            DEFAULT_NGP_SKID_SOUND_THRESHOLD,
            DEFAULT_NGP_SKID_SOUND_THRESHOLD,
        );
    };
    let Ok(bytes) = fs::read(&path) else {
        return (
            DEFAULT_NGP_SKID_SOUND_THRESHOLD,
            DEFAULT_NGP_SKID_SOUND_THRESHOLD,
        );
    };
    let doc = IniDoc::parse_bytes(&bytes);
    parse_ngp_skid_sound_thresholds(&doc)
}

/// Active NGP 7.5 rev 779 `[NGP]` & `[Settings]` INI preferences parsed from `RichardBurnsRally.ini`
/// (`NGP.dll!0x100646b0`, `0x10073ab0..0x10074f00`, `0x1007a500..0x1007b040`, `0x100824f0`,
/// `0x1008ddc0`, `0x100f1e90`, `0x1010eac0`).
#[derive(Debug, Clone, PartialEq)]
pub struct NgpIniSettings {
    /// `[NGP] ForceFeedbackSensitivityTarmac` (default `100.0`).
    pub ffb_sensitivity_tarmac: f32,
    /// `[NGP] ForceFeedbackSensitivityGravel` (default `100.0`).
    pub ffb_sensitivity_gravel: f32,
    /// `[NGP] ForceFeedbackSensitivitySnow` (default `100.0`).
    pub ffb_sensitivity_snow: f32,
    /// Optional per-car-slot `[NGP] ForceFeedbackSensitivity{Tarmac,Gravel,Snow}_Car0..7` (`0.0` = inherit global).
    pub ffb_sensitivity_tarmac_car: [f32; 8],
    pub ffb_sensitivity_gravel_car: [f32; 8],
    pub ffb_sensitivity_snow_car: [f32; 8],
    /// `[NGP] ffbDeadZone` (default `0.0`).
    pub ffb_deadzone: f32,
    /// `[NGP] ffbDeadZoneThreshold` (default `0.0`).
    pub ffb_deadzone_threshold: f32,
    /// `[NGP] ffbRate` clamped to `[0, 1000]` Hz (`0` = default driver rate; default `1000` in NGP).
    pub ffb_rate_hz: u32,
    /// `[NGP] inputRate` clamped to `[0, 1000]` Hz (default `1000`).
    pub input_rate_hz: u32,
    /// `[Settings] ConstantForceMultiplier` positive sign (`> 0` -> inverted FFB; shipped `-60` -> `Some(false)`; `None` if absent).
    pub constant_force_invert: Option<bool>,
    /// `[NGP] fixAspectRatio` (default `true`, gates `highQualityCubicEnvironmentMaps` in `0x100f1e90`).
    pub fix_aspect_ratio: bool,
    /// `[NGP] highQualityCubicEnvironmentMaps` (default `true`, effective `fix_aspect_ratio && this`).
    pub high_quality_cubic_env_maps: bool,
    /// `[NGP] fixVSync` (default `true`, `0x1010eac0`).
    pub fix_vsync: bool,
    /// `[NGP] vSyncActive` (`NGP.dll!0x10082520`, default `true` when `fixVSync=1`;
    /// falls back to vanilla `[Settings] WaitRetrace` default `false` ONLY when `fixVSync=0`).
    pub vsync_active: bool,
    /// `[NGP] XXX` (`NGP.dll!0x1009a0f0`, default `false`): when non-zero, disables automatic
    /// `<stage.col>x` override loading before `RBR!0x004ffc60`.
    pub ngp_disable_colx: bool,
    /// `[NGP] centerMenu` (`NGP.dll!0x10073190`, `0x1009c29f`, default `true` per `ReadMe.NGP.txt`):
    /// centers frontend menus in a 4:3 frame on widescreen displays.
    pub center_menu: bool,
    /// `[NGP] telemetryRecording` (`ReadMe.NGP.txt:655-659`, default `false`).
    pub telemetry_recording: bool,
    /// `[NGP] telemetryTics` (`NGP.dll!0x1006e020`, `ReadMe.NGP.txt:661-665`, default `5` -> `300/5 = 60 Hz`).
    pub telemetry_tics: u32,
    /// `[NGP] udpTelemetry` (`NGP.dll!0x1007bc50`, `ReadMe.NGP.txt:667-671`, default `false`).
    pub udp_telemetry: bool,
    /// `[NGP] udpTelemetryEndpoints` (`NGP.dll!0x1007bfa0`, `ReadMe.NGP.txt:673-676`,
    /// comma-separated `host:port` list; `None` when omitted -> default `127.0.0.1:6776`).
    pub udp_telemetry_endpoints: Option<Vec<(String, u16)>>,
}

impl Default for NgpIniSettings {
    fn default() -> Self {
        Self {
            ffb_sensitivity_tarmac: 100.0,
            ffb_sensitivity_gravel: 100.0,
            ffb_sensitivity_snow: 100.0,
            ffb_sensitivity_tarmac_car: [0.0; 8],
            ffb_sensitivity_gravel_car: [0.0; 8],
            ffb_sensitivity_snow_car: [0.0; 8],
            ffb_deadzone: 0.0,
            ffb_deadzone_threshold: 0.0,
            ffb_rate_hz: 1000,
            input_rate_hz: 1000,
            constant_force_invert: None,
            fix_aspect_ratio: true,
            high_quality_cubic_env_maps: true,
            fix_vsync: true,
            vsync_active: true,
            ngp_disable_colx: false,
            center_menu: true,
            telemetry_recording: false,
            telemetry_tics: 5,
            udp_telemetry: false,
            udp_telemetry_endpoints: None,
        }
    }
}

impl NgpIniSettings {
    /// Effective `highQualityCubicEnvironmentMaps` flag (`NGP!0x100f1e90`: gated by `fixAspectRatio`).
    #[must_use]
    pub const fn effective_high_quality_env_cubemap(&self) -> bool {
        self.fix_aspect_ratio && self.high_quality_cubic_env_maps
    }

    /// Effective VSync preference (`NGP!0x1010eac0` -> `0x100824f0`).
    #[must_use]
    pub const fn effective_vsync(&self) -> bool {
        self.vsync_active
    }
}

/// Parses active NGP 7.5 `[NGP]` & `[Settings]` preferences from `RichardBurnsRally.ini`.
///
/// Provenance: ngp_dll:0x10073ab0, ngp_dll:0x10073c40, ngp_dll:0x10073f50, ngp_dll:0x10074260,
/// ngp_dll:0x100746e0, ngp_dll:0x10074dd0, ngp_dll:0x1007a500, ngp_dll:0x100f1e90, ngp_dll:0x1010eac0
#[must_use]
pub fn parse_ngp_ini_settings(doc: &IniDoc) -> NgpIniSettings {
    let mut s = NgpIniSettings::default();
    // `NGP.dll!0x1006dd10..0x1006df38` (`A1-O1-6`): case-insensitive `"true"`/`"false"`,
    // otherwise `atoi(s) == 1` (`0x1006df30 cmp eax, 0x1; sete bl`).
    let parse_ngp_bool_def = |sec: &str, key: &str, def: bool| -> bool {
        let Some(raw) = doc.get_unquoted(sec, key) else {
            return def;
        };
        let t = raw.trim();
        if t.eq_ignore_ascii_case("true") {
            true
        } else if t.eq_ignore_ascii_case("false") {
            false
        } else {
            parse_c_atoi(t) == 1
        }
    };
    let parse_vanilla_bool_def = |sec: &str, key: &str, def: bool| -> bool {
        let Some(raw) = doc.get_unquoted(sec, key) else {
            return def;
        };
        let t = raw.trim();
        if t.eq_ignore_ascii_case("true") {
            true
        } else if t.eq_ignore_ascii_case("false") {
            false
        } else {
            parse_c_atoi(t) != 0
        }
    };
    let parse_f32_opt = |sec: &str, key: &str| -> Option<f32> {
        doc.get_unquoted(sec, key)
            .and_then(|raw| raw.trim().parse::<f32>().ok())
            .filter(|v| v.is_finite())
    };

    // Exact `NGP.dll!0x100414cd..0x100415dd`, `0x10064727..0x1006485a`, `0x100c551b..0x100c5543`
    // (`A1-O4-13`): `ForceFeedbackSensitivity*`, `ffbDeadZone`, `ffbDeadZoneThreshold`, and
    // `telemetryTics` (`> 0`) are stored without synthetic upper caps; only `ffbRate` / `inputRate`
    // enforce `NGP.dll!0x1008de14` / `0x1008e3d5` `[0, 1000]`.
    if let Some(v) = parse_f32_opt("NGP", "ForceFeedbackSensitivityTarmac") {
        s.ffb_sensitivity_tarmac = v.max(0.0);
    }
    if let Some(v) = parse_f32_opt("NGP", "ForceFeedbackSensitivityGravel") {
        s.ffb_sensitivity_gravel = v.max(0.0);
    }
    if let Some(v) = parse_f32_opt("NGP", "ForceFeedbackSensitivitySnow") {
        s.ffb_sensitivity_snow = v.max(0.0);
    }
    for slot in 0..8usize {
        if let Some(v) = parse_f32_opt("NGP", &format!("ForceFeedbackSensitivityTarmac_Car{slot}")) {
            s.ffb_sensitivity_tarmac_car[slot] = v.max(0.0);
        }
        if let Some(v) = parse_f32_opt("NGP", &format!("ForceFeedbackSensitivityGravel_Car{slot}")) {
            s.ffb_sensitivity_gravel_car[slot] = v.max(0.0);
        }
        if let Some(v) = parse_f32_opt("NGP", &format!("ForceFeedbackSensitivitySnow_Car{slot}")) {
            s.ffb_sensitivity_snow_car[slot] = v.max(0.0);
        }
    }
    if let Some(v) = parse_f32_opt("NGP", "ffbDeadZone") {
        s.ffb_deadzone = v;
    }
    if let Some(v) = parse_f32_opt("NGP", "ffbDeadZoneThreshold") {
        s.ffb_deadzone_threshold = v;
    }
    if let Some(raw) = doc.get_unquoted("NGP", "ffbRate") {
        s.ffb_rate_hz = parse_c_atoi(raw).clamp(0, 1000) as u32;
    }
    if let Some(raw) = doc.get_unquoted("NGP", "inputRate") {
        s.input_rate_hz = parse_c_atoi(raw).clamp(0, 1000) as u32;
    }
    if let Some(v) = parse_f32_opt("Settings", "ConstantForceMultiplier") {
        // Retail `ConstantForceMultiplier = -60` is the standard negative sign; positive flips FFB.
        s.constant_force_invert = Some(v > 0.0);
    }

    s.fix_aspect_ratio = parse_ngp_bool_def("NGP", "fixAspectRatio", true);
    s.high_quality_cubic_env_maps =
        parse_ngp_bool_def("NGP", "highQualityCubicEnvironmentMaps", true);
    s.fix_vsync = parse_ngp_bool_def("NGP", "fixVSync", true);
    // Vanilla `RBR!0x0044cccc` defaults `[Settings] WaitRetrace` to `0` (`false`);
    // `NGP.dll!0x10082520..0x100825be` reads `[NGP] vSyncActive` with hardcoded default `1` (`true`)
    // and never falls back to `[Settings] WaitRetrace` when `fixVSync = 1`.
    let wait_retrace = parse_vanilla_bool_def("Settings", "WaitRetrace", false);
    s.vsync_active = if s.fix_vsync {
        parse_ngp_bool_def("NGP", "vSyncActive", true)
    } else {
        wait_retrace
    };
    s.ngp_disable_colx = parse_ngp_bool_def("NGP", "XXX", false);
    s.center_menu = parse_ngp_bool_def("NGP", "centerMenu", true);
    s.telemetry_recording = parse_ngp_bool_def("NGP", "telemetryRecording", false);
    if let Some(raw) = doc.get_unquoted("NGP", "telemetryTics") {
        let tics = parse_c_atoi(raw);
        if tics > 0 {
            s.telemetry_tics = tics as u32;
        }
    }
    s.udp_telemetry = parse_ngp_bool_def("NGP", "udpTelemetry", false);
    if let Some(raw) = doc.get_unquoted("NGP", "udpTelemetryEndpoints") {
        let mut endpoints = Vec::new();
        for tok in raw.split(',') {
            let t = tok.trim();
            if t.is_empty() {
                continue;
            }
            if let Some((host, port_str)) = t.rsplit_once(':') {
                let host = host.trim().trim_matches(|c| c == '[' || c == ']');
                if !host.is_empty()
                    && let Ok(port) = port_str.trim().parse::<u16>()
                    && port > 0
                {
                    endpoints.push((host.to_string(), port));
                }
            }
        }
        if !endpoints.is_empty() {
            s.udp_telemetry_endpoints = Some(endpoints);
        }
    }
    s
}

/// Loads [`NgpIniSettings`] from `<game_root>/RichardBurnsRally.ini`, returning authentic defaults
/// when the file is absent.
#[must_use]
pub fn load_ngp_ini_settings(game_root: &Path) -> NgpIniSettings {
    let Some(path) = crate::vfs::resolve_path_ci(game_root, "RichardBurnsRally.ini") else {
        return NgpIniSettings::default();
    };
    let Ok(bytes) = fs::read(&path) else {
        return NgpIniSettings::default();
    };
    let doc = IniDoc::parse_bytes(&bytes);
    parse_ngp_ini_settings(&doc)
}

/// Loads `[NGP] headGasketDurability` from `<game_root>/RichardBurnsRally.ini` (`>= 1.0`).
#[must_use]
pub fn load_ngp_head_gasket_durability(game_root: &Path) -> f32 {
    let Some(path) = crate::vfs::resolve_path_ci(game_root, "RichardBurnsRally.ini") else {
        return 1.0;
    };
    let Ok(bytes) = fs::read(&path) else {
        return 1.0;
    };
    let doc = IniDoc::parse_bytes(&bytes);
    parse_ngp_head_gasket_durability(&doc)
}

/// Exact 21-entry wide-open stage ID table at `RBR!0x0072c8c0` (`RBR!0x00466f50`), setting
/// `SGraphicsSettings+0x12` so `HedgeHog3D.dll` expands interactive-object cull distance to `1000 m`.
///
/// Provenance: rbr_sse_non4gb:0x00466f50, rbr_sse_non4gb:0x00466f10
pub const EXTENDED_DRAW_DISTANCE_MAPS: [u32; 21] = [
    4, 68, 69, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89,
];

/// Returns `true` when `map_id` enables extended interactive-object draw distance (`1000 m`,
/// `RBR!0x00466f50`).
#[must_use]
pub fn is_extended_draw_distance_map(map_id: u32) -> bool {
    EXTENDED_DRAW_DISTANCE_MAPS.contains(&map_id)
}

/// Retail `HedgeHog3D.dll` `RenderQuality` preset (`HH3D!0x101d8724..0x101d8748`).
///
/// Provenance: hedgehog3d_dll:0x100755a0, hedgehog3d_dll:0x10075ca0, hedgehog3d_dll:0x100763c0, hedgehog3d_dll:0x10076c00, hedgehog3d_dll:0x100771f0
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RenderQualityPreset {
    Low,
    Medium,
    #[default]
    High,
    Custom,
    Develop,
}

/// Resolved `HedgeHog3D.dll` LOD cutoff distances (in meters) for a [`RenderQualityPreset`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderQualityLodCutoffs {
    /// Interactive objects cull distance (`HH3D!0x101d87a4`, consumed by `0x1002a790`).
    pub interactive_obj_m: f32,
    /// Primary `ObjectBlocks` cull distance (`HH3D!0x101d87a8`, consumed by `0x1002cea0`).
    pub objblock_primary_m: f32,
    /// Detail `ObjectBlocks` cull distance (`HH3D!0x101d87ac`, consumed by `0x1002d3a0`).
    pub objblock_detail_m: f32,
    /// Terrain `GeomBlocks` high-LOD cutoff (`HH3D!0x101d87b0`, consumed by `0x10027590`).
    pub geom_high_lod_m: f32,
    /// When `true` (`RenderQuality == "low"`), skips all detail `ObjectBlocks` (`HH3D!0x101ddf90`).
    pub skip_detail_objblocks: bool,
}

impl RenderQualityPreset {
    #[must_use]
    pub fn from_ini_str(raw: &str) -> Self {
        match raw.trim().to_ascii_lowercase().as_str() {
            "low" => Self::Low,
            "medium" => Self::Medium,
            "custom" => Self::Custom,
            "develop" => Self::Develop,
            _ => Self::High,
        }
    }

    #[must_use]
    pub const fn ini_value(self) -> &'static str {
        match self {
            Self::Low => "low",
            Self::Medium => "medium",
            Self::High => "high",
            Self::Custom => "custom",
            Self::Develop => "develop",
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Low => "LOW",
            Self::Medium => "MEDIUM",
            Self::High => "HIGH",
            Self::Custom => "CUSTOM",
            Self::Develop => "DEVELOP",
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Low => Self::Medium,
            Self::Medium => Self::High,
            Self::High => Self::Custom,
            Self::Custom => Self::Develop,
            Self::Develop => Self::Low,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Low => Self::Develop,
            Self::Medium => Self::Low,
            Self::High => Self::Medium,
            Self::Custom => Self::High,
            Self::Develop => Self::Custom,
        }
    }

    /// Returns exact retail `HedgeHog3D.dll` LOD cutoff distances (`HH3D!0x100755a0..0x100771f0`).
    #[must_use]
    pub const fn lod_cutoffs(self, extended_map: bool, high_detail_flag: bool) -> RenderQualityLodCutoffs {
        match self {
            Self::High => RenderQualityLodCutoffs {
                interactive_obj_m: if extended_map {
                    1000.0
                } else if high_detail_flag {
                    400.0
                } else {
                    250.0
                },
                objblock_primary_m: 1500.0,
                objblock_detail_m: 1500.0,
                geom_high_lod_m: 600.0,
                skip_detail_objblocks: false,
            },
            Self::Medium => RenderQualityLodCutoffs {
                interactive_obj_m: 100.0,
                objblock_primary_m: 300.0,
                objblock_detail_m: 1000.0,
                geom_high_lod_m: 300.0,
                skip_detail_objblocks: false,
            },
            Self::Low => RenderQualityLodCutoffs {
                interactive_obj_m: if extended_map {
                    1000.0
                } else if high_detail_flag {
                    200.0
                } else {
                    60.0
                },
                objblock_primary_m: 0.0,
                objblock_detail_m: 300.0,
                geom_high_lod_m: 200.0,
                skip_detail_objblocks: true,
            },
            Self::Custom => RenderQualityLodCutoffs {
                interactive_obj_m: 150.0,
                objblock_primary_m: 300.0,
                objblock_detail_m: 1000.0,
                geom_high_lod_m: 500.0,
                skip_detail_objblocks: false,
            },
            Self::Develop => RenderQualityLodCutoffs {
                interactive_obj_m: 150.0,
                objblock_primary_m: 300.0,
                objblock_detail_m: 300.0,
                geom_high_lod_m: 300.0,
                skip_detail_objblocks: false,
            },
        }
    }
}

/// Retail `[Settings] ParticleQuality` tier (`RBR!0x0044fa80`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ParticleQualityPreset {
    #[default]
    High,
    Medium,
    Low,
    Off,
}

impl ParticleQualityPreset {
    #[must_use]
    pub fn from_ini_str(raw: &str) -> Self {
        match raw.trim().to_ascii_lowercase().as_str() {
            "off" => Self::Off,
            "low" => Self::Low,
            "medium" => Self::Medium,
            _ => Self::High,
        }
    }

    #[must_use]
    pub const fn ini_value(self) -> &'static str {
        match self {
            Self::High => "high",
            Self::Medium => "medium",
            Self::Low => "low",
            Self::Off => "off",
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::High => "HIGH",
            Self::Medium => "MEDIUM",
            Self::Low => "LOW",
            Self::Off => "OFF",
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::High => Self::Medium,
            Self::Medium => Self::Low,
            Self::Low => Self::Off,
            Self::Off => Self::High,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::High => Self::Off,
            Self::Medium => Self::High,
            Self::Low => Self::Medium,
            Self::Off => Self::Low,
        }
    }

    #[must_use]
    pub const fn particles_enabled(self) -> bool {
        !matches!(self, Self::Off)
    }

    #[must_use]
    pub const fn density_scale(self) -> f32 {
        match self {
            Self::High => 1.0,
            Self::Medium => 0.65,
            Self::Low => 0.35,
            Self::Off => 0.0,
        }
    }
}

/// Complete retail vanilla `RichardBurnsRally.ini` `[Settings]` configuration covering the 3 boot
/// flags read in `WinMain` (`RBR!0x00473490`) and all 20 actively wired keys in
/// `CPC_Application::vfn_01` (`RBR!0x0044c890`).
///
/// The 8 dead-store keys read and immediately discarded by retail (`PlayerName`, `RenderParticles`,
/// `InCarPeople`, `InteractiveObjects`, `RenderCar`, `Sound`, `RenderFences`, `RenderCarFX`) are
/// intentionally omitted so they cannot act as non-retail toggles.
///
/// Provenance: rbr_sse_non4gb:0x00411670, rbr_sse_non4gb:0x0044c890, rbr_sse_non4gb:0x0044fa30, rbr_sse_non4gb:0x0044fa80, rbr_sse_non4gb:0x00473490
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RbrIniSettings {
    // 3 WinMain boot flags (`RBR!0x00473490`)
    pub run_diagnose: bool,
    pub run_startup: bool,
    pub run_intro: bool,
    // 20 wired `CPC_Application::vfn_01` `[Settings]` keys (`RBR!0x0044c890`)
    pub fullscreen: bool,
    pub software_vp: bool,
    pub reference_rasterizer: bool,
    pub wait_retrace: bool,
    pub x_res: u32,
    pub y_res: u32,
    pub depth: u32,
    pub min_depth_bits: u32,
    pub min_stencil_bits: u32,
    pub use_scattering: bool,
    pub use_eax: bool,
    pub use_software_audio: bool,
    pub show_fps: bool,
    pub use_track_ir: bool,
    /// `[Settings] EnableFilters` (`[0x007ea688]`, default `false`): gates `CPC_ImageFilter` (`filter.rbz`).
    pub enable_filters: bool,
    pub load_frontend_cars: bool,
    pub render_quality: RenderQualityPreset,
    pub render_car_shadow: bool,
    pub use_cubic_env_maps: bool,
    pub particle_quality: ParticleQualityPreset,
}

impl Default for RbrIniSettings {
    fn default() -> Self {
        Self {
            run_diagnose: false,
            run_startup: true,
            run_intro: true,
            fullscreen: false,
            software_vp: false,
            reference_rasterizer: false,
            wait_retrace: false,
            x_res: 1024,
            y_res: 768,
            depth: 32,
            min_depth_bits: 24,
            min_stencil_bits: 8,
            use_scattering: false,
            use_eax: false,
            use_software_audio: false,
            show_fps: false,
            use_track_ir: false,
            enable_filters: false,
            load_frontend_cars: true,
            render_quality: RenderQualityPreset::High,
            render_car_shadow: true,
            use_cubic_env_maps: true,
            particle_quality: ParticleQualityPreset::High,
        }
    }
}

/// Retail `CIniFile::GetBool` (`RBR!0x00411670`): strictly accepts case-insensitive `"true"` or
/// `"false"`; any other token (including `"1"`/`"0"`) returns `default`.
///
/// Provenance: rbr_sse_non4gb:0x00411670
#[must_use]
fn parse_rbr_strict_bool(doc: &IniDoc, section: &str, key: &str, default: bool) -> bool {
    let Some(raw) = doc.get_unquoted(section, key) else {
        return default;
    };
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("true") {
        true
    } else if trimmed.eq_ignore_ascii_case("false") {
        false
    } else {
        default
    }
}

/// Parses vanilla `[Settings]` from `RichardBurnsRally.ini` with exact `RBR!0x00411670`,
/// `0x0044c890`, `0x0044fa30`, `0x0044fa80`, and `0x00473490` semantics.
///
/// Provenance: rbr_sse_non4gb:0x0044c890, rbr_sse_non4gb:0x00473490
#[must_use]
pub fn parse_rbr_ini_settings(doc: &IniDoc) -> RbrIniSettings {
    let def = RbrIniSettings::default();
    let parse_int = |key: &str, d: u32| -> u32 {
        doc.get_unquoted("Settings", key)
            .map(parse_c_atoi)
            .filter(|&v| v > 0)
            .map_or(d, |v| v as u32)
    };
    let render_quality = doc
        .get_unquoted("Settings", "RenderQuality")
        .map(RenderQualityPreset::from_ini_str)
        .unwrap_or(def.render_quality);
    let particle_quality = doc
        .get_unquoted("Settings", "ParticleQuality")
        .map(ParticleQualityPreset::from_ini_str)
        .unwrap_or(def.particle_quality);
    let mut use_cubic_env_maps =
        parse_rbr_strict_bool(doc, "Settings", "UseCubicEnvironmentMaps", def.use_cubic_env_maps);
    // Exact `RBR!0x0044fa30`: `RenderQuality == "low"` forcibly disables cubic environment maps!
    if render_quality == RenderQualityPreset::Low {
        use_cubic_env_maps = false;
    }
    RbrIniSettings {
        run_diagnose: parse_rbr_strict_bool(doc, "Settings", "RunDiagnose", def.run_diagnose),
        run_startup: parse_rbr_strict_bool(doc, "Settings", "RunStartup", def.run_startup),
        run_intro: parse_rbr_strict_bool(doc, "Settings", "RunIntro", def.run_intro),
        fullscreen: parse_rbr_strict_bool(doc, "Settings", "Fullscreen", def.fullscreen),
        software_vp: parse_rbr_strict_bool(doc, "Settings", "SoftwareVP", def.software_vp),
        reference_rasterizer: parse_rbr_strict_bool(
            doc,
            "Settings",
            "ReferenceRasterizer",
            def.reference_rasterizer,
        ),
        wait_retrace: parse_rbr_strict_bool(doc, "Settings", "WaitRetrace", def.wait_retrace),
        x_res: parse_int("XRes", def.x_res),
        y_res: parse_int("YRes", def.y_res),
        depth: parse_int("Depth", def.depth),
        min_depth_bits: parse_int("MinDepthBits", def.min_depth_bits),
        min_stencil_bits: parse_int("MinStencilBits", def.min_stencil_bits),
        use_scattering: parse_rbr_strict_bool(doc, "Settings", "UseScattering", def.use_scattering),
        use_eax: parse_rbr_strict_bool(doc, "Settings", "UseEAX", def.use_eax),
        use_software_audio: parse_rbr_strict_bool(
            doc,
            "Settings",
            "UseSoftwareAudio",
            def.use_software_audio,
        ),
        show_fps: parse_rbr_strict_bool(doc, "Settings", "ShowFPS", def.show_fps),
        use_track_ir: parse_rbr_strict_bool(doc, "Settings", "UseTrackIR", def.use_track_ir),
        enable_filters: parse_rbr_strict_bool(
            doc,
            "Settings",
            "EnableFilters",
            def.enable_filters,
        ),
        load_frontend_cars: parse_rbr_strict_bool(
            doc,
            "Settings",
            "LoadFrontEndCars",
            def.load_frontend_cars,
        ),
        render_quality,
        render_car_shadow: parse_rbr_strict_bool(
            doc,
            "Settings",
            "RenderCarShadow",
            def.render_car_shadow,
        ),
        use_cubic_env_maps,
        particle_quality,
    }
}

/// Loads [`RbrIniSettings`] from `<game_root>/RichardBurnsRally.ini`, returning retail defaults
/// when the file is absent.
#[must_use]
pub fn load_rbr_ini_settings(game_root: &Path) -> RbrIniSettings {
    let Some(path) = crate::vfs::resolve_path_ci(game_root, "RichardBurnsRally.ini") else {
        return RbrIniSettings::default();
    };
    let Ok(bytes) = fs::read(&path) else {
        return RbrIniSettings::default();
    };
    let doc = IniDoc::parse_bytes(&bytes);
    parse_rbr_ini_settings(&doc)
}

/// Road wetness tier decoded by NGP 7.5 `TrackWeatherParser` (`NGP.dll!0x10089ee0`, `0x100666f0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RoadWetness {
    Dry,
    Damp,
    Wet,
}

impl RoadWetness {
    /// Returns the normalized NGP surface water factor (`0.0` dry, `0.45` damp, `0.90` wet)
    /// feeding `CTyre` wetness grip (`RBR!0x00534e70`).
    #[must_use]
    pub const fn water_factor(self) -> f32 {
        match self {
            Self::Dry => 0.0,
            Self::Damp => 0.45,
            Self::Wet => 0.90,
        }
    }
}

/// Decoded `Maps/TrackSettings.ini` weather entry (`NGP.dll!0x10089ee0`, `0x10087290`, `0x100666f0`, `0x100d27d0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrackWeatherEntry {
    pub section: String,
    pub map_id: u32,
    pub time_of_day: String,
    pub tint_set: String,
    pub sky: String,
    pub conditions: String,
    pub road_wetness: RoadWetness,
    pub good_weather: bool,
}

/// Parses `Maps/TrackSettings.ini` sections following `NGP.dll!0x10089ee0`
/// (`rbr::legacy::support::TrackWeatherParser::readTrackSettings`) and `0x100d27d0`.
///
/// Section headers follow either:
/// - 3-part: `<map_id><M|E|N>_<conditions>_<sky>` (e.g. `04E_crisp_clear`, `01m_crisp_clear`)
/// - 4-part: `<map_id><O|S>_<M|E|N>_<conditions>_<sky>` (e.g. `20O_N_norain_lightcloud`,
///   `69S_E_nosnow_heavycloud`)
///
/// Matches NGP's reverse token extraction (`0x1008a2ee..0x1008a585`): `sky = parts[n-1]`,
/// `conditions = parts[n-2]`, `time_of_day = parts[n-3]` (when 4-part) or `parts[0]` suffix
/// (when 3-part), and `tint_set` = trailing letter of `parts[0]`.
///
/// Provenance: ngp_dll:0x10089ee0, ngp_dll:0x10087290, ngp_dll:0x100666f0, ngp_dll:0x100d27d0
#[must_use]
pub fn parse_track_settings_weather(doc: &IniDoc) -> Vec<TrackWeatherEntry> {
    let mut out = Vec::new();
    for sec in doc.sections.keys() {
        let parts: Vec<&str> = sec.split('_').collect();
        if parts.len() < 3 {
            continue;
        }
        let head = parts[0];
        let digits: String = head.chars().take_while(|c| c.is_ascii_digit()).collect();
        let Ok(map_id) = digits.parse::<u32>() else {
            continue;
        };
        let suffix = head[digits.len()..].to_ascii_lowercase();
        let sky = parts[parts.len() - 1].to_ascii_lowercase();
        let conditions = parts[parts.len() - 2].to_ascii_lowercase();
        let (tint_set, tod_token) = if parts.len() >= 4 {
            let tod = parts[parts.len() - 3].to_ascii_lowercase();
            let tint = if suffix.is_empty() {
                tod.clone()
            } else {
                suffix
            };
            (tint, tod)
        } else {
            (suffix.clone(), suffix)
        };
        let time_of_day = match tod_token.as_str() {
            "m" => "morning".to_string(),
            "e" => "evening".to_string(),
            "n" => "noon".to_string(),
            "" => "default".to_string(),
            other => other.to_string(),
        };

        let is_wet = matches!(conditions.as_str(), "heavyrain" | "heavysnow" | "wet")
            || matches!(sky.as_str(), "heavyrain" | "heavysnow" | "wet")
            || conditions.contains("heavyrain")
            || conditions.contains("heavysnow")
            || sky.contains("heavyrain")
            || sky.contains("heavysnow");
        let is_damp = matches!(
            conditions.as_str(),
            "lightrain" | "lightsnow" | "heavyfog" | "damp" | "rain"
        ) || matches!(
            sky.as_str(),
            "lightrain" | "lightsnow" | "heavyfog" | "damp" | "rain"
        ) || (conditions.contains("rain") && !conditions.contains("norain"))
            || (sky.contains("rain") && !sky.contains("norain"));
        let road_wetness = if is_wet {
            RoadWetness::Wet
        } else if is_damp {
            RoadWetness::Damp
        } else {
            RoadWetness::Dry
        };
        let good_weather = road_wetness == RoadWetness::Dry
            && !sky.contains("heavycloud")
            && !conditions.contains("fog")
            && !sky.contains("fog");

        out.push(TrackWeatherEntry {
            section: sec.clone(),
            map_id,
            time_of_day,
            tint_set,
            sky,
            conditions,
            road_wetness,
            good_weather,
        });
    }
    out
}

/// Parsed `Audio/Sound.ini` music track routing (`RBR!0x004b4760`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SoundMusicConfig {
    pub frontend_track: String,
    pub service_park_track: String,
    pub prize_ceremony_track: String,
    pub replay_random: bool,
    pub replay_tracks: Vec<String>,
    /// Numbered `MusicN` replay tracks preserved with their exact numeric slot (`RBR!0x004b4760`).
    pub replay_numbered_tracks: Vec<(u32, String)>,
}

impl Default for SoundMusicConfig {
    fn default() -> Self {
        let numbered = vec![
            (0, "Audio/Music/ba.ogg".to_string()),
            (20, "Audio/Music/cy.ogg".to_string()),
            (40, "Audio/Music/go.ogg".to_string()),
            (60, "Audio/Music/creep.ogg".to_string()),
            (80, "Audio/Music/gt.ogg".to_string()),
        ];
        Self {
            frontend_track: "Audio/Music/ba.ogg".to_string(),
            service_park_track: "Audio/Music/sp.ogg".to_string(),
            prize_ceremony_track: "Audio/Music/ba.ogg".to_string(),
            replay_random: true,
            replay_tracks: numbered.iter().map(|(_, p)| p.clone()).collect(),
            replay_numbered_tracks: numbered,
        }
    }
}

impl SoundMusicConfig {
    /// Parses `[MUSICPC::FRONTEND]`, `[MUSICPC::SERVICEPARK]`, `[MUSICPC::PRIZECERMONY]`, and
    /// `[MUSICPC::REPLAY]` from `Audio/Sound.ini` (`RBR!0x004b4760`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b4760
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut out = Self::default();
        let norm = |s: &str| s.trim().replace('\\', "/");
        if let Some(sec) = doc.section("MUSICPC::FRONTEND")
            && let Some(m) = sec.get_unquoted("Music")
        {
            out.frontend_track = norm(m);
        }
        if let Some(sec) = doc.section("MUSICPC::SERVICEPARK")
            && let Some(m) = sec.get_unquoted("Music")
        {
            out.service_park_track = norm(m);
        }
        if let Some(sec) = doc.section("MUSICPC::PRIZECERMONY")
            && let Some(m) = sec.get_unquoted("Music")
        {
            out.prize_ceremony_track = norm(m);
        }
        if let Some(sec) = doc.section("MUSICPC::REPLAY") {
            if let Some(r) = sec.get_unquoted("Random") {
                out.replay_random = r.eq_ignore_ascii_case("true") || r.trim() == "1";
            }
            let mut tracks = Vec::new();
            let mut numbered = Vec::new();
            for (k, v) in sec.iter() {
                let klow = k.to_ascii_lowercase();
                if let Some(suffix) = klow.strip_prefix("music") {
                    let clean = norm(v.trim_matches('"'));
                    if !clean.is_empty() {
                        if let Ok(slot) = suffix.parse::<u32>() {
                            numbered.push((slot, clean.clone()));
                        }
                        if !tracks.contains(&clean) {
                            tracks.push(clean);
                        }
                    }
                }
            }
            if !tracks.is_empty() {
                out.replay_tracks = tracks;
            }
            if !numbered.is_empty() {
                numbered.sort_by_key(|(slot, _)| *slot);
                numbered.dedup_by_key(|(slot, _)| *slot);
                out.replay_numbered_tracks = numbered;
            }
        }
        out
    }

    /// Selects a replay track using retail `RBR!0x004b4760` semantics:
    /// - When `replay_random` is true, starts at `seed % 100`; otherwise uses `stage_slot % 100`.
    /// - Scans forward mod 100 across numbered `MusicN` keys, skipping `prev_track` when another
    ///   distinct track exists.
    ///
    /// Provenance: rbr_sse_non4gb:0x004b4760
    #[must_use]
    pub fn select_replay_track(
        &self,
        stage_slot: u32,
        random_seed: u32,
        prev_track: Option<&str>,
    ) -> Option<&str> {
        if !self.replay_numbered_tracks.is_empty() {
            let start = if self.replay_random {
                random_seed % 100
            } else {
                stage_slot % 100
            };
            let mut fallback: Option<&str> = None;
            for step in 0..100u32 {
                let slot = (start + step) % 100;
                if let Some((_, path)) = self
                    .replay_numbered_tracks
                    .iter()
                    .find(|(idx, _)| *idx == slot)
                {
                    if fallback.is_none() {
                        fallback = Some(path.as_str());
                    }
                    if prev_track.is_none_or(|p| !p.eq_ignore_ascii_case(path)) {
                        return Some(path.as_str());
                    }
                }
            }
            if fallback.is_some() {
                return fallback;
            }
            return self
                .replay_numbered_tracks
                .first()
                .map(|(_, p)| p.as_str());
        }
        if self.replay_tracks.is_empty() {
            return None;
        }
        let idx = if self.replay_random {
            (random_seed as usize) % self.replay_tracks.len()
        } else {
            (stage_slot as usize) % self.replay_tracks.len()
        };
        for offset in 0..self.replay_tracks.len() {
            let candidate = &self.replay_tracks[(idx + offset) % self.replay_tracks.len()];
            if prev_track.is_none_or(|p| !p.eq_ignore_ascii_case(candidate)) {
                return Some(candidate.as_str());
            }
        }
        self.replay_tracks.get(idx).map(String::as_str)
    }

    /// Loads `Audio/Sound.ini` from `game_root`, falling back cleanly to retail defaults.
    #[must_use]
    pub fn load_from_game_root(game_root: &std::path::Path) -> Self {
        crate::vfs::resolve_path_ci(game_root, "Audio/Sound.ini")
            .and_then(|p| std::fs::read(p).ok())
            .map(|b| Self::from_ini(&IniDoc::parse_bytes(&b)))
            .unwrap_or_default()
    }
}

/// Retail `audio.ini` `[AMP::SOUNDS]` per-category linear gain multipliers (`RBR!0x004d4a70`).
///
/// `Default::default()` yields unity (`1.0`) for every multiplier so direct `MixerState::new`
/// unit tests without an `audio.ini` preserve exact legacy baselines; `AudioIniConfig::from_ini`
/// parses the authored multipliers from `out/rbr_game/audio.ini` (including retail's exact
/// misspelled `EnviormentalReflections` key).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AudioAmpSounds {
    pub engine: f32,
    pub engine_transmission: f32,
    pub transmission_diff: f32,
    pub turbo: f32,
    pub blow_off_valve: f32,
    pub driveshaft_broken: f32,
    pub gravel_particles: f32,
    pub squeeks: f32,
    pub suspension: f32,
    pub horn: f32,
    pub helicopter: f32,
    pub bird: f32,
    pub wind: f32,
    pub environmental_reflections: f32,
    pub offtrack: f32,
    pub pop: f32,
    pub exhaust_pop: f32,
    pub bang: f32,
    pub ignition: f32,
    pub engine_fire: f32,
    pub broken_cooler: f32,
    pub wiper_engine: f32,
    pub wiper: f32,
    pub impacts: f32,
    pub impact_screams: f32,
    pub servicepark_bg: f32,
    pub servicepark_fx: f32,
    pub rain: f32,
}

impl Default for AudioAmpSounds {
    fn default() -> Self {
        Self::unity()
    }
}

impl AudioAmpSounds {
    /// Unity `1.0` gain across every subsystem (neutral baseline when no `audio.ini` is applied).
    #[must_use]
    pub const fn unity() -> Self {
        Self {
            engine: 1.0,
            engine_transmission: 1.0,
            transmission_diff: 1.0,
            turbo: 1.0,
            blow_off_valve: 1.0,
            driveshaft_broken: 1.0,
            gravel_particles: 1.0,
            squeeks: 1.0,
            suspension: 1.0,
            horn: 1.0,
            helicopter: 1.0,
            bird: 1.0,
            wind: 1.0,
            environmental_reflections: 1.0,
            offtrack: 1.0,
            pop: 1.0,
            exhaust_pop: 1.0,
            bang: 1.0,
            ignition: 1.0,
            engine_fire: 1.0,
            broken_cooler: 1.0,
            wiper_engine: 1.0,
            wiper: 1.0,
            impacts: 1.0,
            impact_screams: 1.0,
            servicepark_bg: 1.0,
            servicepark_fx: 1.0,
            rain: 1.0,
        }
    }

    /// Retail shipped `audio.ini` default values (`out/rbr_game/audio.ini`).
    #[must_use]
    pub const fn retail_defaults() -> Self {
        Self {
            engine: 1.0,
            engine_transmission: 0.35,
            transmission_diff: 0.35,
            turbo: 0.2,
            blow_off_valve: 1.0,
            driveshaft_broken: 1.0,
            gravel_particles: 1.0,
            squeeks: 1.0,
            suspension: 1.0,
            horn: 0.5,
            helicopter: 0.3,
            bird: 0.25,
            wind: 0.5,
            environmental_reflections: 1.0,
            offtrack: 1.0,
            pop: 0.5,
            exhaust_pop: 0.5,
            bang: 0.5,
            ignition: 1.0,
            engine_fire: 1.0,
            broken_cooler: 1.0,
            wiper_engine: 0.25,
            wiper: 0.25,
            impacts: 1.0,
            impact_screams: 0.5,
            servicepark_bg: 1.0,
            servicepark_fx: 1.0,
            rain: 1.0,
        }
    }
}

/// Parsed root `audio.ini` configuration (`[AMP::SOUNDS]`, `[OPTIONS::SOUNDS]`,
/// `[EQ_NOLOAD::CAR1..CAR8]`, `[EQ_FULLLOAD::CAR1..CAR8]`; `RBR!0x004d4a70`, `0x004cebc0`).
#[derive(Debug, Clone, PartialEq)]
pub struct AudioIniConfig {
    pub amp: AudioAmpSounds,
    pub number_channels: u32,
    pub enable_eq_on_cars: bool,
    /// 10-band EQ offsets (`31Hz..16KHz`) for `CAR1..CAR8` at 0% engine load.
    pub eq_noload: [[f32; 10]; 8],
    /// 10-band EQ offsets (`31Hz..16KHz`) for `CAR1..CAR8` at 100% engine load.
    pub eq_fullload: [[f32; 10]; 8],
}

impl Default for AudioIniConfig {
    fn default() -> Self {
        Self {
            amp: AudioAmpSounds::unity(),
            number_channels: 64,
            enable_eq_on_cars: false,
            eq_noload: [[0.0; 10]; 8],
            eq_fullload: [[0.0; 10]; 8],
        }
    }
}

impl AudioIniConfig {
    /// Parses a root `audio.ini` document (`RBR!0x004d4a70`, `A1-O4-6`).
    ///
    /// Exact retail `0x004d4c5d..0x004d4f04`: omitted `[AMP::SOUNDS]` keys default to `0.0f`
    /// (`push 0x0`), parsed floats are unclamped (matching `Audio.ini:4` *"using larger numbers
    /// than 1 is ok"*), and omitted `NumberChannels` defaults to `0` (all hardware channels).
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut amp = AudioAmpSounds {
            engine: 0.0,
            engine_transmission: 0.0,
            transmission_diff: 0.0,
            turbo: 0.0,
            blow_off_valve: 0.0,
            driveshaft_broken: 0.0,
            gravel_particles: 0.0,
            squeeks: 0.0,
            suspension: 0.0,
            horn: 0.0,
            helicopter: 0.0,
            bird: 0.0,
            wind: 0.0,
            environmental_reflections: 0.0,
            offtrack: 0.0,
            pop: 0.0,
            exhaust_pop: 0.0,
            bang: 0.0,
            ignition: 0.0,
            engine_fire: 0.0,
            broken_cooler: 0.0,
            wiper_engine: 0.0,
            wiper: 0.0,
            impacts: 0.0,
            impact_screams: 0.0,
            servicepark_bg: 0.0,
            servicepark_fx: 0.0,
            rain: 0.0,
        };
        if let Some(sec) = doc.section("AMP::SOUNDS") {
            let get = |k: &str| {
                sec.get_f32(k).filter(|v| v.is_finite()).unwrap_or(0.0)
            };
            amp.engine = get("Engine");
            amp.engine_transmission = get("EngineTransmission");
            amp.transmission_diff = get("TransmissionDiff");
            amp.turbo = get("Turbo");
            amp.blow_off_valve = get("BlowOffValve");
            amp.driveshaft_broken = get("DriveShaftBroken");
            amp.gravel_particles = get("GravelParticles");
            amp.squeeks = get("Squeeks");
            amp.suspension = get("Suspension");
            amp.horn = get("Horn");
            amp.helicopter = get("Helicopter");
            amp.bird = get("Bird");
            amp.wind = get("Wind");
            // Retail `audio.ini` uses misspelled `EnviormentalReflections` (`RBR!0x004d4a70`);
            // also accept standard spelling as fallback if a user corrected it.
            amp.environmental_reflections = sec
                .get_f32("EnviormentalReflections")
                .or_else(|| sec.get_f32("EnvironmentalReflections"))
                .filter(|v| v.is_finite())
                .unwrap_or(0.0);
            amp.offtrack = get("Offtrack");
            amp.pop = get("Pop");
            amp.exhaust_pop = get("ExhaustPop");
            amp.bang = get("Bang");
            amp.ignition = get("Ignition");
            amp.engine_fire = get("Enginefire");
            amp.broken_cooler = get("BrokenCooler");
            amp.wiper_engine = get("WiperEngine");
            amp.wiper = get("Wiper");
            amp.impacts = get("Impacts");
            amp.impact_screams = get("ImpactScreams");
            amp.servicepark_bg = get("Servicepark_BG");
            amp.servicepark_fx = get("Servicepark_FX");
            amp.rain = get("Rain");
        }

        let mut number_channels = 0u32;
        let mut enable_eq_on_cars = false;
        if let Some(opt) = doc.section("OPTIONS::SOUNDS") {
            if let Some(n) = opt.get_u32("NumberChannels") {
                number_channels = n;
            }
            if let Some(eq) = opt.get_bool("EnableEQOnCars") {
                enable_eq_on_cars = eq;
            }
        }

        const BAND_KEYS: [&str; 10] = [
            "31Hz", "62Hz", "125Hz", "250Hz", "500Hz", "1KHz", "2KHz", "4KHz", "8KHz", "16KHz",
        ];
        // Retail `RBR!0x004d4f30..0x004d5146` (`A1-O1-7`): missing `[EQ_*::CAR1..8]` keys default
        // to `1.0f` (`0x3f800000`) and parsed floats are NOT clamped (`0x00495c10 -> atof`).
        let mut eq_noload = [[1.0f32; 10]; 8];
        let mut eq_fullload = [[1.0f32; 10]; 8];
        for car_idx in 0..8usize {
            let nl_sec = format!("EQ_NOLOAD::CAR{}", car_idx + 1);
            if let Some(sec) = doc.section(&nl_sec) {
                for (bi, key) in BAND_KEYS.iter().enumerate() {
                    if let Some(v) = sec.get_f32(key)
                        && v.is_finite()
                    {
                        eq_noload[car_idx][bi] = v;
                    }
                }
            }
            let fl_sec = format!("EQ_FULLLOAD::CAR{}", car_idx + 1);
            if let Some(sec) = doc.section(&fl_sec) {
                for (bi, key) in BAND_KEYS.iter().enumerate() {
                    if let Some(v) = sec.get_f32(key)
                        && v.is_finite()
                    {
                        eq_fullload[car_idx][bi] = v;
                    }
                }
            }
        }

        Self {
            amp,
            number_channels,
            enable_eq_on_cars,
            eq_noload,
            eq_fullload,
        }
    }

    /// Loads `audio.ini` from `game_root` (checking `audio.ini` and `Audio.ini`), returning `None`
    /// when absent.
    #[must_use]
    pub fn load_from_game_root(game_root: &std::path::Path) -> Option<Self> {
        if let Some(path) = crate::vfs::resolve_path_ci(game_root, "audio.ini")
            && let Ok(bytes) = std::fs::read(&path)
        {
            return Some(Self::from_ini(&IniDoc::parse_bytes(&bytes)));
        }
        None
    }
}

fn normalize_audio_rel_path(raw: &str) -> String {
    raw.trim().replace('\\', "/")
}

fn collect_numbered_prefix(sec: &IniSection, prefix_lower: &str) -> Vec<String> {
    let mut pairs: Vec<(u32, String)> = Vec::new();
    for (k, v) in sec.iter() {
        let kl = k.to_ascii_lowercase();
        if let Some(num_str) = kl.strip_prefix(prefix_lower)
            && let Ok(idx) = num_str.parse::<u32>()
        {
            let norm = normalize_audio_rel_path(strip_quotes(v));
            if !norm.is_empty() {
                pairs.push((idx, norm));
            }
        }
    }
    pairs.sort_by_key(|(idx, _)| *idx);
    pairs.into_iter().map(|(_, p)| p).collect()
}

/// Parsed `Audio/Ambient/europe.ini` (`[AMBIENTFX]`, `RBR!0x004ab5d0`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AmbientFxIni {
    pub wind: Option<String>,
    pub birds: Vec<String>,
}

impl AmbientFxIni {
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let Some(sec) = doc.section("AMBIENTFX") else {
            return Self::default();
        };
        let wind = sec
            .get_unquoted("wind")
            .map(normalize_audio_rel_path)
            .filter(|s| !s.is_empty());
        let birds = collect_numbered_prefix(sec, "bird");
        Self { wind, birds }
    }
}

/// Parsed `Audio/Service.ini` (`[SFX::*]`, `RBR!0x004b9410`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ServiceSfxIni {
    pub background: Option<String>,
    pub workshop_fx: Vec<String>,
}

impl ServiceSfxIni {
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let background = doc
            .section("SFX::BACKGROUND")
            .and_then(|s| s.get_unquoted("snd0"))
            .map(normalize_audio_rel_path)
            .filter(|s| !s.is_empty());
        let mut workshop_fx = Vec::new();
        for name in [
            "SFX::PNEUMATIC",
            "SFX::HARDHIT",
            "SFX::MEDIUMHIT",
            "SFX::SOFTHIT",
            "SFX::TOOLS",
        ] {
            if let Some(sec) = doc.section(name) {
                let clips = collect_numbered_prefix(sec, "snd");
                workshop_fx.extend(clips);
            }
        }
        Self {
            background,
            workshop_fx,
        }
    }
}

/// One `[SOUNDDEF::*]` attenuation definition from `Audio/Ingame.ini` (`RBR!0x004d48e0`).
///
/// Provenance: rbr_sse_non4gb:0x004d48e0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IngameSoundDef {
    pub volume: f32,
    pub outside_volume: f32,
    pub min_distance: f32,
    pub max_distance: f32,
}

impl Default for IngameSoundDef {
    fn default() -> Self {
        Self {
            volume: 0.0,
            outside_volume: 0.0,
            min_distance: 0.0,
            max_distance: 0.0,
        }
    }
}

/// Parsed `Audio/Ingame.ini` (`[SOUNDDEF::*]`, 15 entries; `RBR!0x004d48e0`, `0x004d4a70`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IngameSoundDefs {
    pub defs: BTreeMap<String, IngameSoundDef>,
}

impl IngameSoundDefs {
    /// Parses `[SOUNDDEF::*]` sections matching `rbr_sse_non4gb:0x004d48e0` (all 4 keys default
    /// to `0.0f` unclamped via `CIni::GetFloat` `0x00495c10`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004d48e0
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut defs = BTreeMap::new();
        for sec in doc.sections() {
            let lower = sec.name.to_ascii_lowercase();
            let Some(kind) = lower.strip_prefix("sounddef::") else {
                continue;
            };
            let f_or_zero = |k: &str| {
                sec.get_f32(k)
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.0)
            };
            let def = IngameSoundDef {
                volume: f_or_zero("Volume"),
                outside_volume: f_or_zero("OutsideVolume"),
                min_distance: f_or_zero("MinDistance"),
                max_distance: f_or_zero("MaxDistance"),
            };
            defs.insert(kind.to_string(), def);
        }
        Self { defs }
    }

    #[must_use]
    pub fn get(&self, name: &str) -> Option<&IngameSoundDef> {
        self.defs.get(&name.to_ascii_lowercase())
    }
}

/// Parsed `Audio/Cars/Cars.ini` `[CARS]` table (`RBR!0x004b1810`, `0x004ceaa0`).
///
/// Note on retail dead-store keys (`RBR!0x004b1810`): `InsideCutFrequency` and `Car%d_LowShelfAmp`
/// are parsed into memory but never read by `CDXEngine::vfn_08` (`0x004cebc0`), whereas
/// `Car%d_LowShelfFrequency` (default `300.0`, shipped `200.0`) is read live at `0x004cee01`.
///
/// Provenance: rbr_sse_non4gb:0x004b1810, rbr_sse_non4gb:0x004ceaa0, rbr_sse_non4gb:0x004cebc0
#[derive(Debug, Clone, PartialEq)]
pub struct CarsAudioIni {
    pub inside_cut_frequency: f32,
    pub car_eng_stems: [Option<String>; 8],
    pub low_shelf_amp: [f32; 8],
    pub low_shelf_freq_hz: [f32; 8],
}

impl Default for CarsAudioIni {
    fn default() -> Self {
        Self {
            inside_cut_frequency: 300.0,
            car_eng_stems: Default::default(),
            low_shelf_amp: [0.0; 8],
            low_shelf_freq_hz: [300.0; 8],
        }
    }
}

impl CarsAudioIni {
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut out = Self::default();
        let Some(sec) = doc.section("CARS") else {
            return out;
        };
        if let Some(v) = sec.get_f32("InsideCutFrequency").filter(|v| v.is_finite()) {
            out.inside_cut_frequency = v;
        }
        for slot in 0..8usize {
            if let Some(stem) = sec.get_unquoted(&format!("Car{slot}")) {
                let t = stem.trim();
                if !t.is_empty() {
                    out.car_eng_stems[slot] = Some(t.to_string());
                }
            }
            if let Some(v) = sec
                .get_f32(&format!("Car{slot}_LowShelfAmp"))
                .filter(|v| v.is_finite())
            {
                out.low_shelf_amp[slot] = v;
            }
            // Exact `RBR!0x004b1b31..0x004b1b49` (`A1-O4-10`): default `300.0f` stored unclamped.
            if let Some(v) = sec
                .get_f32(&format!("Car{slot}_LowShelfFrequency"))
                .filter(|v| v.is_finite())
            {
                out.low_shelf_freq_hz[slot] = v;
            }
        }
        out
    }

    /// Returns `Car%d_LowShelfFrequency` for `car_slot` (defaulting to slot 0, `300.0 Hz` if absent).
    #[must_use]
    pub fn low_shelf_freq_for_slot(&self, car_slot: Option<usize>) -> f32 {
        self.low_shelf_freq_hz[car_slot.unwrap_or(0).min(7)]
    }
}

/// Parsed `Audio/Cars/Effects.ini` (`[CAR::*]`, `[TIRE::SURFACES]`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CarEffectsIni {
    pub exhaust_pops: Vec<String>,
    pub exhaust_pops_new: Vec<String>,
    /// Per-car-slot `[CAR0..7::EXHAUSTNEW]` clip lists (`RBR!0x004b1560`).
    pub exhaust_pops_new_by_car: [Vec<String>; 8],
    pub suspension: Vec<String>,
    pub bangs: Vec<String>,
    pub squeeks: Vec<String>,
    pub dogrings: Vec<String>,
    pub driveshaft: Vec<String>,
    pub transmission: Option<String>,
    pub gear_changes: Vec<String>,
    pub ignition: Vec<String>,
    pub wiper_engine: Option<String>,
    pub wiper_down: Option<String>,
    pub wiper_up: Option<String>,
    pub rumble: Option<String>,
    pub blow_off_valve: Option<String>,
    pub turbo: Option<String>,
    pub offroad: Vec<String>,
    pub effects: Vec<String>,
    pub normal_gravel: Option<String>,
    pub skid_gravel: Option<String>,
    pub normal_tarmac: Option<String>,
    pub skid_tarmac: Option<String>,
    pub normal_snow: Option<String>,
    pub skid_snow: Option<String>,
    pub normal_water: Option<String>,
    pub skid_water: Option<String>,
}

impl CarEffectsIni {
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut out = Self::default();
        if let Some(sec) = doc.section("CAR::EXHAUST") {
            out.exhaust_pops = collect_numbered_prefix(sec, "pop");
        }
        for slot in 0..8usize {
            if let Some(sec) = doc.section(&format!("CAR{slot}::EXHAUSTNEW")) {
                out.exhaust_pops_new_by_car[slot] = collect_numbered_prefix(sec, "pop");
            }
        }
        out.exhaust_pops_new = out.exhaust_pops_new_by_car[0].clone();
        if let Some(sec) = doc.section("CAR::SUSPENSION") {
            out.suspension = collect_numbered_prefix(sec, "sus");
        }
        if let Some(sec) = doc.section("CAR::BANGS") {
            out.bangs = collect_numbered_prefix(sec, "bang");
        }
        if let Some(sec) = doc.section("CAR::SQUEEKS") {
            out.squeeks = collect_numbered_prefix(sec, "sqe");
        }
        if let Some(sec) = doc.section("CAR::DOGRINGS") {
            out.dogrings = collect_numbered_prefix(sec, "dr");
        }
        if let Some(sec) = doc.section("CAR::DRIVESHAFT") {
            out.driveshaft = collect_numbered_prefix(sec, "ds");
        }
        if let Some(sec) = doc.section("CAR::TRANSMISSION") {
            out.transmission = sec
                .get_unquoted("Transmission")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
            out.gear_changes = collect_numbered_prefix(sec, "gearchange");
        }
        if let Some(sec) = doc.section("CAR::IGNITION") {
            out.ignition = collect_numbered_prefix(sec, "ignition");
        }
        if let Some(sec) = doc.section("CAR::WIPER") {
            out.wiper_engine = sec
                .get_unquoted("WiperEngine")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
            out.wiper_down = sec
                .get_unquoted("WiperDown")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
            out.wiper_up = sec
                .get_unquoted("WiperUp")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
        }
        if let Some(sec) = doc.section("CAR::RUMBLE") {
            out.rumble = sec
                .get_unquoted("Rumble")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
        }
        if let Some(sec) = doc.section("CAR::OTHER") {
            out.blow_off_valve = sec
                .get_unquoted("Valve")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
            out.turbo = sec
                .get_unquoted("Turbo")
                .map(normalize_audio_rel_path)
                .filter(|s| !s.is_empty());
            out.offroad = collect_numbered_prefix(sec, "offroad");
        }
        if let Some(sec) = doc.section("CAR::EFFECTS") {
            out.effects = collect_numbered_prefix(sec, "effect");
        }
        if let Some(sec) = doc.section("TIRE::SURFACES") {
            let get = |k: &str| {
                sec.get_unquoted(k)
                    .map(normalize_audio_rel_path)
                    .filter(|s| !s.is_empty())
            };
            out.normal_gravel = get("NormalGravel");
            out.skid_gravel = get("SkidGravel");
            out.normal_tarmac = get("NormalTarmac");
            out.skid_tarmac = get("SkidTarmac");
            out.normal_snow = get("NormalSnow");
            out.skid_snow = get("SkidSnow");
            out.normal_water = get("NormalWater");
            out.skid_water = get("SkidWater");
        }
        out
    }
}

/// Parsed `Audio/Impact/Sound.ini` (`[IMPACT::*]`, `RBR!0x004b27c0`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ImpactSoundIni {
    pub addon: Vec<String>,
    pub branch: Vec<String>,
    pub glass: Vec<String>,
    pub various: Vec<String>,
    pub grus: Vec<String>,
    pub heavy: Vec<String>,
    pub medium: Vec<String>,
    pub shatter: Vec<String>,
    pub ranged: Vec<String>,
    pub soft: Vec<String>,
    pub softmet: Vec<String>,
    pub speech: Vec<String>,
}

impl ImpactSoundIni {
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let get = |name: &str| {
            doc.section(name)
                .map(|s| collect_numbered_prefix(s, "snd"))
                .unwrap_or_default()
        };
        Self {
            addon: get("IMPACT::ADDON"),
            branch: get("IMPACT::BRANCH"),
            glass: get("IMPACT::GLASS"),
            various: get("IMPACT::VARIOUS"),
            grus: get("IMPACT::GRUS"),
            heavy: get("IMPACT::HEAVY"),
            medium: get("IMPACT::MEDIUM"),
            shatter: get("IMPACT::SHATTER"),
            ranged: get("IMPACT::RANGED"),
            soft: get("IMPACT::SOFT"),
            softmet: get("IMPACT::SOFTMET"),
            speech: get("IMPACT::SPEECH"),
        }
    }
}

/// One screen-space sun lens-flare element from `Misc/PCFlares.ini` (`HedgeHog3D.dll!0x100729c0`).
#[derive(Debug, Clone, PartialEq)]
pub struct PcFlareEntry {
    /// Reference quad diameter in pixels at `1024 px` width.
    pub size: f32,
    /// Placement along the screen axis from sun (`0.0`) through center (`0.5`) to opposite (`1.0`).
    pub position: f32,
    /// Filename under `Textures/flare/` (e.g. `"sunflare02.dds"`, `"flare02.dds"`).
    pub texture: String,
    /// When `true`, renders UVs `[0..2]` with `MirrorRepeat` so a quarter-disc sprite mirrors symmetrically.
    pub mirror_texture: bool,
    pub red: u8,
    pub green: u8,
    pub blue: u8,
    pub alpha: u8,
}

/// Parsed `Misc/PCFlares.ini` sun lens-flare chain & dazzle settings (`HedgeHog3D.dll!0x100729c0..0x100740e0`).
///
/// Provenance: hedgehog3d_dll:0x100729c0, hedgehog3d_dll:0x10073720
#[derive(Debug, Clone, PartialEq)]
pub struct PcFlaresConfig {
    pub max_angle_deg: f32,
    pub max_dazzle: f32,
    pub max_flare_alpha: f32,
    pub fade_speed: f32,
    pub flares: Vec<PcFlareEntry>,
}

impl Default for PcFlaresConfig {
    /// Compiled fallback values from `HedgeHog3D.dll!0x10072c8e..0x100735e1` (`A1-O4-8`):
    /// `Max Angle = 60.0`, `Max Dazzle = 0.0`, `Max Flare Alpha = 0.0`, `Fade Speed = 0.5`,
    /// empty `flares` when `Misc/PCFlares.ini` is absent.
    fn default() -> Self {
        Self {
            max_angle_deg: 60.0,
            max_dazzle: 0.0,
            max_flare_alpha: 0.0,
            fade_speed: 0.5,
            flares: Vec::new(),
        }
    }
}

impl PcFlaresConfig {
    /// Parses `Misc/PCFlares.ini` using exact `HedgeHog3D.dll!0x10072c8e..0x100735e1` compiled
    /// fallbacks (`Max Flares = 10`, `Size = 64.0`, `Position = 0.0`, `Mirror Texture = true`,
    /// `RGBA = 255`, `Max Angle = 60.0`, `Max Dazzle = 0.0`, `Max Flare Alpha = 0.0`,
    /// `Fade Speed = 0.5`, unclamped finite floats, `A1-O4-8`).
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let def = Self::default();
        let settings = doc.section("Settings");
        let finite_or = |v: Option<f32>, fallback: f32| {
            v.filter(|x| x.is_finite()).unwrap_or(fallback)
        };
        let max_flares = settings
            .and_then(|s| s.get_f32("Max Flares"))
            .filter(|x| x.is_finite())
            .map_or(10usize, |n| n.max(0.0).trunc() as usize);
        let max_angle_deg = finite_or(
            settings.and_then(|s| s.get_f32("Max Angle")),
            def.max_angle_deg,
        );
        let max_dazzle = finite_or(
            settings.and_then(|s| s.get_f32("Max Dazzle")),
            def.max_dazzle,
        );
        let max_flare_alpha = finite_or(
            settings.and_then(|s| s.get_f32("Max Flare Alpha")),
            def.max_flare_alpha,
        );
        let fade_speed = finite_or(
            settings.and_then(|s| s.get_f32("Fade Speed")),
            def.fade_speed,
        );
        let to_u8 = |v: Option<f32>, fallback: u8| {
            v.filter(|x| x.is_finite())
                .map_or(fallback, |x| x.round().clamp(0.0, 255.0) as u8)
        };
        // `A1-O2-4` (`Cat3a`): iterate `0..max_flares` directly for normal counts (`<= 1024`),
        // and scan present `flare<N>` sections in index order for huge `Max Flares` (e.g. `1e30`)
        // so malformed INIs never cause a `0..usize::MAX` CPU DoS while keeping 1:1 semantics.
        let mut flares = Vec::with_capacity(max_flares.min(doc.sections.len()).min(128));
        let mut push_flare = |sec: &IniSection| {
            let tex = sec
                .get_unquoted("Texture")
                .map(|s| s.trim().replace('\\', "/"))
                .unwrap_or_default();
            flares.push(PcFlareEntry {
                size: finite_or(sec.get_f32("Size"), 64.0),
                position: finite_or(sec.get_f32("Position"), 0.0),
                texture: tex,
                mirror_texture: sec.get_bool("Mirror Texture").unwrap_or(true),
                red: to_u8(sec.get_f32("Red"), 255),
                green: to_u8(sec.get_f32("Green"), 255),
                blue: to_u8(sec.get_f32("Blue"), 255),
                alpha: to_u8(sec.get_f32("Alpha"), 255),
            });
        };
        if max_flares <= 1024 {
            for idx in 0..max_flares {
                let sec_name = format!("Flare{idx}");
                if let Some(sec) = doc.section(&sec_name) {
                    push_flare(sec);
                }
            }
        } else {
            let mut present: Vec<(usize, &IniSection)> = doc
                .sections
                .iter()
                .filter_map(|(k, sec)| {
                    let rest = k.strip_prefix("flare")?;
                    if rest.is_empty()
                        || !rest.bytes().all(|b| b.is_ascii_digit())
                        || (rest.len() > 1 && rest.starts_with('0'))
                    {
                        return None;
                    }
                    let idx = rest.parse::<usize>().ok()?;
                    (idx < max_flares).then_some((idx, sec))
                })
                .collect();
            present.sort_by_key(|(idx, _)| *idx);
            for (_, sec) in present {
                push_flare(sec);
            }
        }
        Self {
            max_angle_deg,
            max_dazzle,
            max_flare_alpha,
            fade_speed,
            flares,
        }
    }

    /// Loads `Misc/PCFlares.ini` from loose files under `game_root` or `misc.rbz`, falling back to
    /// retail defaults when absent.
    #[must_use]
    pub fn load_from_game_root(game_root: &Path) -> Self {
        if let Some(p) = crate::vfs::resolve_path_ci(game_root, "Misc/PCFlares.ini")
            && let Ok(bytes) = fs::read(p)
        {
            return Self::from_ini(&IniDoc::parse_bytes(&bytes));
        }
        if let Some(rbz) = crate::vfs::resolve_path_ci(game_root, "misc.rbz")
            && let Ok(bytes) = crate::vfs::read_rbz_entry(&rbz, "Misc/PCFlares.ini")
        {
            return Self::from_ini(&IniDoc::parse_bytes(&bytes));
        }
        Self::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_cars_and_tracks_and_texture_map() {
        let cars = IniDoc::parse_str(
            "; comment\n[Car00]\nFileName = \"Cars\\xsara\\xsara.sgc\" ; inline\nIniFile = \"Cars\\xsara\\xsara.ini\"\n",
        );
        let slots = parse_cars_ini(&cars);
        assert_eq!(slots.len(), 1);
        assert_eq!(slots[0].slot, 0);
        assert_eq!(slots[0].model_file, r"Cars\xsara\xsara.sgc");
        assert_eq!(slots[0].rsf_car_id, None);

        // `A1-O6-1`: direct `parse_cars_ini` `RSFCarID` parity (`RBRControls.dll!0x1001a539..0x1001a5cb`):
        // positive/zero IDs parse to `Some`, `-1` / non-numeric / empty / omitted parse to `None`.
        let rsf_cars = IniDoc::parse_str(
            "[Car00]\nFileName = \"Cars\\a\\a.sgc\"\nRSFCarID = 42\n\
             [Car01]\nFileName = \"Cars\\b\\b.sgc\"\nRSFCarID = 0\n\
             [Car02]\nFileName = \"Cars\\c\\c.sgc\"\nRSFCarID = -1\n\
             [Car03]\nFileName = \"Cars\\d\\d.sgc\"\nRSFCarID = nope\n\
             [Car04]\nFileName = \"Cars\\e\\e.sgc\"\nRSFCarID = \n",
        );
        let rsf_slots = parse_cars_ini(&rsf_cars);
        assert_eq!(rsf_slots.len(), 5);
        assert_eq!(rsf_slots[0].rsf_car_id, Some(42));
        assert_eq!(rsf_slots[1].rsf_car_id, Some(0));
        assert_eq!(rsf_slots[2].rsf_car_id, None);
        assert_eq!(rsf_slots[3].rsf_car_id, None);
        assert_eq!(rsf_slots[4].rsf_car_id, None);

        // `A1-O6-6`: `parse_ps_color_keyframe_block` & `parse_particle_system_ini` reject NaN/Inf.
        let bad_color_lines: Vec<String> = [
            "NaN inf -inf 0.5",
            "NaN",
            "1.0 2.0 NaN 1.0",
            "0.25 0.5 0.75 inf",
        ]
        .into_iter()
        .map(str::to_string)
        .collect();
        let cb = parse_ps_color_keyframe_block(&bad_color_lines).expect("color block");
        assert!(cb.start_rgba.iter().all(|v| v.is_finite()));
        assert!(cb.im_color_setin.is_finite());
        assert!(cb.im_rgba.iter().all(|v| v.is_finite()));
        assert!(cb.end_rgba.iter().all(|v| v.is_finite()));
        assert!((cb.start_rgba[3] - 0.5).abs() < 1e-6);

        let ps_nan = "; General Settings\nNaN 0.2 0.3 0.4\n1 1 1 NaN\n1 1 1 1\n1 1 1 1\ninf\n\
                      ; Skidmarks\n2\n2\n0\nNaN 0.1 0.2 1.0\nNaN\nNaN\nNaN\n0\n1\n0\n1\n0\n1\n\
                      3\n0\n0.2 0.3\n0\n0\n0\n0\n1\n0\n1\n0\n1\n";
        let parsed_ps = parse_particle_system_ini(ps_nan.as_bytes());
        assert!(parsed_ps.air_friction.is_finite());
        // `R1-A1-1`: leading non-finite tokens substitute `0.0` in-place without shifting later slots left.
        assert_eq!(parsed_ps.leaf_colors[0], [0.0, 0.2, 0.3, 0.4]);
        assert_eq!(parsed_ps.leaf_colors[1], [1.0, 1.0, 1.0, 0.0]);
        assert_eq!(parsed_ps.skidmarks.len(), 2);
        assert_eq!(parsed_ps.skidmarks[0].rgb, [0.0, 0.1, 0.2]);
        assert_eq!(parsed_ps.skidmarks[1].rgb, [0.5, 0.5, 0.5]);
        assert!(parsed_ps.skidmarks[0].eval_alpha(0.5, 0.5, 0.5).is_finite());

        let tracks = IniDoc::parse_str(
            "[Map127]\nTrackName=\"Maps\\127-Loch Ard\\track-127\"\nStageName=\"Loch Ard\"\n",
        );
        let list = parse_tracks_ini(&tracks);
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].map_id, 127);
        assert_eq!(list[0].stage_name.as_deref(), Some("Loch Ard"));

        let tmap = TextureFilenameMap::parse_str(
            "; header\ntrack-127_n_textures\\dry\\bark.dds\tdamp\\bark.dds\n",
        );
        assert_eq!(
            tmap.resolve(r"TRACK-127_N_TEXTURES/DRY/BARK.DDS"),
            Some("damp/bark.dds")
        );
    }

    #[test]
    fn parses_car_ini_cameras_and_dirtspray_points() {
        let doc = IniDoc::parse_str(
            r#"
[Cam_external]
FOV = 1.047198
Near = 0.2
Pos = 0.000000 1.350000 2.900000
Target = 0.000000 0.700000 -2.000000
Up = 0.0 1.0 0.0
showExterior = true

[Cam_bonnet2]
FOV = 1.047198
Near = 0.1
Pos = 0,0 1,18 -0,42
Target = 0,0 1,05 -4,50
showExterior = true

[Cam_bonnet]
FOV = 1.047198
Near = 0.1
Pos = 0.0 0.72 -1.95
Target = 0.0 0.68 -6.00
showExterior = false

[Cam_internal]
FOV = 65.0
Near = 0.08
Pos = 0.34 1.08 0.12
Target = 0.34 1.02 -4.00
showExterior = true

[Cam_backseat]
FOV = 1.047198
Near = 0.1
Pos = 0.0 1.12 0.55
Target = 0.0 1.05 -3.50

[Point_dirtspray_lf]
Pos = 0.74 0.18 -1.25
Normal = 0.0 0.2 1.0

[Point_dirtspray_rb]
Pos = -0.74 0.18 1.25
Normal = 0.0 0.2 1.0
"#,
        );
        let car = parse_car_ini(&doc);
        let ext = car.external.expect("Cam_external");
        assert!((ext.fov_deg() - 60.0).abs() < 0.02);
        // Retail `HedgeHog3D.dll!0x10066dc0`: `fovy = FOV * 0.75` (`45 deg`), Hor+ at 4:3 (~57.82 deg)
        // and 16:9 (~72.73 deg).
        assert!((ext.widescreen_fov_x_deg(4.0 / 3.0) - 57.82).abs() < 0.15);
        assert!(
            ext.widescreen_fov_x_deg(16.0 / 9.0) > 72.0
                && ext.widescreen_fov_x_deg(16.0 / 9.0) < 73.5,
            "Hor+ 16:9 FOV (fovy = 0.75*60 = 45deg) should be ~72.73deg, got {}",
            ext.widescreen_fov_x_deg(16.0 / 9.0)
        );
        assert_eq!(ext.pos, [0.0, 1.35, 2.9]);
        assert!(ext.show_exterior);

        let bonnet2 = car.bonnet2.expect("Cam_bonnet2");
        assert!((bonnet2.pos[1] - 1.18).abs() < 1e-5);
        assert!((bonnet2.pos[2] + 0.42).abs() < 1e-5);

        let bumper = car.bonnet.expect("Cam_bonnet");
        assert!(!bumper.show_exterior);

        let internal = car.internal.expect("Cam_internal");
        assert!(
            (internal.fov_deg() - 65.0).abs() < 1e-4,
            "degree-authored FOV fallback failed: {}",
            internal.fov_deg()
        );
        assert!(car.backseat.is_some());
        assert!(car.dirtspray[0].is_some());
        assert!(car.dirtspray[1].is_none());
        assert!(car.dirtspray[2].is_none());
        assert!(car.dirtspray[3].is_some());
    }

    #[test]
    fn parses_pc_input_filter_and_evaluates_speed_fade_and_slew_rates() {
        let doc = IniDoc::parse_str(
            r#"
[STEER::BUTTON_DIGITAL]
Active = true
RiseRate = 3.0
FallRate = 5.0
maxSpeedFade = 0.5
MaxSpeedFadeSpeed = 27.0

[STEER::STICK]
Active = true
Parabolic = true
RiseRate = 0.0
FallRate = 0.0
maxSpeedFade = 0.5
MaxSpeedFadeSpeed = 27.0

[STEER::AXIS]
Active = false
"#,
        );
        let cfg = parse_input_filter_ini(&doc);
        assert!(cfg.steer_digital.active);
        assert!((cfg.steer_digital.rise_rate - 3.0).abs() < 1e-5);
        assert!((cfg.steer_digital.fall_rate - 5.0).abs() < 1e-5);
        assert!((cfg.steer_digital.speed_scale(0.0) - 1.0).abs() < 1e-5);
        assert!((cfg.steer_digital.speed_scale(13.5) - 0.75).abs() < 1e-5);
        assert!((cfg.steer_digital.speed_scale(27.0) - 0.5).abs() < 1e-5);
        assert!((cfg.steer_digital.speed_scale(50.0) - 0.5).abs() < 1e-5);

        // Digital rise at 0 m/s: 0.0 -> 3.0 * 1.0 * 0.1 = 0.30.
        let r1 = cfg.steer_digital.step(1.0, 0.0, 0.0, 0.1);
        assert!((r1 - 0.30).abs() < 1e-5, "expected 0.30, got {r1}");

        // Digital fall (release) is faster than rise: 0.60 -> 0.60 - 5.0 * 0.1 = 0.10.
        let f1 = cfg.steer_digital.step(0.0, 0.60, 0.0, 0.1);
        assert!((f1 - 0.10).abs() < 1e-5, "expected 0.10, got {f1}");

        // Opposite-sign reversal unwinds at FallRate and clamps cleanly at 0.0 on crossing step.
        let rev = cfg.steer_digital.step(-1.0, 0.20, 0.0, 0.1);
        assert!(rev.abs() < 1e-6, "crossing reversal should stop at 0.0, got {rev}");

        // Native `RBR!0x0048af90` returns immediately when `raw == prev`, before curvature/speed fade.
        let same_hi = cfg.steer_digital.step(1.0, 1.0, 27.0, 0.1);
        assert!(
            (same_hi - 1.0).abs() < 1e-6,
            "raw == prev must short-circuit before speed fade per 0x0048af90, got {same_hi}"
        );
        // When `raw != prev`, speed fade caps target at 0.5 and slew unwinds via FallRate*0.5.
        let hi_decay = cfg.steer_digital.step(1.0, 0.99, 27.0, 0.1);
        assert!(
            (hi_decay - 0.74).abs() < 1e-5,
            "holding full lock with raw != prev at 27 m/s should decay via FallRate*0.5 toward 0.5, got {hi_decay}"
        );

        // Retail `RBR!0x0048bb70` + `0x0048b310` (`A1-O3-1`): `Parabolic = true` preserves the
        // `(c1 = 1.0, c2 = 0.0, c3 = 0.0)` linear coefficients until the player adjusts `CURVE1`/`CURVE2`.
        assert_eq!(cfg.steer_stick.curve_c1, 1.0);
        assert_eq!(cfg.steer_stick.curve_c2, 0.0);
        assert_eq!(cfg.steer_stick.curve_c3, 0.0);
        let stick_linear = cfg.steer_stick.step(0.5, 0.0, 0.0, 0.016);
        assert!(
            (stick_linear - 0.5).abs() < 1e-5,
            "default parabolic=true with c1=1 must stay linear (0.5), got {stick_linear}"
        );
        let stick_linear_hi = cfg.steer_stick.step(-0.5, 0.0, 27.0, 0.016);
        assert!(
            (stick_linear_hi + 0.25).abs() < 1e-5,
            "default parabolic=true at 27 m/s speed_scale=0.5 must give -0.25, got {stick_linear_hi}"
        );
        // Explicit `CURVE1` polynomial (`c1=0, c2=1, c3=0`) applies `sign(x) * x^2`:
        let mut custom_stick = cfg.steer_stick;
        custom_stick.set_curve_coeff(1, 1.0);
        let stick_low = custom_stick.step(0.5, 0.0, 0.0, 0.016);
        assert!((stick_low - 0.25).abs() < 1e-5, "expected 0.25, got {stick_low}");
        let stick_same = custom_stick.step(0.5, 0.5, 0.0, 0.016);
        assert!((stick_same - 0.5).abs() < 1e-6, "expected 0.5, got {stick_same}");
        let stick_hi = custom_stick.step(-0.5, 0.0, 27.0, 0.016);
        assert!((stick_hi + 0.125).abs() < 1e-5, "expected -0.125, got {stick_hi}");

        // `A1-O3-2`: retail empty-INI defaults (`0.3` / `0.5`), ignored stick/axis RiseRate/FallRate,
        // and unclamped `max_speed_fade = 1.0` (`RBR!0x0048b3f3`, `0x0048b456`, `0x0048a4e0`).
        let empty_cfg = parse_input_filter_ini(&IniDoc::parse_str(""));
        assert!((empty_cfg.steer_digital.rise_rate - 0.3).abs() < 1e-6);
        assert!((empty_cfg.steer_digital.fall_rate - 0.5).abs() < 1e-6);
        let ignored_rates = parse_input_filter_ini(&IniDoc::parse_str(
            "[STEER::BUTTON_DIGITAL]\nRiseRate = 45.0\nFallRate = 55.0\nMaxSpeedFade = 1.0\nMaxSpeedFadeSpeed = 150.0\n\
             [STEER::STICK]\nRiseRate = 8.0\nFallRate = 9.0\n\
             [STEER::AXIS]\nRiseRate = 6.0\nFallRate = 7.0\n",
        ));
        assert!((ignored_rates.steer_digital.rise_rate - 45.0).abs() < 1e-5);
        assert!((ignored_rates.steer_digital.fall_rate - 55.0).abs() < 1e-5);
        assert!((ignored_rates.steer_digital.max_speed_fade - 1.0).abs() < 1e-6);
        assert!((ignored_rates.steer_digital.max_speed_fade_speed - 150.0).abs() < 1e-5);
        assert!(ignored_rates.steer_digital.speed_scale(200.0).abs() < 1e-6);
        assert_eq!(ignored_rates.steer_stick.rise_rate, 0.0);
        assert_eq!(ignored_rates.steer_stick.fall_rate, 0.0);
        assert_eq!(ignored_rates.steer_axis.rise_rate, 0.0);
        assert_eq!(ignored_rates.steer_axis.fall_rate, 0.0);

        // Inactive axis passes through untouched.
        assert!((cfg.steer_axis.step(0.73, 0.0, 40.0, 0.016) - 0.73).abs() < 1e-6);

        let inp_doc = IniDoc::parse_str(
            "[Settings]\nInvertSteeringAxis = true\nInvertThrottleAxis = false\nInvertBrakeAxis = true\n",
        );
        let inp = parse_input_ini(&inp_doc);
        assert!(inp.invert_steering);
        assert!(!inp.invert_throttle);
        assert!(inp.invert_brake);
    }

    #[test]
    fn playtest_input_filter_pedal_channels_defaults_passthrough_and_ini_parsing() {
        // 1. Default pedal channels: neutral linear passthrough (`c1=1, c2=0, c3=0, active=true`).
        let def = InputFilterConfig::default();
        for ch in [
            def.throttle_axis,
            def.footbrake_axis,
            def.handbrake_axis,
            def.clutch_axis,
        ] {
            assert!(ch.active);
            assert!(!ch.parabolic);
            assert_eq!((ch.curve_c1, ch.curve_c2, ch.curve_c3), (1.0, 0.0, 0.0));
            assert_eq!(
                (ch.rise_rate, ch.fall_rate, ch.max_speed_fade, ch.max_speed_fade_speed),
                (0.0, 0.0, 0.0, 0.0)
            );
            for raw in [0.0f32, 0.25, 0.5, 0.75, 1.0] {
                let out = ch.step(raw, 0.0, 30.0, 0.016);
                assert!(
                    (out - raw).abs() < 1e-6,
                    "PT-R1-A1-2: neutral pedal channel must pass through {raw}, got {out}"
                );
            }
            assert_eq!(ch.step(f32::NAN, 0.0, 0.0, 0.016), 0.0);
        }

        // 2. `[THROTTLE::AXIS]`..`[CLUTCH::AXIS]` INI parsing (every channel distinct from defaults,
        //    including `[FOOTBRAKE::AXIS]`), plus dedicated NaN/Inf/bad-bool resilience check.
        let doc = IniDoc::parse_str(
            "[THROTTLE::AXIS]\nActive = false\nParabolic = true\nRiseRate = 4.5\nFallRate = 6.0\n\
             [FOOTBRAKE::AXIS]\nActive = false\nParabolic = true\nRiseRate = 2.5\nFallRate = 3.5\n\
             [HANDBRAKE::AXIS]\nActive = bogus_bool\nParabolic = 1\nRiseRate = 3.2\nFallRate = 2.4\n\
             [CLUTCH::AXIS]\nActive = 0\nParabolic = yes\nRiseRate = 5.0\nFallRate = 8.0\n",
        );
        let parsed = parse_input_filter_ini(&doc);
        assert!(!parsed.throttle_axis.active && parsed.throttle_axis.parabolic);
        assert!((parsed.throttle_axis.rise_rate - 4.5).abs() < 1e-6);
        assert!((parsed.throttle_axis.fall_rate - 6.0).abs() < 1e-6);
        assert!(!parsed.footbrake_axis.active && parsed.footbrake_axis.parabolic);
        assert!((parsed.footbrake_axis.rise_rate - 2.5).abs() < 1e-6);
        assert!((parsed.footbrake_axis.fall_rate - 3.5).abs() < 1e-6);
        assert!(parsed.handbrake_axis.active && parsed.handbrake_axis.parabolic);
        assert!((parsed.handbrake_axis.rise_rate - 3.2).abs() < 1e-6);
        assert!((parsed.handbrake_axis.fall_rate - 2.4).abs() < 1e-6);
        assert!(!parsed.clutch_axis.active && parsed.clutch_axis.parabolic);
        assert!((parsed.clutch_axis.rise_rate - 5.0).abs() < 1e-6);
        assert!((parsed.clutch_axis.fall_rate - 8.0).abs() < 1e-6);

        let nonfinite_doc = IniDoc::parse_str(
            "[FOOTBRAKE::AXIS]\nActive = true\nParabolic = false\nRiseRate = NaN\nFallRate = inf\n\
             [THROTTLE::AXIS]\nRiseRate = -inf\nFallRate = NaN\n",
        );
        let nf = parse_input_filter_ini(&nonfinite_doc);
        assert!(nf.footbrake_axis.active && !nf.footbrake_axis.parabolic);
        assert_eq!((nf.footbrake_axis.rise_rate, nf.footbrake_axis.fall_rate), (0.0, 0.0));
        assert_eq!((nf.throttle_axis.rise_rate, nf.throttle_axis.fall_rate), (0.0, 0.0));
    }

    #[test]
    fn parses_car_light_switches_points_and_settings_flares() {
        let car_doc = IniDoc::parse_str(
            r#"
[Point_light_brake_lb]
Pos = 0.62 0.78 0.35
Normal = 0.0 0.0 1.0

[Point_light_reverse_rb]
Pos = -0.58 0.72 0.34
Normal = 0.0 0.0 1.0

[Point_light_lf]
Pos = 0.60 0.66 -3.10
Normal = 0.0 0.0 -1.0

[e_light_brake_lb]
Switch = true
SwitchBox = brake_lb
Predicate = off

[e_light_brake_lb_lit]
Switch = true
SwitchBox = brake_lb
Predicate = on
"#,
        );
        let car = parse_car_ini(&car_doc);
        assert_eq!(car.light_points.len(), 3);
        let lit = car
            .light_switches
            .get("e_light_brake_lb_lit")
            .expect("lit switch");
        assert_eq!(lit.kind, CarLightKind::Brake);
        assert!(lit.predicate_on);
        let unlit = car
            .light_switches
            .get("e_light_brake_lb")
            .expect("unlit switch");
        assert!(!unlit.predicate_on);

        // Fallback flare synthesis without _settings.ini
        let synth = car.resolve_light_flares(None);
        assert_eq!(synth.len(), 3);
        assert!(synth.iter().any(|f| f.kind == CarLightKind::Brake && f.color_rgb[0] > 0.9));
        assert!(synth.iter().any(|f| f.kind == CarLightKind::Reverse));
        assert!(synth.iter().any(|f| f.kind == CarLightKind::Headlight));

        // Explicit _settings.ini overrides flare color & size
        let settings = IniDoc::parse_str(
            r#"
[Light0]
Id = 16
Car Part = Point_light_brake_lb
Red = 255
Green = 0
Blue = 0
Size = 0.30
"#,
        );
        let explicit = car.resolve_light_flares(Some(&settings));
        assert_eq!(explicit.len(), 1);
        assert_eq!(explicit[0].id, 16);
        assert!((explicit[0].size - 0.30).abs() < 1e-5);
        assert_eq!(explicit[0].kind, CarLightKind::Brake);
    }

    #[test]
    fn parses_ngp_track_settings_weather_entries() {
        let synth = IniDoc::parse_str(
            r#"
[01m_crisp_clear]
AmbientRed = 0.5
[41n_wet_heavyrain]
AmbientRed = 0.3
[10e_hazy_lightrain]
AmbientRed = 0.4
"#,
        );
        let entries = parse_track_settings_weather(&synth);
        assert_eq!(entries.len(), 3);
        let clear = entries.iter().find(|e| e.map_id == 1).unwrap();
        assert_eq!(clear.road_wetness, RoadWetness::Dry);
        assert!(clear.good_weather);
        let heavy = entries.iter().find(|e| e.map_id == 41).unwrap();
        assert_eq!(heavy.road_wetness, RoadWetness::Wet);
        assert!(!heavy.good_weather);
        let light = entries.iter().find(|e| e.map_id == 10).unwrap();
        assert_eq!(light.road_wetness, RoadWetness::Damp);

        // Corpus check against shipped `Maps/TrackSettings.ini` when present.
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps/TrackSettings.ini");
        if path.exists() {
            let bytes = std::fs::read(&path).expect("read TrackSettings.ini");
            let doc = IniDoc::parse_bytes(&bytes);
            let parsed = parse_track_settings_weather(&doc);
            assert!(
                parsed.len() >= 100,
                "expected >=100 TrackSettings.ini weather entries, got {}",
                parsed.len()
            );
            assert!(parsed.iter().any(|e| e.road_wetness == RoadWetness::Dry));
            assert!(parsed.iter().any(|e| e.road_wetness != RoadWetness::Dry));
        }

        // Verify Sound.ini music track routing (`RBR!0x004b4760`).
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("Audio/Sound.ini").exists() {
            let snd = SoundMusicConfig::load_from_game_root(&root);
            assert!(snd.frontend_track.ends_with("ba.ogg"));
            assert!(snd.service_park_track.ends_with("sp.ogg"));
            assert!(snd.replay_tracks.len() >= 3);
        }
    }

    #[test]
    fn sound_music_config_preserves_numbered_replay_tracks_and_deterministic_selection() {
        let doc = IniDoc::parse_str(
            r#"
[MUSICPC::FRONTEND]
Music = Audio\Music\ba.ogg
[MUSICPC::SERVICEPARK]
Music = Audio\Music\sp.ogg
[MUSICPC::REPLAY]
Random = 1
Music0 = Audio\Music\ba.ogg
Music1 = Audio\Music\rp1.ogg
Music2 = Audio\Music\rp2.ogg
"#,
        );
        let cfg = SoundMusicConfig::from_ini(&doc);
        assert!(cfg.replay_random);
        assert_eq!(cfg.replay_numbered_tracks.len(), 3);
        assert_eq!(cfg.replay_numbered_tracks[0].0, 0);
        assert_eq!(cfg.replay_numbered_tracks[1].0, 1);
        assert_eq!(cfg.replay_numbered_tracks[2].0, 2);

        // When avoiding the frontend track (`ba.ogg`), random selection picks a distinct replay track.
        let picked = cfg
            .select_replay_track(0, 0, Some(&cfg.frontend_track))
            .expect("replay track");
        assert_ne!(picked, cfg.frontend_track);
        assert!(picked.ends_with("rp1.ogg") || picked.ends_with("rp2.ogg"));

        // Different seeds cover distinct numbered replay tracks deterministically (`Music1` vs `Music2`).
        let p1 = cfg
            .select_replay_track(0, 1, Some(&cfg.frontend_track))
            .unwrap();
        let p2 = cfg
            .select_replay_track(0, 2, Some(&cfg.frontend_track))
            .unwrap();
        assert!(p1.ends_with("rp1.ogg"));
        assert!(p2.ends_with("rp2.ogg"));
        assert_ne!(p1, p2);
    }

    #[test]
    fn parses_retail_audio_ini_effects_ambient_service_ingame_and_impact_configs() {
        // Synthetic unit check for `audio.ini` (including retail typo `EnviormentalReflections`
        // + CAR6 EQ offsets + `EnableEQOnCars`).
        let audio_doc = IniDoc::parse_str(
            r#"
[AMP::SOUNDS]
Wind=0.5 ; effects
Bird=0.25
Helicopter=0.3
Horn=0.5
ImpactScreams=0.5
EnviormentalReflections=0.85
[OPTIONS::SOUNDS]
NumberChannels=64
EnableEQOnCars=true
[EQ_NOLOAD::CAR6]
62Hz=1.0 ; boost +6dB
125Hz=1.0
[EQ_FULLLOAD::CAR6]
62Hz=5.0
125Hz=3.0
500Hz=1.0
1KHz=2.0
"#,
        );
        let cfg = AudioIniConfig::from_ini(&audio_doc);
        assert!((cfg.amp.wind - 0.5).abs() < 1e-6);
        assert!((cfg.amp.bird - 0.25).abs() < 1e-6);
        assert!((cfg.amp.helicopter - 0.3).abs() < 1e-6);
        assert!((cfg.amp.impact_screams - 0.5).abs() < 1e-6);
        assert!((cfg.amp.environmental_reflections - 0.85).abs() < 1e-6);
        assert_eq!(cfg.number_channels, 64);
        assert!(cfg.enable_eq_on_cars);
        assert!((cfg.eq_noload[5][1] - 1.0).abs() < 1e-6);
        assert!((cfg.eq_fullload[5][1] - 5.0).abs() < 1e-6);
        assert!((cfg.eq_fullload[5][5] - 2.0).abs() < 1e-6);

        // Unity default preserves neutral `1.0` gains for tests without `audio.ini`.
        let unity = AudioIniConfig::default();
        assert!((unity.amp.wind - 1.0).abs() < 1e-6);
        assert!((unity.amp.bird - 1.0).abs() < 1e-6);
        assert!(!unity.enable_eq_on_cars);

        // Shipped game corpus check when `out/rbr_game/` is present.
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("audio.ini").exists() {
            let real_audio = AudioIniConfig::load_from_game_root(&root).expect("load audio.ini");
            assert!((real_audio.amp.wind - 0.5).abs() < 1e-6);
            assert!((real_audio.amp.bird - 0.25).abs() < 1e-6);
            assert!((real_audio.amp.helicopter - 0.3).abs() < 1e-6);
            assert!((real_audio.amp.impact_screams - 0.5).abs() < 1e-6);
            assert!((real_audio.amp.environmental_reflections - 1.0).abs() < 1e-6);
            assert!(!real_audio.enable_eq_on_cars);
            assert!((real_audio.eq_fullload[5][1] - 5.0).abs() < 1e-6);
        }
        if let Ok(bytes) = std::fs::read(root.join("Audio/Cars/Effects.ini")) {
            let eff = CarEffectsIni::from_ini(&IniDoc::parse_bytes(&bytes));
            assert_eq!(eff.suspension.len(), 4);
            assert_eq!(eff.bangs.len(), 6);
            assert_eq!(eff.dogrings.len(), 8);
            assert_eq!(eff.offroad.len(), 7);
            assert_eq!(
                eff.blow_off_valve.as_deref(),
                Some("Audio/Cars/Effects/BlowOffValve")
            );
        }
        if let Ok(bytes) = std::fs::read(root.join("Audio/Impact/Sound.ini")) {
            let imp = ImpactSoundIni::from_ini(&IniDoc::parse_bytes(&bytes));
            assert_eq!(imp.heavy.len(), 17);
            assert_eq!(imp.medium.len(), 10);
            assert_eq!(imp.softmet.len(), 5);
            assert_eq!(imp.speech.len(), 2);
        }
        if let Ok(dat_bytes) = std::fs::read(root.join("audio.dat"))
            && let Ok(archive) = crate::dat::DatArchive::parse(&dat_bytes)
        {
            if let Some(e) = archive.find_by_path_suffix("ambient/europe.ini")
                && let Some(raw) = archive.entry_bytes(&dat_bytes, e)
            {
                let amb = AmbientFxIni::from_ini(&IniDoc::parse_bytes(raw));
                assert_eq!(amb.wind.as_deref(), Some("Audio/Ambient/wind"));
                assert_eq!(amb.birds.len(), 7);
            }
            if let Some(e) = archive.find_by_path_suffix("audio/service.ini")
                && let Some(raw) = archive.entry_bytes(&dat_bytes, e)
            {
                let svc = ServiceSfxIni::from_ini(&IniDoc::parse_bytes(raw));
                assert_eq!(svc.background.as_deref(), Some("Audio/Service/bg"));
                assert_eq!(svc.workshop_fx.len(), 5);
            }
            if let Some(e) = archive.find_by_path_suffix("audio/ingame.ini")
                && let Some(raw) = archive.entry_bytes(&dat_bytes, e)
            {
                let defs = IngameSoundDefs::from_ini(&IniDoc::parse_bytes(raw));
                assert_eq!(defs.defs.len(), 15);
                assert!(defs.get("EXHAUST").is_some());
                assert!(defs.get("GRAVEL").is_some());
            }
        }
    }

    #[test]
    fn ini_utf8_quoted_escaping_and_atomic_write_roundtrip() {
        let dir = std::env::temp_dir().join(format!("rbr_ini_atomic_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("controls.ini");
        let device = "Moza R9; \"Pro\" \\ 日本語";
        let payload = format!(
            "[AXIS::STEER]\ndevice = {} ; trailing comment\n",
            encode_ini_quoted(device)
        );
        write_atomic_bytes(&path, payload.as_bytes()).expect("atomic write");
        // Verify zero lingering temp files in target directory.
        let entries: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(Result::ok)
            .collect();
        assert_eq!(entries.len(), 1);
        let bytes = std::fs::read(&path).unwrap();
        let doc = IniDoc::parse_utf8_or_latin1(&bytes);
        let sec = doc.section("AXIS::STEER").expect("section");
        assert_eq!(sec.get_unescaped("device").as_deref(), Some(device));
        let _ = std::fs::remove_dir_all(&dir);

        // Audit B F-7: Legacy Windows quoted directory path ending in `\"` + inline `; comment`
        // closes cleanly while preserving modern `encode_ini_quoted` escaped quotes + semicolons.
        let legacy = "[CAR]\nTexturePath = \"Cars\\xsara\\Textures\\\" ; retail comment\n\
            Escaped = \"He said \\\"hi\\\" ; kept\" ; trailing\n";
        let ldoc = IniDoc::parse_str(legacy);
        let lsec = ldoc.section("CAR").expect("CAR");
        assert_eq!(
            lsec.get_unquoted("TexturePath"),
            Some("Cars\\xsara\\Textures\\")
        );
        assert_eq!(
            lsec.get_unescaped("Escaped").as_deref(),
            Some("He said \"hi\" ; kept")
        );

        // `IniDoc::merge_overlay`: overrides matched `(section, key)` case-insensitively while
        // preserving untouched base sections and keys.
        let base = IniDoc::parse_str(
            "[i_body]\nFaceBlock0_Shader = CarRim\nFaceBlock1_Shader = CarPaint1\n[Keep]\nA = 1\n",
        );
        let ov = IniDoc::parse_str("[I_BODY]\nfaceblock0_shader = CarTextureNoDirt\n[New]\nB = 2\n");
        let merged = base.merge_overlay(&ov);
        assert_eq!(merged.get("i_body", "FaceBlock0_Shader"), Some("CarTextureNoDirt"));
        assert_eq!(merged.get("i_body", "FaceBlock1_Shader"), Some("CarPaint1"));
        assert_eq!(merged.get("Keep", "A"), Some("1"));
        assert_eq!(merged.get("New", "B"), Some("2"));
        // Base remains untouched.
        assert_eq!(base.get("i_body", "FaceBlock0_Shader"), Some("CarRim"));
    }

    #[test]
    fn parses_superbowl_scale_and_shipped_pcflares_ini() {
        let doc = IniDoc::parse_str(
            "[41O_M_crisp_clear]\nSunDir = 0.5 -0.6 0.4\nSuperbowl_Scale = 12.5\n",
        );
        let presets = parse_track_settings_ini(&doc);
        assert_eq!(presets.len(), 1);
        assert!((presets[0].superbowl_scale - 12.5).abs() < 1e-6);

        // A1-O4-8: `PcFlaresConfig::default()` matches `HedgeHog3D.dll!0x10072c8e..0x100735e1`
        // compiled fallbacks (`Max Angle = 60`, `Max Dazzle = 0`, `Max Flare Alpha = 0`,
        // `Fade Speed = 0.5`, empty `flares` when `Misc/PCFlares.ini` is absent).
        let def_flares = PcFlaresConfig::default();
        assert_eq!(def_flares.flares.len(), 0);
        assert!((def_flares.max_angle_deg - 60.0).abs() < 1e-6);
        assert!((def_flares.max_dazzle - 0.0).abs() < 1e-6);
        assert!((def_flares.max_flare_alpha - 0.0).abs() < 1e-6);
        assert!((def_flares.fade_speed - 0.5).abs() < 1e-6);

        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("misc.rbz").is_file() {
            let loaded = PcFlaresConfig::load_from_game_root(&root);
            assert_eq!(loaded.flares.len(), 9);
            assert!((loaded.max_dazzle - 0.3).abs() < 1e-6);
            assert!((loaded.max_flare_alpha - 0.7).abs() < 1e-6);
            assert!((loaded.fade_speed - 2.0).abs() < 1e-6);
            assert_eq!(loaded.flares[0].texture, "sunflare02.dds");
            assert!(!loaded.flares[0].mirror_texture);
            assert!(loaded.flares[1].mirror_texture);
            assert_eq!(loaded.flares[0].size, 512.0);
            assert_eq!(loaded.flares[8].position, -0.2);
            assert_eq!(loaded.flares[6].alpha, 210);
            assert_eq!(loaded.flares[5].texture, "flare04.dds");
        }
    }

    #[test]
    fn parses_ngp_shift_delta_rpm_matching_ngp_ini_rules() {
        let d_pos = IniDoc::parse_str("[NGP]\ngearChangeIndicatorDeltaRPM = 150\n");
        assert!((parse_ngp_shift_delta_rpm(&d_pos) - 150.0).abs() < 1e-6);

        let d_zero = IniDoc::parse_str("[ngp]\ngearchangeindicatordeltarpm=0\n");
        assert!((parse_ngp_shift_delta_rpm(&d_zero) - 0.0).abs() < 1e-6);

        let d_neg = IniDoc::parse_str("[NGP]\ngearChangeIndicatorDeltaRPM = -5\n");
        assert!((parse_ngp_shift_delta_rpm(&d_neg) - DEFAULT_NGP_SHIFT_DELTA_RPM).abs() < 1e-6);

        let d_miss = IniDoc::parse_str("[Settings]\nXRes = 1280\n");
        assert!((parse_ngp_shift_delta_rpm(&d_miss) - DEFAULT_NGP_SHIFT_DELTA_RPM).abs() < 1e-6);
    }

    #[test]
    fn audit_c_m6_m10_track4_zero_padded_prefix_and_weather_fallback_updates_clouds_fog_shadow() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("Maps/TrackSettings.ini").is_file() {
            // M6: Rally School `track-4_E` must match `[04E_*]`, NEVER `[46E_*]`/`[41..46]`.
            let p4e = load_track_weather_preset(&root, "Maps/track-4_E", WeatherPresetKind::Clear, 0.0);
            assert!(
                p4e.section_name.to_ascii_lowercase().starts_with("04"),
                "track-4_E must select [04*], got [{}]",
                p4e.section_name
            );
            let p4m = load_track_weather_preset(&root, "Maps/track-4_M", WeatherPresetKind::Clear, 0.0);
            assert!(
                p4m.section_name.to_ascii_lowercase().starts_with("04"),
                "track-4_M must select [04*], got [{}]",
                p4m.section_name
            );

            // M10: `B`-key fallback to HeavySnow on a stage whose TrackSettings only provides Clear
            // must update `cloud_name`, `superbowl_fog_*`, and `car_shadow_alpha` instead of
            // keeping stale clear-sky values.
            let tmp = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../target/audit_c_m10_weather_fallback");
            let maps = tmp.join("Maps");
            let _ = std::fs::create_dir_all(&maps);
            let _ = std::fs::write(
                maps.join("TrackSettings999.ini"),
                "[999O_crisp_clear]\n\
                 SunDir = -0.5 -0.7 0.4\n\
                 CloudName = Us_clear02\n\
                 UseFog = false\n\
                 FogStart = 600\n\
                 FogEnd = 2400\n\
                 SuperbowlFogStart = 1000\n\
                 SuperbowlFogEnd = 4000\n\
                 Car_Shadow_Alpha = 0.35\n",
            );
            let p_snow =
                load_track_weather_preset(&tmp, "Maps/track-999_O", WeatherPresetKind::HeavySnow, 0.8);
            let _ = std::fs::remove_dir_all(&tmp);
            assert_eq!(p_snow.cloud_name.to_ascii_lowercase(), "us_precipitation");
            assert_eq!(p_snow.car_shadow_alpha, 0.0);
            assert!(
                p_snow.superbowl_fog_end <= 200.0,
                "fallback HeavySnow must tighten superbowl_fog_end, got {}",
                p_snow.superbowl_fog_end
            );
        }
    }

    #[test]
    fn pacenote_cameras_ini_roundtrip_and_precedence() {
        assert_eq!(BUILTIN_PACENOTE_CAMERAS.len(), 7);
        assert_eq!(BUILTIN_PACENOTE_CAMERAS[0].0, "CamBird");
        assert_eq!(BUILTIN_PACENOTE_CAMERAS[6].0, "CamCondor");

        // Verify section-aware default `showExterior` when omitted: false for Cam_internal/Cam_backseat,
        // true for Cam_bonnet/Cam_bonnet2/Cam_external.
        let base_doc = IniDoc::parse_bytes(
            b"[Cam_internal]\nFOV=1.20\nNear=0.11\nPos=-0.3 0.9 -0.5\nTarget=-0.3 0.8 -4.0\nUp=0 1 0\n\
              [Cam_backseat]\nFOV=1.15\nPos=0 0.9 0.4\nTarget=0 0.8 -3.0\n\
              [Cam_bonnet2]\nFOV=1.25\nPos=0 1.0 -1.2\nTarget=0 0.9 -5.0\n\
              [Cam_bonnet]\nFOV=1.30\nPos=0 0.6 -1.8\nTarget=0 0.5 -6.0\nshowExterior=0\n",
        );
        let base_car = parse_car_ini(&base_doc);
        assert!(!base_car.internal.unwrap().show_exterior);
        assert!(!base_car.backseat.unwrap().show_exterior);
        assert!(base_car.bonnet2.unwrap().show_exterior);
        assert!(!base_car.bonnet.unwrap().show_exterior);

        let tmp = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test_pacenote_cameras_ini");
        let _ = std::fs::remove_dir_all(&tmp);
        let saves = tmp.join("saves");
        let game = tmp.join("game");
        let _ = std::fs::create_dir_all(game.join("Plugins/Pacenote"));
        std::fs::write(
            game.join("Plugins/Pacenote/cameras.ini"),
            "[CamRecce]\nFOV=1.40\nNear=0.20\nPos=0 12 4\nTarget=0 1 -10\nUp=0 1 0\nshowExterior=1\n",
        )
        .unwrap();

        let mut ov = CarCameraOverrides::load_for_car(Some(&game), &saves, "XSARA");
        assert!(ov.custom_presets.get("CamBird").is_some());
        assert!(ov.custom_presets.get("CamRecce").is_some());

        // Global cockpit FOV override applies when per-car override is absent.
        let with_global = ov.apply_to_car_ini(&base_car, Some(1.305));
        assert!((with_global.internal.unwrap().fov_rad - 1.305).abs() < 1e-4);

        // Per-car override beats global cockpit FOV and round-trips through atomic INI save.
        let mut custom_int = base_car.internal.unwrap();
        custom_int.fov_rad = 1.45;
        custom_int.pos[2] -= 0.15;
        custom_int.show_exterior = true;
        ov.per_car.insert("Cam_internal".to_string(), custom_int);
        let saved_path = ov.save_per_car(&saves, "XSARA").expect("save per-car");
        assert!(saved_path.is_file());

        let reloaded = CarCameraOverrides::load_for_car(Some(&game), &saves, "XSARA");
        let effective = reloaded.apply_to_car_ini(&base_car, Some(1.305));
        let eff_int = effective.internal.unwrap();
        assert!((eff_int.fov_rad - 1.45).abs() < 1e-4);
        assert!((eff_int.pos[2] - (-0.65)).abs() < 1e-4);
        assert!(eff_int.show_exterior);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn ngp_head_gasket_durability_parsing() {
        let def_doc = IniDoc::parse_bytes(b"[NGP]\n");
        assert!((parse_ngp_head_gasket_durability(&def_doc) - 1.0).abs() < 1e-6);
        let d10 = IniDoc::parse_bytes(b"[NGP]\nheadGasketDurability = 10\n");
        assert!((parse_ngp_head_gasket_durability(&d10) - 10.0).abs() < 1e-6);
        let d_bad = IniDoc::parse_bytes(b"[NGP]\nheadGasketDurability = 0\n");
        assert!((parse_ngp_head_gasket_durability(&d_bad) - 1.0).abs() < 1e-6);
        // D2-6: C `atoi` truncation (`"1.9"` -> `1` -> `1.0`) and no `1000.0` upper cap.
        let d_frac = IniDoc::parse_bytes(b"[NGP]\nheadGasketDurability = 1.9\n");
        assert!((parse_ngp_head_gasket_durability(&d_frac) - 1.0).abs() < 1e-6);
        let d_big = IniDoc::parse_bytes(b"[NGP]\nheadGasketDurability = 2500\n");
        assert!((parse_ngp_head_gasket_durability(&d_big) - 2500.0).abs() < 1e-6);
    }

    #[test]
    fn ngp_skid_sound_thresholds_and_near_plane_substitution() {
        // D3-2: Omitted keys default to `100 / 100.0 = 1.0` (`NGP.dll!0x100f1510`).
        let empty = IniDoc::parse_bytes(b"[NGP]\n");
        assert_eq!(parse_ngp_skid_sound_thresholds(&empty), (1.0, 1.0));

        // Explicit percentages clamp to [10, 200] / 100.0 (`NGP!0x100f1510`).
        let custom = IniDoc::parse_bytes(
            b"[NGP]\ntarmacSkidSoundThreshold = 100\nskidSoundThreshold = 5\n",
        );
        assert_eq!(parse_ngp_skid_sound_thresholds(&custom), (1.0, 0.10));

        let high = IniDoc::parse_bytes(
            b"[NGP]\ntarmacSkidSoundThreshold = 350\nskidSoundThreshold = 150\n",
        );
        assert_eq!(parse_ngp_skid_sound_thresholds(&high), (2.0, 1.50));

        // D3-R2: C `atoi` semantics (`NGP.dll!0x100735f0`): suffix `"80%"` -> `0.80`,
        // present empty/non-numeric/sci (`""`, `"abc"`, `"1e2"`) -> `0` -> clamped `0.10`.
        let atoi_cases = IniDoc::parse_bytes(
            b"[NGP]\ntarmacSkidSoundThreshold = 80%\nskidSoundThreshold = abc\n",
        );
        assert_eq!(parse_ngp_skid_sound_thresholds(&atoi_cases), (0.80, 0.10));
        let atoi_sci_empty = IniDoc::parse_bytes(
            b"[NGP]\ntarmacSkidSoundThreshold = 1e2\nskidSoundThreshold =\n",
        );
        assert_eq!(
            parse_ngp_skid_sound_thresholds(&atoi_sci_empty),
            (0.10, 0.10)
        );

        // D3-1 / A1-O4-9: `CarCameraDef::effective_near` uses `HedgeHog3D.dll!0x10066dc8` `max(0.1)`
        // (no upper cap; NOT NGP's `.dls`-only `<= 0.01 -> 0.5` fix, which belongs in `rbr_formats::dls`).
        let cam_zero = CarCameraDef {
            fov_rad: 1.2,
            near: 0.0,
            pos: [0.0; 3],
            target: [0.0, 0.0, -3.0],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        };
        assert!((cam_zero.effective_near() - 0.1).abs() < 1e-6);
        let cam_small = CarCameraDef { near: 0.0831, ..cam_zero };
        assert!((cam_small.effective_near() - 0.1).abs() < 1e-6);
    }

    #[test]
    fn car_shader_base_ini_defaults_and_cook_torrance_m_unclamped_to_35() {
        let def = CarShaderMaterialParams::default();
        assert!((def.kf - 1.0).abs() < 1e-6);
        assert!((def.fresnel_max - 1.0).abs() < 1e-6);
        assert!((def.fresnel_power - 3.0).abs() < 1e-6);
        assert!((def.cook_torrance_b - 1.3).abs() < 1e-6);
        assert!((def.cook_torrance_ks - 0.55).abs() < 1e-6);
        assert!((def.cook_torrance_m - 35.0).abs() < 1e-6);

        // Partial section inherits retail `0x1007b55d` defaults & preserves `CookTorranceM=35.0`.
        let doc = IniDoc::parse_bytes(b"[CarPaint]\nKa = 1.1\nCookTorranceM = 35.0\n");
        let parsed = parse_car_shader_settings(&doc);
        let p = parsed.lookup("CarPaint").unwrap();
        assert!((p.ka - 1.1).abs() < 1e-6);
        assert!((p.cook_torrance_m - 35.0).abs() < 1e-5);
        assert!((p.cook_torrance_b - 1.3).abs() < 1e-5);
        assert!((p.kf - 1.0).abs() < 1e-5);
    }

    #[test]
    fn parses_ngp_ini_settings_and_car_engine_and_antenna_points() {
        let def = NgpIniSettings::default();
        assert!(def.effective_high_quality_env_cubemap());
        assert!(def.effective_vsync());
        assert_eq!(def.ffb_rate_hz, 1000);

        // Audit E (`E4-H1`): With default `fixVSync=1`, omitted `vSyncActive` defaults to `true`
        // even when `[Settings] WaitRetrace=false`; with `fixVSync=0`, omitted `WaitRetrace`
        // defaults to vanilla RBR's `false` (`RBR!0x0044cccc`).
        let ngp_vsync_default = parse_ngp_ini_settings(&IniDoc::parse_str(
            "[Settings]\nWaitRetrace = false\n[NGP]\nfixVSync = 1\n",
        ));
        assert!(ngp_vsync_default.effective_vsync());
        let vanilla_vsync_default =
            parse_ngp_ini_settings(&IniDoc::parse_str("[NGP]\nfixVSync = 0\n"));
        assert!(!vanilla_vsync_default.effective_vsync());
        let vanilla_vsync_on = parse_ngp_ini_settings(&IniDoc::parse_str(
            "[Settings]\nWaitRetrace = true\n[NGP]\nfixVSync = 0\n",
        ));
        assert!(vanilla_vsync_on.effective_vsync());

        let doc = IniDoc::parse_str(
            r#"
[Settings]
ConstantForceMultiplier = 60
WaitRetrace = false

[NGP]
ForceFeedbackSensitivityTarmac = 145
ForceFeedbackSensitivityGravel = 85
ForceFeedbackSensitivitySnow = 115
ForceFeedbackSensitivityTarmac_Car3 = 210
ffbDeadZone = 0.08
ffbDeadZoneThreshold = 0.12
ffbRate = 500
inputRate = 400
fixAspectRatio = false
highQualityCubicEnvironmentMaps = true
fixVSync = true
vSyncActive = false
"#,
        );
        let ngp = parse_ngp_ini_settings(&doc);
        assert!((ngp.ffb_sensitivity_tarmac - 145.0).abs() < 1e-4);
        assert!((ngp.ffb_sensitivity_gravel - 85.0).abs() < 1e-4);
        assert!((ngp.ffb_sensitivity_snow - 115.0).abs() < 1e-4);
        assert!((ngp.ffb_sensitivity_tarmac_car[3] - 210.0).abs() < 1e-4);
        assert!((ngp.ffb_deadzone - 0.08).abs() < 1e-5);
        assert!((ngp.ffb_deadzone_threshold - 0.12).abs() < 1e-5);
        assert_eq!(ngp.ffb_rate_hz, 500);
        assert_eq!(ngp.input_rate_hz, 400);
        assert_eq!(ngp.constant_force_invert, Some(true));
        // `NGP!0x100f1e90`: `fixAspectRatio=false` gates `highQualityCubicEnvironmentMaps`.
        assert!(!ngp.effective_high_quality_env_cubemap());
        assert!(!ngp.effective_vsync());
        assert!(!ngp.ngp_disable_colx);

        let colx_off_doc = IniDoc::parse_str("[NGP]\nXXX = 1\n");
        assert!(parse_ngp_ini_settings(&colx_off_doc).ngp_disable_colx);

        // Car INI `[Point_engine]` and `[Point_antenna_01..08]` (2 chains of 4).
        let car_doc = IniDoc::parse_str(
            r#"
[Point_engine]
Pos = 0.0 0.65 -1.45

[Point_antenna_01]
Pos = 0.12 1.40 -0.20
[Point_antenna_02]
Pos = 0.12 1.60 -0.25
[Point_antenna_03]
Pos = 0.12 1.80 -0.30
[Point_antenna_04]
Pos = 0.12 2.00 -0.35
[Point_antenna_05]
Pos = -0.12 1.40 -0.20
[Point_antenna_06]
Pos = -0.12 1.60 -0.25
[Point_antenna_07]
Pos = -0.12 1.80 -0.30
[Point_antenna_08]
Pos = -0.12 2.00 -0.35
"#,
        );
        let car = parse_car_ini(&car_doc);
        assert_eq!(car.engine_point, Some([0.0, 0.65, -1.45]));
        assert_eq!(car.antenna_chains.len(), 2);
        assert_eq!(car.antenna_chains[0][0], [0.12, 1.40, -0.20]);
        assert_eq!(car.antenna_chains[1][3], [-0.12, 2.00, -0.35]);
    }

    #[test]
    fn stage1b2_m2_track_settings_norain_and_four_part_overcast() {
        let synth = IniDoc::parse_str(
            r#"
[20O_N_norain_lightcloud]
AmbientRed = 0.5
[41O_M_lightrain_heavycloud]
AmbientRed = 0.4
[20O_E_heavyrain_heavycloud]
AmbientRed = 0.3
[69S_E_nosnow_heavycloud]
AmbientRed = 0.5
[04E_crisp_clear]
AmbientRed = 0.6
"#,
        );
        let entries = parse_track_settings_weather(&synth);
        let norain = entries
            .iter()
            .find(|e| e.section.eq_ignore_ascii_case("20O_N_norain_lightcloud"))
            .expect("20O_N_norain_lightcloud");
        assert_eq!(norain.map_id, 20);
        assert_eq!(norain.tint_set, "o");
        assert_eq!(norain.time_of_day, "noon");
        assert_eq!(norain.conditions, "norain");
        assert_eq!(norain.sky, "lightcloud");
        assert_eq!(norain.road_wetness, RoadWetness::Dry);

        let lightrain = entries
            .iter()
            .find(|e| e.section.eq_ignore_ascii_case("41O_M_lightrain_heavycloud"))
            .expect("41O_M_lightrain_heavycloud");
        assert_eq!(lightrain.tint_set, "o");
        assert_eq!(lightrain.time_of_day, "morning");
        assert_eq!(lightrain.conditions, "lightrain");
        assert_eq!(lightrain.sky, "heavycloud");
        assert_eq!(lightrain.road_wetness, RoadWetness::Damp);

        let heavyrain = entries
            .iter()
            .find(|e| e.section.eq_ignore_ascii_case("20O_E_heavyrain_heavycloud"))
            .expect("20O_E_heavyrain_heavycloud");
        assert_eq!(heavyrain.road_wetness, RoadWetness::Wet);

        let nosnow = entries
            .iter()
            .find(|e| e.section.eq_ignore_ascii_case("69S_E_nosnow_heavycloud"))
            .expect("69S_E_nosnow_heavycloud");
        assert_eq!(nosnow.tint_set, "s");
        assert_eq!(nosnow.time_of_day, "evening");
        assert_eq!(nosnow.conditions, "nosnow");
        assert_eq!(nosnow.sky, "heavycloud");
        assert_eq!(nosnow.road_wetness, RoadWetness::Dry);

        let crisp = entries
            .iter()
            .find(|e| e.section.eq_ignore_ascii_case("04E_crisp_clear"))
            .expect("04E_crisp_clear");
        assert_eq!(crisp.tint_set, "e");
        assert_eq!(crisp.time_of_day, "evening");
        assert_eq!(crisp.conditions, "crisp");
        assert_eq!(crisp.sky, "clear");
        assert_eq!(crisp.road_wetness, RoadWetness::Dry);

        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps/TrackSettings.ini");
        if path.exists() {
            let bytes = std::fs::read(&path).expect("read TrackSettings.ini");
            let doc = IniDoc::parse_bytes(&bytes);
            let parsed = parse_track_settings_weather(&doc);
            let norain_secs: Vec<_> = parsed
                .iter()
                .filter(|e| e.section.to_ascii_lowercase().contains("norain"))
                .collect();
            assert_eq!(norain_secs.len(), 42);
            for e in norain_secs {
                assert_eq!(
                    e.road_wetness,
                    RoadWetness::Dry,
                    "shipped section {} must be Dry, got {:?}",
                    e.section,
                    e.road_wetness
                );
            }
        }
    }

    #[test]
    fn stage1b2_l4_l5_l6_ghost_ingame_and_ngp_shift_delta_parity() {
        // L4: `HedgeHog3D.dll!0x1007ecb0` defaults Ambient to [0.5, 0.5, 0.5],
        // replaces FadeDistance == 0.0 with 1.0, and does not clamp 0.5 up to 1.0.
        let empty = IniDoc::parse_str("");
        let def_ghost = parse_ghost_car_settings(&empty);
        assert_eq!(def_ghost.ambient, [0.5, 0.5, 0.5]);
        let zero_fd = parse_ghost_car_settings(&IniDoc::parse_str("[Settings]\nFadeDistance = 0\n"));
        assert!((zero_fd.fade_distance - 1.0).abs() < 1e-6);
        let half_fd =
            parse_ghost_car_settings(&IniDoc::parse_str("[Settings]\nFadeDistance = 0.5\n"));
        assert!((half_fd.fade_distance - 0.5).abs() < 1e-6);

        // L5: `RBR!0x004d48e0` defaults all 4 IngameSoundDef keys to 0.0 unclamped.
        let defs = IngameSoundDefs::from_ini(&IniDoc::parse_str("[SOUNDDEF::EXHAUST]\nVolume = 2.5\n"));
        let exh = defs.get("exhaust").expect("exhaust");
        assert!((exh.volume - 2.5).abs() < 1e-6);
        assert_eq!(exh.outside_volume, 0.0);
        assert_eq!(exh.min_distance, 0.0);
        assert_eq!(exh.max_distance, 0.0);

        // L6: `NGP.dll!0x100f0820` uses C `atoi` (< 0 -> 200.0) with no 5000.0 upper clamp.
        assert!(
            (parse_ngp_shift_delta_rpm(&IniDoc::parse_str(
                "[NGP]\ngearChangeIndicatorDeltaRPM = 150rpm\n"
            )) - 150.0)
                .abs()
                < 1e-6
        );
        assert!(
            (parse_ngp_shift_delta_rpm(&IniDoc::parse_str(
                "[NGP]\ngearChangeIndicatorDeltaRPM = abc\n"
            )) - 0.0)
                .abs()
                < 1e-6
        );
        assert!(
            (parse_ngp_shift_delta_rpm(&IniDoc::parse_str(
                "[NGP]\ngearChangeIndicatorDeltaRPM = 6000\n"
            )) - 6000.0)
                .abs()
                < 1e-6
        );
    }

    #[test]
    fn stage1b3_l3_car_ini_parses_unbounded_antenna_chains() {
        let mut ini = String::new();
        for idx in 1..=20 {
            ini.push_str(&format!("[Point_antenna_{idx:02}]\nPos = 0.0 {idx}.0 0.0\n"));
        }
        let doc = IniDoc::parse_str(&ini);
        let parsed = parse_car_ini(&doc);
        assert_eq!(
            parsed.antenna_chains.len(),
            5,
            "L3: HedgeHog3D!0x10018b00 parses all consecutive 4-node Point_antenna_%02d chains without a 4-chain cap"
        );
    }

    #[test]
    fn stage1d_b3_rbr_ini_settings_strict_bool_low_quality_and_lod_cutoffs() {
        // Retail `0x00411670` strictly accepts "true"/"false" (NOT "1"/"0").
        let doc = IniDoc::parse_str(
            "[Settings]\n\
             RunDiagnose = true\n\
             RunStartup = false\n\
             RunIntro = 0\n\
             Fullscreen = 1\n\
             ShowFPS = true\n\
             EnableFilters = true\n\
             RenderQuality = low\n\
             UseCubicEnvironmentMaps = true\n\
             ParticleQuality = off\n\
             XRes = 1920\n\
             YRes = 1080\n",
        );
        let s = parse_rbr_ini_settings(&doc);
        assert!(s.run_diagnose);
        assert!(!s.run_startup);
        assert!(s.run_intro, "strict CIniFile::GetBool ignores '0' and keeps default true");
        assert!(!s.fullscreen, "strict CIniFile::GetBool ignores '1' and keeps default false");
        assert!(s.show_fps);
        assert!(s.enable_filters);
        assert_eq!(s.render_quality, RenderQualityPreset::Low);
        assert!(
            !s.use_cubic_env_maps,
            "RBR!0x0044fa30 forcibly disables UseCubicEnvironmentMaps when RenderQuality == low"
        );
        assert_eq!(s.particle_quality, ParticleQualityPreset::Off);
        assert!(!s.particle_quality.particles_enabled());
        assert_eq!(s.x_res, 1920);
        assert_eq!(s.y_res, 1080);

        // Verify exact HedgeHog3D.dll LOD cutoffs & 21-map extended draw distance table.
        assert!(is_extended_draw_distance_map(4));
        assert!(is_extended_draw_distance_map(72));
        assert!(is_extended_draw_distance_map(89));
        assert!(!is_extended_draw_distance_map(41));
        assert_eq!(EXTENDED_DRAW_DISTANCE_MAPS.len(), 21);

        let hi_std = RenderQualityPreset::High.lod_cutoffs(false, false);
        assert_eq!(hi_std.interactive_obj_m, 250.0);
        assert_eq!(hi_std.objblock_primary_m, 1500.0);
        assert_eq!(hi_std.geom_high_lod_m, 600.0);
        assert!(!hi_std.skip_detail_objblocks);

        let hi_ext = RenderQualityPreset::High.lod_cutoffs(true, false);
        assert_eq!(hi_ext.interactive_obj_m, 1000.0);

        let lo_std = RenderQualityPreset::Low.lod_cutoffs(false, false);
        assert_eq!(lo_std.interactive_obj_m, 60.0);
        assert_eq!(lo_std.objblock_primary_m, 0.0);
        assert_eq!(lo_std.objblock_detail_m, 300.0);
        assert_eq!(lo_std.geom_high_lod_m, 200.0);
        assert!(lo_std.skip_detail_objblocks);

        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("RichardBurnsRally.ini").is_file() {
            let shipped = load_rbr_ini_settings(&root);
            assert!(shipped.x_res >= 640 && shipped.y_res >= 480);
        }
    }

    #[test]
    fn bundle3_audit_0x0048aa10_lateral_slip_attenuates_filter_speed() {
        // Straight forward at 30 m/s -> unattenuated 30 m/s.
        let straight = InputFilterChannelConfig::slip_attenuated_speed(30.0, 0.0, 30.0);
        assert!((straight - 30.0).abs() < 1e-4);

        // Reversing -> 0.0 m/s (`0x0048aab3`).
        assert_eq!(InputFilterChannelConfig::slip_attenuated_speed(10.0, 0.0, -10.0), 0.0);

        // Stationary -> 0.0 m/s (`0x0048aa7b`).
        assert_eq!(InputFilterChannelConfig::slip_attenuated_speed(0.005, 0.0, 0.005), 0.0);

        // 60 deg drift (`vx / |v| == sin(60°)`) -> 0.0 m/s (zero steering damping during big drift!).
        let vx_60 = 30.0 * std::f32::consts::FRAC_PI_3.sin();
        let vy_60 = 30.0 * std::f32::consts::FRAC_PI_3.cos();
        assert!(
            InputFilterChannelConfig::slip_attenuated_speed(30.0, vx_60, vy_60) < 1e-4,
            "0x0048aa10: 60 deg slip angle must zero effective filter speed"
        );

        // 30 deg drift (`sin(30°)/sin(60°) = 0.5 / 0.8660254 = 0.57735`) -> ~42.3% effective speed.
        let vx_30 = 30.0 * (std::f32::consts::FRAC_PI_6).sin();
        let vy_30 = 30.0 * (std::f32::consts::FRAC_PI_6).cos();
        let eff_30 = InputFilterChannelConfig::slip_attenuated_speed(30.0, vx_30, vy_30);
        assert!((eff_30 - 30.0 * (1.0 - 0.5 / std::f32::consts::FRAC_PI_3.sin())).abs() < 1e-3);
    }

    #[test]
    fn bundle4_tracks_surface_override_carinfo_weather_wind_part2d_and_ps_ini() {
        // 1. NGP `Tracks.ini Surface` polarity (`ngp_dll:0x100d1280`: 0=Tarmac(1), 1=Gravel(0), 2=Snow(2), 99=fallback).
        assert_eq!(ngp_resolve_stage_surface_code(20, Some(0)), 1); // Britain gravel overridden to Tarmac
        assert_eq!(ngp_resolve_stage_surface_code(41, Some(1)), 0); // France tarmac overridden to Gravel
        assert_eq!(ngp_resolve_stage_surface_code(20, Some(2)), 2); // Overridden to Snow
        assert_eq!(ngp_resolve_stage_surface_code(10, Some(99)), 2); // Fallback -> Snow
        assert_eq!(ngp_resolve_stage_surface_code(41, Some(99)), 1); // Fallback -> Tarmac
        assert_eq!(ngp_resolve_stage_surface_code(20, None), 0); // Fallback -> Gravel
        assert_eq!(ngp_resolve_stage_surface_code(94, None), 0); // Retail NGP 10..=86 switch -> Gravel
        assert_eq!(ngp_resolve_stage_surface_code(94, Some(0)), 1); // Explicit Tracks.ini Tarmac override
        assert_eq!(ngp_surface_hint_from_tracks_ini(Some(0)), Some("TARMAC"));
        assert_eq!(ngp_surface_hint_from_tracks_ini(Some(1)), Some("GRAVEL"));
        assert_eq!(ngp_surface_hint_from_tracks_ini(Some(2)), Some("SNOW"));
        assert_eq!(ngp_surface_hint_from_tracks_ini(Some(99)), None);

        let doc = IniDoc::parse_str("[Map20]\nTrackName=Maps\\track-20\nSurface=0\n[Map41]\nTrackName=Maps\\track-41\nSurface=1\n");
        let entries = parse_tracks_ini(&doc);
        assert_eq!(entries[0].surface, Some(0));
        assert_eq!(entries[1].surface, Some(1));

        // 2. Shipped `misc.rbz` assets (`carinfo.ini`, `track_w.ini`, `nice_w.ini`, `bad_w.ini`, `particletextures.ini`, `Part2D.ini`).
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let misc = root.join("misc.rbz");
        if misc.is_file() {
            let carinfo_txt = decode_latin1(&crate::vfs::read_rbz_entry(&misc, "Misc/carinfo.ini").unwrap());
            let cars = parse_retail_carinfo_ini(&carinfo_txt).expect("parse carinfo.ini");
            assert_eq!(cars.len(), 8);
            assert_eq!(cars[0].cc, 1998);
            assert_eq!(cars[0].bhp, 300);
            assert_eq!(cars[0].suspension_key, "C0STRUTS");
            assert!(!cars[0].is_flat_engine());
            assert_eq!(cars[5].cylinders_raw, 14);
            assert!(cars[5].is_flat_engine());
            assert_eq!(cars[5].cylinder_count(), 4);
            assert_eq!(cars[5].tyre_brand, 1);
            assert_eq!(cars[5].torque_nm, 600);
            assert_eq!(cars[7].bhp, 280);
            assert_eq!(cars[7].bhp_rpm, 6400);

            let tw = crate::vfs::read_rbz_entry(&misc, "Misc/track_w.ini").unwrap();
            let w10 = parse_track_wind_ini(&tw, 10).expect("Track10 wind");
            assert!((w10.wind_base_phys[0] - 10.0).abs() < 1e-4);
            assert!((w10.wind_period_s - 1.0).abs() < 1e-4);
            assert!((w10.rain_emitter.fall_height_m - 7.0).abs() < 1e-4);
            assert!((w10.rain2_emitter.fall_height_m - 13.0).abs() < 1e-4);
            assert!((w10.snow_emitter.fall_height_m - 12.0).abs() < 1e-4);
            assert!((w10.snow2_emitter.fall_height_m - 13.0).abs() < 1e-4);
            assert!((w10.snow2_emitter.forward_dist_m - 0.5).abs() < 1e-4);

            let nice = parse_weather_pool_ini(&crate::vfs::read_rbz_entry(&misc, "Misc/nice_w.ini").unwrap());
            let bad = parse_weather_pool_ini(&crate::vfs::read_rbz_entry(&misc, "Misc/bad_w.ini").unwrap());
            assert_eq!(nice.indices.len(), 59);
            assert_eq!(bad.indices.len(), 59);
            let nice_t10 = nice.find_for_track(10).expect("nice row for Track 10");
            assert_eq!(nice_t10.weather, 1); // hazy
            let bad_t10 = bad.find_for_track(10).expect("bad row for Track 10");
            assert_eq!(bad_t10.weather, 6); // lightsnow
            assert_eq!(bad_t10.initial_precip(), 50.0);

            let ptex = parse_particle_textures_ini(
                &crate::vfs::read_rbz_entry(&misc, "Misc/particletextures.ini").unwrap(),
            );
            assert_eq!(ptex.dds_names.len(), 61);
            assert_eq!(ptex.dds_names[0], "ar_smoke_a.dds");

            let p2d = parse_part2d_ini(&crate::vfs::read_rbz_entry(&misc, "Misc/Part2D.ini").unwrap());
            assert!((p2d.min_car_speed_mps - 25.0 * 0.277_778).abs() < 1e-3);
            assert_eq!(p2d.channels[0].buffer_size, 150);
            assert_eq!(p2d.channels[10].buffer_size, 1); // Slot 10 = RainBackground (`RBR!0x005f8179`)
            assert_eq!(p2d.channels[11].buffer_size, 8);
            assert!((p2d.bug_splash_palette[1][0] - 116.0 / 255.0).abs() < 1e-4);
            assert!((p2d.bug_splash_palette[3][2] - 76.0 / 255.0).abs() < 1e-4);
        }

        // 3. All 14 shipped `Maps/PS_*.ini` files parse skidmarks, aliases, emitters, signal handlers, and fake smoke.
        let maps = root.join("Maps");
        if maps.is_dir() {
            let mut ps_count = 0usize;
            for entry in std::fs::read_dir(&maps).unwrap().flatten() {
                let p = entry.path();
                let name = p.file_name().and_then(|n| n.to_str()).unwrap_or("");
                if name.starts_with("PS_") && name.ends_with(".ini") {
                    let ps = parse_particle_system_ini(&std::fs::read(&p).unwrap());
                    assert!(!ps.emitters.is_empty(), "{name}: expected emitters");
                    if !name.contains("_LOW") {
                        assert!(!ps.skidmarks.is_empty(), "{name}: expected skidmarks");
                    }
                    assert!(!ps.signal_handlers.is_empty(), "{name}: expected signal handlers");
                    ps_count += 1;
                }
            }
            assert!(ps_count >= 12, "expected shipped PS_*.ini files, got {ps_count}");
            let arctic = parse_particle_system_ini(&std::fs::read(maps.join("PS_Arctic.ini")).unwrap());
            assert_eq!(arctic.fake_smoke_handlers.len(), 1);
            assert_eq!(arctic.fake_smoke_handlers[0].material_id, 103);
            assert_eq!(
                arctic.emitters.len(),
                19,
                "PS_Arctic.ini float force types ('1.0') must not desync ; Emittors"
            );
            let british = parse_particle_system_ini(&std::fs::read(maps.join("PS_British.ini")).unwrap());
            assert_eq!(
                british.emitters.len(),
                60,
                "PS_British.ini float force types ('1.4'/'1.6') must not desync ; Emittors"
            );
            assert_eq!(british.emitter_classes.len(), 60);
            assert_eq!(british.damping_signal_handlers.len(), 4);
            assert_eq!(british.damping_signal_handlers[0].material_id, 168);
            assert!((british.damping_signal_handlers[0].penetration_mod - 64.0).abs() < 1e-4);

            // Phase 2 `0x005dffd0` + `0x005dfb50`: verify all 6 newly parsed sections on `PS_Australia.ini` & `PS_Arctic.ini`.
            let au = parse_particle_system_ini(&std::fs::read(maps.join("PS_Australia.ini")).unwrap());
            assert_eq!(au.particle_classes.len(), 20);
            assert_eq!(au.emitter_classes.len(), 20);
            assert_eq!(au.particle_classes[0].name, "au_gravelspray_particleclass");
            assert_eq!(au.particle_classes[0].sprite_id, 5);
            assert!((au.particle_classes[0].color.start_rgba[0] - 0.95).abs() < 1e-4);
            assert!((au.particle_classes[0].color.im_color_setin - 0.1).abs() < 1e-4);
            assert!((au.particle_classes[0].color.end_rgba[2] - 0.76).abs() < 1e-4);
            assert_eq!(au.particle_classes[3].name, "g_fire_particleclass");
            assert!(au.particle_classes[3].blend_add);
            // `; Material Aliases` (52 entries) is distinct from `; Skidmark Aliases` (44 entries):
            // material 137 aliases to 113 for tire spray signal handlers while staying 137 in skidmarks!
            assert_eq!(au.material_alias_lut[137], 113);
            assert_eq!(au.skidmark_alias_lut[137], 137);
            assert!(au.particle_class_for_emitter("au_tirespray_b_emitter").is_some());
            assert!(
                (au.particle_class_for_emitter("au_tirespray_b_emitter").unwrap().weight - 0.41).abs()
                    < 1e-4
            );
            assert_eq!(arctic.particles_3d.len(), 1);
            assert!((arctic.particles_3d[0].restitution - 0.35).abs() < 1e-4);
            assert!((arctic.particles_3d[0].collision_radius - 0.03).abs() < 1e-5);
        }

        // Retail precip box tiers (`0x005dffd0` -> `0x005daa90`).
        assert!(retail_precip_box_tiers(false, 0.0, true).is_empty());
        let rain_hi = retail_precip_box_tiers(false, 80.0, true);
        assert_eq!(rain_hi.len(), 2);
        assert_eq!(rain_hi[0].count, 1000);
        assert_eq!(rain_hi[0].box_span_m, 15.0);
        assert_eq!(rain_hi[1].count, 100);
        let snow_hi = retail_precip_box_tiers(true, 80.0, true);
        assert_eq!(snow_hi.len(), 3);
        assert_eq!(snow_hi[1].particle_class, "g_snow2_particleclass");
        assert_eq!(retail_precip_box_tiers(true, 50.0, true).len(), 2);
    }

    #[test]
    fn outer_r1_a1_track_weather_preset_preserves_stage_on_shared_tracksettings() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_a1_o1_5_weather_{}",
            std::process::id()
        ));
        let maps = tmp.join("Maps");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&maps).unwrap();
        std::fs::write(
            maps.join("TrackSettings.ini"),
            r#"
[04O_M_heavyrain_heavycloud]
SunDir = 0.1 0.2 0.3
Ambient = 0.2 0.2 0.2

[72M_crisp_clear]
SunDir = 0.8 0.5 0.1
Ambient = 0.7 0.7 0.7
"#,
        )
        .unwrap();
        let preset = load_track_weather_preset(&tmp, "track-72_M", WeatherPresetKind::HeavyRain, 1.0);
        assert!(
            preset.section_name.eq_ignore_ascii_case("72M_crisp_clear"),
            "stage 72 must preserve its own SunDir/lighting section instead of stealing 04O_M_heavyrain_heavycloud, got {}",
            preset.section_name
        );
        assert!((preset.sun_dir[0] - 0.8).abs() < 1e-4);
        assert_eq!(preset.kind, WeatherPresetKind::HeavyRain);
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn outer_r1_a1_ngp_bool_strict_one_telemetry_keys_and_audio_eq_defaults() {
        // A1-O1-6: NGP.dll!0x1006df30 uses `atoi == 1` (so `2` and `-1` evaluate to `false`).
        let ngp_doc = IniDoc::parse_str(
            r#"
[NGP]
fixVSync = 2
centerMenu = -1
fixAspectRatio = 1
telemetryRecording = 1
telemetryTics = 6
udpTelemetry = 1
udpTelemetryEndpoints = 192.168.1.50:7000, 127.0.0.1:6777
"#,
        );
        let ngp = parse_ngp_ini_settings(&ngp_doc);
        assert!(!ngp.fix_vsync, "fixVSync=2 must be false per NGP!0x1006df30");
        assert!(!ngp.center_menu, "centerMenu=-1 must be false per NGP!0x1006df30");
        assert!(ngp.fix_aspect_ratio);
        assert!(ngp.telemetry_recording);
        assert_eq!(ngp.telemetry_tics, 6);
        assert!(ngp.udp_telemetry);
        assert_eq!(
            ngp.udp_telemetry_endpoints.as_deref(),
            Some(&[("192.168.1.50".to_string(), 7000), ("127.0.0.1".to_string(), 6777)][..])
        );

        // A1-O1-7: missing [EQ_*::CAR*] keys default to 1.0f (`0x3f800000`) and parsed floats are unclamped.
        let eq_doc = IniDoc::parse_str("[EQ_NOLOAD::CAR1]\n31Hz=15.5\n");
        let audio = AudioIniConfig::from_ini(&eq_doc);
        assert!((audio.eq_noload[0][0] - 15.5).abs() < 1e-5, "unclamped EQ float");
        assert!((audio.eq_noload[0][1] - 1.0).abs() < 1e-5, "missing EQ key defaults to 1.0f");
        assert!((audio.eq_fullload[3][5] - 1.0).abs() < 1e-5, "missing EQ section defaults to 1.0f");
    }

    #[test]
    fn outer_r4_a1_parser_clamps_and_compiled_defaults_match_binaries() {
        // A1-O4-1: RBRHUD Rotating gauge rotationSpeed / springConstant / dampingRatio unclamped.
        let hud_ini = "[main]\ntexture = base.dds\nremapped = live.dds\natlas = atlas.ini\n\
            [gearboxtemp]\ntype = rotating\ndata = gearboxtemp\ntexture = needle.dds\n\
            rotationspeed = 0.02\nspringconstant = 0.005\ndampingratio = -0.1\n";
        let layout = crate::rbrhud::RbrHudGaugeConfig::parse(hud_ini).expect("parse RBRHUD gauge");
        let crate::rbrhud::RbrHudDrawableKind::Rotating {
            rotation_speed,
            spring_constant,
            damping_ratio,
            ..
        } = &layout.drawables[0].kind
        else {
            panic!("expected Rotating drawable");
        };
        assert!((rotation_speed - 0.02).abs() < 1e-6);
        assert!((spring_constant - 0.005).abs() < 1e-6);
        assert!((damping_ratio - (-0.1)).abs() < 1e-6);

        // A1-O4-2 / A1-R4-2: CookTorranceM = 0 preserved verbatim (not clamped to 0.001) & all
        // shader settings stored unclamped (> 32.0, < 0.0, > 128.0) per `HedgeHog3D.dll!0x1007b5db..0x1007b7ce`.
        let sh_doc = IniDoc::parse_str(
            "[CarPaintInt]\nCookTorranceM = 0\n\
             [CarPaint]\nCookTorranceM = 200.0\nKa = 41.0\nKd = 42.0\nKf = 43.0\n\
             CookTorranceB = 44.0\nCookTorranceKs = 45.0\nFresnelMin = -0.5\n\
             FresnelMax = 46.0\nFresnelPower = 40.0\n",
        );
        let sh = parse_car_shader_settings(&sh_doc);
        assert_eq!(sh.materials.get("carpaintint").unwrap().cook_torrance_m, 0.0);
        let cp = sh.materials.get("carpaint").unwrap();
        assert_eq!(cp.cook_torrance_m, 200.0);
        assert_eq!(cp.ka, 41.0);
        assert_eq!(cp.kd, 42.0);
        assert_eq!(cp.kf, 43.0);
        assert_eq!(cp.cook_torrance_b, 44.0);
        assert_eq!(cp.cook_torrance_ks, 45.0);
        assert_eq!(cp.fresnel_min, -0.5);
        assert_eq!(cp.fresnel_max, 46.0);
        assert_eq!(cp.fresnel_power, 40.0);

        // A1-O4-3: [LightN] Size = 0 preserved, missing Size -> 1.0, Texture / Fade In/Out Time parsed.
        let car_doc = IniDoc::parse_str(
            "[Point_light_lf]\nPos = 0.5 2.0 0.5\nNormal = 0 1 0\n\
             [Point_light_rf]\nPos = -0.5 2.0 0.5\nNormal = 0 1 0\n",
        );
        let car_ini = parse_car_ini(&car_doc);
        let set_doc = IniDoc::parse_str(
            "[Light0]\nId = 0\nCar Part = Point_light_lf\nSize = 0\nTexture = Light2.dds\n\
             Fade In Time = 0.25\nFade Out Time = 0.5\nRed = NaN\nGreen = 128\nBlue = 300\n\
             [Light1]\nId = 1\nCar Part = Point_light_rf\n",
        );
        let flares = car_ini.resolve_light_flares(Some(&set_doc));
        assert_eq!(flares.len(), 2);
        assert_eq!(flares[0].size, 0.0);
        assert_eq!(flares[0].color_rgb[0], 1.0, "NaN Red must fall back to 255 -> 1.0");
        assert!((flares[0].color_rgb[1] - 128.0 / 255.0).abs() < 1e-6);
        assert!(
            (flares[0].color_rgb[2] - 44.0 / 255.0).abs() < 1e-6,
            "Blue = 300 must wrap low byte (300 & 0xff = 44) per HedgeHog3D!0x100173c6, got {}",
            flares[0].color_rgb[2]
        );
        assert_eq!(flares[0].texture, "Light2.dds");
        assert!((flares[0].fade_in_time_s - 0.25).abs() < 1e-6);
        assert!((flares[0].fade_out_time_s - 0.5).abs() < 1e-6);
        assert_eq!(flares[1].size, 1.0);
        assert_eq!(flares[1].texture, "Light.tga");
        assert_eq!(flares[1].fade_in_time_s, 1.0);
        assert_eq!(flares[1].fade_out_time_s, 1.0);

        // A1-O4-4: Minimal SunDir-only TrackSettings section gets HedgeHog3D compiled defaults.
        let ts_doc = IniDoc::parse_str("[5O_N_norain_lightcloud]\nSunDir = -0.36 -0.80 0.48\n");
        let ts = parse_track_settings_ini(&ts_doc);
        assert_eq!(ts.len(), 1);
        assert_eq!(ts[0].car_ambient_lighting, 1.0);
        assert_eq!(ts[0].car_diffuse_lighting, 1.0);
        assert!(!ts[0].use_fog);
        assert_eq!(ts[0].fog_end, 1000.0);
        assert!((ts[0].skybox_scale - 30.6).abs() < 1e-5);
        assert!((ts[0].superbowl_scale - 0.8).abs() < 1e-5);
        assert!((ts[0].cloud_scale - 1.2).abs() < 1e-5);
        assert_eq!(ts[0].ambient_rgb, [0.0, 0.0, 0.0]);

        // A1-O4-5: DlsAcousticReflections::sample preserves sub-meter distances & caps at 0x60c0 samples.
        let refl = crate::dls::DlsAcousticReflections {
            dist_l: vec![crate::dls::DlsReflectionKey { distance_m: 0.0, value: 0.373 }],
            dist_r: vec![crate::dls::DlsReflectionKey { distance_m: 0.0, value: 240.0 }],
            gain_l: vec![],
            gain_r: vec![],
        };
        let (dl, dr, _, _) = refl.sample(10.0);
        assert!((dl - 0.373).abs() < 1e-6);
        assert!((dr - (24_768.0 * 340.0 / 44_100.0)).abs() < 1e-4);

        // A1-O4-6: AudioIniConfig::from_ini allows > 2.0 and defaults omitted keys/channels to 0.
        let aud = AudioIniConfig::from_ini(&IniDoc::parse_str("[AMP::SOUNDS]\nEngine = 3.5\n"));
        assert!((aud.amp.engine - 3.5).abs() < 1e-6);
        assert_eq!(aud.amp.turbo, 0.0);
        assert_eq!(aud.number_channels, 0);

        // A1-O4-7: LmDriverConfig::default() matches LocoMotion.dll compiled fallbacks.
        let lm = crate::digidash::LmDriverConfig::default();
        assert_eq!(lm.frame_steeringwheel_gear_start, 55.0);
        assert_eq!(lm.frame_steeringwheel_gear, 60.0);
        assert_eq!(lm.len_steer_to_gear, 1.0);
        assert_eq!(lm.len_gear_to_pushed, 0.1);
        assert_eq!(lm.len_steer_to_handbrake, 1.0);
        assert_eq!(lm.len_handbrake_to_pulled, 0.2);
        assert_eq!(lm.len_gear_to_handbrake, 0.5);

        // A1-O4-8: PcFlaresConfig::from_ini preserves empty flares and unclamped Flare0 fields.
        let pf = PcFlaresConfig::from_ini(&IniDoc::parse_str(
            "[Settings]\nMax Flares = 1\nMax Flare Alpha = 3.5\n[Flare0]\nSize = 5000\nPosition = 5.0\n",
        ));
        assert!((pf.max_flare_alpha - 3.5).abs() < 1e-5);
        assert_eq!(pf.flares.len(), 1);
        assert_eq!(pf.flares[0].size, 5000.0);
        assert_eq!(pf.flares[0].position, 5.0);
        assert!(pf.flares[0].mirror_texture);
        assert!(PcFlaresConfig::from_ini(&IniDoc::parse_str("[Settings]\nMax Flares = 4\n")).flares.is_empty());

        // A1-O4-9 / A1-R4-2: CarCameraDef preserves Favorit FOV = 1.9999 (~114.59 deg), widescreen
        // Hor+ FOV > 110 deg, Near > 2.0, and Backup_Near > 2.0.
        let cam_doc = IniDoc::parse_str(
            "[Cam_internal]\nPos = 0 0 0\nTarget = 0 1 0\nFOV = 1.9999\nNear = 5.0\n\
             [Cam_bonnet]\nBackup_Pos = 0 0 0\nBackup_Target = 0 1 0\nBackup_Near = 3.5\n",
        );
        let c_ini = parse_car_ini(&cam_doc);
        let int_cam = c_ini.internal.as_ref().unwrap();
        assert!((int_cam.fov_deg() - 1.9999_f32.to_degrees()).abs() < 1e-3);
        for aspect in [0.5_f32, 16.0 / 9.0, 4.0] {
            let expected_wide = 2.0
                * ((1.9999_f32.to_degrees() * 0.75 * 0.5).to_radians().tan() * aspect)
                    .atan()
                    .to_degrees();
            assert!(
                (int_cam.widescreen_fov_x_deg(aspect) - expected_wide).abs() < 1e-3,
                "widescreen_fov_x_deg must not clamp FOV to 110 deg or aspect to [1.0, 3.5] (aspect={aspect}, expected={expected_wide}, got={})",
                int_cam.widescreen_fov_x_deg(aspect)
            );
        }
        assert_eq!(int_cam.effective_near(), 5.0);
        assert_eq!(c_ini.bonnet.as_ref().unwrap().effective_near(), 3.5);
        let ov_ini = CarCameraOverrides::default().apply_to_car_ini(&c_ini, Some(2.1));
        assert!((ov_ini.internal.as_ref().unwrap().fov_rad - 2.1).abs() < 1e-6);

        // A1-O4-10 / A1-R4-2: CarsAudioIni LowShelfFrequency (> 2000) & InsideCutFrequency (> 20000) unclamped.
        let ca = CarsAudioIni::from_ini(&IniDoc::parse_str(
            "[CARS]\nInsideCutFrequency = 25000\nCar0_LowShelfFrequency = 2500\n",
        ));
        assert_eq!(ca.inside_cut_frequency, 25000.0);
        assert_eq!(ca.low_shelf_freq_hz[0], 2500.0);

        // A1-O4-13: NGP settings preserve values above synthetic caps while keeping ffbRate/inputRate [0, 1000].
        let ngp = parse_ngp_ini_settings(&IniDoc::parse_str(
            "[NGP]\nForceFeedbackSensitivityTarmac = 1500\nffbDeadZone = 0.4\n\
             ffbDeadZoneThreshold = 0.8\ntelemetryTics = 600\nffbRate = 1200\n",
        ));
        assert_eq!(ngp.ffb_sensitivity_tarmac, 1500.0);
        assert_eq!(ngp.ffb_deadzone, 0.4);
        assert_eq!(ngp.ffb_deadzone_threshold, 0.8);
        assert_eq!(ngp.telemetry_tics, 600);
        assert_eq!(ngp.ffb_rate_hz, 1000);

        // A6-O4-4 (profile.rs): pacenote_lead_s = 0.05 persists cleanly across save/load.
        let mut prof = crate::profile::DriverProfile::new("LeadMinTest");
        prof.pacenote_lead_s = 0.05;
        let tmp_pro = std::env::temp_dir().join("rbr_outer_r4_lead_min.pro");
        prof.save_pro(&tmp_pro).expect("save_pro");
        let reloaded = crate::profile::DriverProfile::load_pro(&tmp_pro).expect("load_pro");
        let _ = std::fs::remove_file(&tmp_pro);
        assert!((reloaded.pacenote_lead_s - 0.05).abs() < 1e-4);

        // A6-O4-6 (dls.rs): missing animation set returns None rather than another set.
        let synth_dls = crate::dls::DlsFile {
            major_version: 18,
            minor_version: 0,
            section_offsets: [-1; 10],
            strings: Vec::new(),
            animation_sets: vec![crate::dls::DlsAnimationSet {
                name: "Driveline".to_string(),
                anim_id_count: 0,
                anim_ids: Vec::new(),
                pacenotes: Vec::new(),
                camera_cuts: Vec::new(),
                animation_triggers: Vec::new(),
                property_channels: Vec::new(),
                far_clip_channel: None,
                triggers: Vec::new(),
                named_events: vec![crate::dls::DlsNamedEvent {
                    name: "first".to_string(),
                    field1: 0.0_f32.to_bits(),
                    field2: 1.0_f32.to_bits(),
                    field3: 1.0_f32.to_bits(),
                    flags: 0,
                }],
                spline_data_offset: 0,
            }],
            camera_splines: Vec::new(),
            camera_nodes: Vec::new(),
            camera_descriptors: Vec::new(),
            particle_emitters: Vec::new(),
            sound_emitters: Vec::new(),
            respawn_spheres: Vec::new(),
            stop_control_sphere: None,
            named_nodes: Vec::new(),
            school_exercise: None,
            acoustic_reflections: Default::default(),
        };
        assert!(crate::dls::DlsCameraTimelinePlayer::from_dls(&synth_dls, "redbull_cam", "ev").is_none());
        assert!(crate::dls::DlsCameraTimelinePlayer::from_dls(&synth_dls, "Driveline", "first").is_some());
    }
}
