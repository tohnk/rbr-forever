//! Season / Championship schedules (`season.dat`), `trackinfo.dat`, par stage times
//! (`Misc/times.ini`, `Misc/rbctimes.ini`), AI driver profiles (`Misc/ai/aidrv.ini`),
//! and hierarchical Service Park repair trees (`Physics/<car>/repair.ini`).
//!
//! Binary layouts independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_00447100`: `trackinfo.dat` (`checksum: u32`, `payload_len: u32`, `flag: u8`, C-string)
//! - `FUN_005d6290` / `FUN_005d6450`: `season.dat` (`CHELALIC` archive containing
//!   `Misc/Season/<Rally>/setup.lsp` and `s{1,2,3}_st{0..6}.lsp` weather schedules)
//! - `FUN_005b16f0` / `FUN_005b0dc0`: `CRepairPartTree` (`repair.ini` recursive `{ ... }` loader
//!   and exact mechanic skill / damage difficulty time multiplier tables)

use std::collections::BTreeMap;
use std::path::Path;

use crate::dat::DatArchive;
use crate::lsp::LspDocument;
use crate::reader::{Reader, decode_latin1};
use crate::vfs::read_rbz_entry;
use crate::{FormatError, Result};

/// Exact RBR mechanic skill repair-time multipliers (`RBR!0x005b0dc0`, index `0..=4`:
/// `Inexperienced`, `Novice`, `Competent`, `Experienced`, `Expert`).
pub const REPAIR_SKILL_MULTIPLIERS: [f32; 5] = [1.80, 1.65, 1.50, 1.35, 1.20];

/// Exact RBR/NGP mechanic crew-size repair-time multipliers (`RBR!0x005b0dc0` + `NGP!0x100f3f44`,
/// index `0..=5` for `1..=6` mechanics — larger crews repair strictly faster).
pub const REPAIR_CREW_SIZE_MULTIPLIERS: [f32; 6] = [0.525, 0.375, 0.30, 0.225, 0.15, 0.075];

/// Parsed `trackinfo.dat` binary header (`RBR!0x00447100`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrackInfoDat {
    pub checksum: u32,
    pub flag: u8,
    pub version_string: String,
}

impl TrackInfoDat {
    /// Parses `trackinfo.dat` bytes (`RBR!0x00447100`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00447100
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let checksum = r.read_u32()?;
        let payload_len = r.read_u32()? as usize;
        if payload_len == 0 || payload_len > 4096 {
            return Err(FormatError::InvalidData {
                context: "trackinfo.dat",
                detail: format!("implausible payload_len {payload_len}"),
            });
        }
        let payload = r.read_bytes(payload_len)?;
        let computed_crc = crate::replay::rbr_crc32(payload);
        if computed_crc != checksum {
            return Err(FormatError::InvalidData {
                context: "trackinfo.dat",
                detail: format!(
                    "checksum mismatch (header={checksum:#010x}, computed={computed_crc:#010x})"
                ),
            });
        }
        let flag = payload[0];
        let str_slice = &payload[1..];
        let end = str_slice
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(str_slice.len());
        let version_string = decode_latin1(&str_slice[..end]);
        Ok(Self {
            checksum,
            flag,
            version_string,
        })
    }
}

/// One stage's par / reference split & finish times (`Misc/times.ini` or `Misc/rbctimes.ini`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StageParTime {
    pub stage_id: u32,
    pub cp1_s: f32,
    pub cp2_s: f32,
    pub finish_s: f32,
}

/// Collection of stage par times indexed by numeric RBR stage ID (`10..=71`).
#[derive(Debug, Clone, Default)]
pub struct StageParTimes {
    pub entries: BTreeMap<u32, StageParTime>,
}

impl StageParTimes {
    /// Parses `Misc/times.ini` or `Misc/rbctimes.ini`.
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let text = decode_latin1(bytes);
        let mut tokens = Vec::new();
        for raw_line in text.lines() {
            let line = raw_line.split(';').next().unwrap_or("").trim();
            if line.is_empty() || line == "$" {
                continue;
            }
            tokens.push(line.to_string());
        }
        if tokens.is_empty() {
            return Err(FormatError::InvalidData {
                context: "times.ini",
                detail: "empty stage times file".to_string(),
            });
        }
        let expected_count: usize = tokens[0].parse().map_err(|_| FormatError::Syntax {
            format: "times.ini",
            line: 1,
            detail: format!("expected stage count integer, got '{}'", tokens[0]),
        })?;
        let mut entries = BTreeMap::new();
        let mut idx = 1usize;
        while idx + 3 < tokens.len() && entries.len() < expected_count {
            let stage_id: u32 = tokens[idx].parse().map_err(|_| FormatError::Syntax {
                format: "times.ini",
                line: idx + 1,
                detail: format!("invalid stage id '{}'", tokens[idx]),
            })?;
            let cp1_s = parse_mm_ss_cc(&tokens[idx + 1]).ok_or_else(|| FormatError::Syntax {
                format: "times.ini",
                line: idx + 2,
                detail: format!("invalid cp1 time '{}'", tokens[idx + 1]),
            })?;
            let cp2_s = parse_mm_ss_cc(&tokens[idx + 2]).ok_or_else(|| FormatError::Syntax {
                format: "times.ini",
                line: idx + 3,
                detail: format!("invalid cp2 time '{}'", tokens[idx + 2]),
            })?;
            let finish_s = parse_mm_ss_cc(&tokens[idx + 3]).ok_or_else(|| FormatError::Syntax {
                format: "times.ini",
                line: idx + 4,
                detail: format!("invalid finish time '{}'", tokens[idx + 3]),
            })?;
            entries.insert(
                stage_id,
                StageParTime {
                    stage_id,
                    cp1_s,
                    cp2_s,
                    finish_s,
                },
            );
            idx += 4;
        }
        Ok(Self { entries })
    }

    /// Loads `Misc/times.ini` or `Misc/rbctimes.ini` from `<game_root>/misc.rbz`.
    pub fn load_from_misc_rbz(game_root: &Path, entry_path: &str) -> Result<Self> {
        let bytes = read_rbz_entry(&game_root.join("misc.rbz"), entry_path)?;
        Self::parse_bytes(&bytes)
    }

    #[must_use]
    pub fn get(&self, stage_id: u32) -> Option<StageParTime> {
        self.entries.get(&stage_id).copied()
    }
}

fn parse_mm_ss_cc(s: &str) -> Option<f32> {
    let parts: Vec<&str> = s.trim().split(':').collect();
    if parts.len() != 3 {
        return None;
    }
    let min: f32 = parts[0].trim().parse().ok()?;
    let sec: f32 = parts[1].trim().parse().ok()?;
    let cs: f32 = parts[2].trim().parse().ok()?;
    Some(min * 60.0 + sec + cs * 0.01)
}

/// One AI competitor profile parsed from `Misc/ai/aidrv.ini`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiDriverProfile {
    pub name: String,
    pub codriver: String,
    pub photo_id: i32,
    pub technique: u8,
    /// `0` = Aggressive, `1` = Defensive, `2` = Passive, `3` = Reckless, `4` = Perfectionist.
    pub temperament: u8,
    pub gravel_skill: u8,
    pub tarmac_skill: u8,
    pub snow_skill: u8,
    pub wet_skill: u8,
    pub speed: u8,
    pub endurance: u8,
    pub physical_condition: u8,
    pub history_string_id: i32,
    pub nationality: u8,
}

impl AiDriverProfile {
    /// Returns a composite skill rating in `[0.0, 1.0]` for the given surface (`gravel`, `tarmac`, `snow`)
    /// and wetness flag (`true` = damp/wet).
    #[must_use]
    pub fn surface_skill_01(&self, surface_hint: &str, wet: bool) -> f32 {
        let s = surface_hint.to_ascii_lowercase();
        let surf_raw = if s.contains("tarmac") || s.contains("asphalt") {
            self.tarmac_skill
        } else if s.contains("snow") || s.contains("ice") {
            self.snow_skill
        } else {
            self.gravel_skill
        } as f32;
        let wet_term = if wet { self.wet_skill as f32 } else { surf_raw };
        let weighted = self.speed as f32 * 0.35
            + surf_raw * 0.30
            + self.technique as f32 * 0.15
            + wet_term * 0.12
            + self.endurance as f32 * 0.08;
        (weighted / 5.0).clamp(0.15, 1.0)
    }
}

/// Decodes UTF-8 (stripping an optional UTF-8 BOM) or falls back to Windows-1252 (`0x80..=0x9F`
/// mapped accurately rather than raw C1 control characters) for RBR/RSF AI INI/TSV text assets.
#[must_use]
pub fn decode_utf8_or_cp1252(bytes: &[u8]) -> String {
    let stripped = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    if let Ok(s) = std::str::from_utf8(stripped) {
        return s.to_string();
    }
    const CP1252_80_9F: [char; 32] = [
        '\u{20AC}', '\u{0081}', '\u{201A}', '\u{0192}', '\u{201E}', '\u{2026}', '\u{2020}', '\u{2021}',
        '\u{02C6}', '\u{2030}', '\u{0160}', '\u{2039}', '\u{0152}', '\u{008D}', '\u{017D}', '\u{008F}',
        '\u{0090}', '\u{2018}', '\u{2019}', '\u{201C}', '\u{201D}', '\u{2022}', '\u{2013}', '\u{2014}',
        '\u{02DC}', '\u{2122}', '\u{0161}', '\u{203A}', '\u{0153}', '\u{009D}', '\u{017E}', '\u{0178}',
    ];
    let mut out = String::with_capacity(stripped.len());
    for &b in stripped {
        if (0x80..=0x9F).contains(&b) {
            out.push(CP1252_80_9F[(b - 0x80) as usize]);
        } else {
            out.push(char::from(b));
        }
    }
    out
}

/// Roster of AI rally drivers loaded from `Misc/ai/aidrv.ini` or `Misc/ai/themes/*_aidrv.tsv`.
#[derive(Debug, Clone, Default)]
pub struct AiDriverRoster {
    pub drivers: Vec<AiDriverProfile>,
}

impl AiDriverRoster {
    /// Parses `Misc/ai/aidrv.ini` or RSF `Misc/ai/themes/*_aidrv.tsv` (`14` drivers in stock/themed
    /// RBR/RSF), honoring retail's `$` EOF sentinel (`RBR!0x005cb6a5`) and UTF-8/CP1252 decoding.
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let full_text = decode_utf8_or_cp1252(bytes);
        let text = full_text.split('$').next().unwrap_or(&full_text);
        let mut lines = Vec::new();
        for raw in text.lines() {
            let trimmed = raw.split(';').next().unwrap_or("").trim();
            if !trimmed.is_empty() {
                lines.push(trimmed.to_string());
            }
        }
        if lines.is_empty() {
            return Err(FormatError::InvalidData {
                context: "aidrv.ini",
                detail: "empty AI driver file".to_string(),
            });
        }
        let count: usize = lines[0].parse().map_err(|_| FormatError::Syntax {
            format: "aidrv.ini",
            line: 1,
            detail: format!("expected driver count, got '{}'", lines[0]),
        })?;
        let avail_drivers = lines.len().saturating_sub(1) / 14;
        let actual_count = count.min(avail_drivers);
        let mut drivers = Vec::with_capacity(actual_count);
        let mut cursor = 1usize;
        for _ in 0..actual_count {
            let name = lines[cursor].clone();
            let photo_id = lines[cursor + 1].parse::<i32>().unwrap_or(0);
            let technique = lines[cursor + 2].parse::<u8>().unwrap_or(3);
            let temperament = lines[cursor + 3].parse::<u8>().unwrap_or(0);
            let gravel_skill = lines[cursor + 4].parse::<u8>().unwrap_or(3);
            let tarmac_skill = lines[cursor + 5].parse::<u8>().unwrap_or(3);
            let snow_skill = lines[cursor + 6].parse::<u8>().unwrap_or(3);
            let wet_skill = lines[cursor + 7].parse::<u8>().unwrap_or(3);
            let speed = lines[cursor + 8].parse::<u8>().unwrap_or(3);
            let endurance = lines[cursor + 9].parse::<u8>().unwrap_or(3);
            let physical_condition = lines[cursor + 10].parse::<u8>().unwrap_or(9);
            let history_string_id = lines[cursor + 11].parse::<i32>().unwrap_or(0);
            let nationality = lines[cursor + 12].parse::<u8>().unwrap_or(0);
            let codriver = lines[cursor + 13].clone();
            cursor += 14;
            drivers.push(AiDriverProfile {
                name,
                codriver,
                photo_id,
                technique,
                temperament,
                gravel_skill,
                tarmac_skill,
                snow_skill,
                wet_skill,
                speed,
                endurance,
                physical_condition,
                history_string_id,
                nationality,
            });
        }
        Ok(Self { drivers })
    }

    pub fn load_from_misc_rbz(game_root: &Path) -> Result<Self> {
        let bytes = read_rbz_entry(&game_root.join("misc.rbz"), "Misc/ai/aidrv.ini")?;
        Self::parse_bytes(&bytes)
    }
}

/// Climate & weather probabilities for one Championship rally (`Misc/Season/<Rally>/setup.lsp`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeasonRallySetup {
    pub fog_chance: f32,
    pub rain_chance: f32,
    pub temperature_c: f32,
    pub max_rain: f32,
    pub mid_rain: f32,
}

impl Default for SeasonRallySetup {
    fn default() -> Self {
        Self {
            fog_chance: 0.0,
            rain_chance: 0.0,
            temperature_c: 18.0,
            max_rain: 0.0,
            mid_rain: 0.0,
        }
    }
}

/// One scheduled stage slot inside a Championship rally (`s{1,2,3}_st{0..6}.lsp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeasonStageSlot {
    /// Season tier (`1` = Novice/Season 1, `2` = Pro/Season 2, `3` = Champion/Season 3).
    pub season_tier: u8,
    /// Stage index within the rally (`0..=6`).
    pub stage_index: u8,
    /// Classic RBR numeric stage ID (`10..=65`).
    pub stage_id: u32,
    pub time_of_day: u8,
    pub tint_set: u8,
    pub hour: u8,
    pub minute: u8,
}

/// One Championship rally parsed from `season.dat` (`Canberra`, `England`, `Finland`, `France`, `Japan`, `USA`).
#[derive(Debug, Clone)]
pub struct SeasonRally {
    pub name: String,
    pub setup: SeasonRallySetup,
    pub stages: Vec<SeasonStageSlot>,
}

impl SeasonRally {
    /// Returns the ordered stage list for a given season tier (`1`, `2`, or `3`).
    #[must_use]
    pub fn stages_for_tier(&self, tier: u8) -> Vec<SeasonStageSlot> {
        let mut out: Vec<SeasonStageSlot> = self
            .stages
            .iter()
            .copied()
            .filter(|s| s.season_tier == tier)
            .collect();
        out.sort_by_key(|s| s.stage_index);
        out
    }
}

/// Complete Championship season data extracted from `season.dat` (`RBR!0x005d6290`).
#[derive(Debug, Clone, Default)]
pub struct SeasonData {
    pub rallies: Vec<SeasonRally>,
}

impl SeasonData {
    /// Parses `season.dat` (`CHELALIC` archive containing rally `setup.lsp` and `s*_st*.lsp`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005d6290, rbr_sse_non4gb:0x005d6450
    pub fn parse(data: &[u8]) -> Result<Self> {
        let arc = DatArchive::parse(data)?;
        let mut rally_map: BTreeMap<String, SeasonRally> = BTreeMap::new();

        for entry in &arc.entries {
            if entry.is_dir || entry.size == 0 {
                continue;
            }
            if !entry.name.to_ascii_lowercase().ends_with(".lsp") {
                continue;
            }
            let parts: Vec<&str> = entry.full_path.split('/').collect();
            let Some(season_pos) = parts
                .iter()
                .position(|p| p.eq_ignore_ascii_case("Season"))
            else {
                continue;
            };
            let Some(&rally_name) = parts.get(season_pos + 1) else {
                continue;
            };
            let Some(bytes) = arc.entry_bytes(data, entry) else {
                continue;
            };
            let Ok(doc) = LspDocument::parse_bytes(bytes) else {
                continue;
            };
            let Some(root) = doc.root_block() else {
                continue;
            };

            let rally = rally_map
                .entry(rally_name.to_string())
                .or_insert_with(|| SeasonRally {
                    name: rally_name.to_string(),
                    setup: SeasonRallySetup::default(),
                    stages: Vec::new(),
                });

            if entry.name.eq_ignore_ascii_case("setup.lsp") {
                rally.setup = SeasonRallySetup {
                    fog_chance: root.field_f64("FogChance").unwrap_or(0.0) as f32,
                    rain_chance: root.field_f64("RainChance").unwrap_or(0.0) as f32,
                    temperature_c: root.field_f64("Temperature").unwrap_or(18.0) as f32,
                    max_rain: root.field_f64("MaxRain").unwrap_or(0.0) as f32,
                    mid_rain: root.field_f64("MidRain").unwrap_or(0.0) as f32,
                };
            } else if let Some((tier, st_idx)) = parse_season_stage_filename(&entry.name) {
                let stage_id = root.field_i64("Stage").unwrap_or(0) as u32;
                if stage_id > 0 {
                    rally.stages.push(SeasonStageSlot {
                        season_tier: tier,
                        stage_index: st_idx,
                        stage_id,
                        time_of_day: root.field_i64("TimeOfDay").unwrap_or(0).clamp(0, 3) as u8,
                        tint_set: root.field_i64("TintSet").unwrap_or(0).clamp(0, 3) as u8,
                        hour: root.field_i64("Hour").unwrap_or(12).clamp(0, 23) as u8,
                        minute: root.field_i64("Minute").unwrap_or(0).clamp(0, 59) as u8,
                    });
                }
            }
        }

        let mut rallies: Vec<SeasonRally> = rally_map.into_values().collect();
        for r in &mut rallies {
            r.stages.sort_by_key(|s| (s.season_tier, s.stage_index));
        }
        Ok(Self { rallies })
    }

    pub fn load_from_game_root(game_root: &Path) -> Result<Self> {
        let bytes = std::fs::read(game_root.join("season.dat"))?;
        Self::parse(&bytes)
    }
}

fn parse_season_stage_filename(name: &str) -> Option<(u8, u8)> {
    let low = name.to_ascii_lowercase();
    let stem = low.strip_suffix(".lsp")?;
    let rest = stem.strip_prefix('s')?;
    let (tier_str, st_str) = rest.split_once("_st")?;
    let tier = tier_str.parse::<u8>().ok()?;
    let st_idx = st_str.parse::<u8>().ok()?;
    Some((tier, st_idx))
}

/// One node inside a car's hierarchical Service Park repair tree (`Physics/<car>/repair.ini`).
#[derive(Debug, Clone, PartialEq)]
pub struct RepairPartNode {
    pub physics_id: i32,
    pub importance: i32,
    pub name: String,
    pub unmount_time_s: f32,
    pub unmount_min_var_s: f32,
    pub unmount_max_var_s: f32,
    pub mount_time_s: f32,
    pub mount_min_var_s: f32,
    pub mount_max_var_s: f32,
    pub children: Vec<RepairPartNode>,
}

impl RepairPartNode {
    /// Base repair duration in seconds (`unmount_time_s + mount_time_s`), sanitized to a finite
    /// non-negative value.
    #[must_use]
    pub fn base_repair_time_s(&self) -> f32 {
        let u = if self.unmount_time_s.is_finite() {
            self.unmount_time_s.max(0.0)
        } else {
            0.0
        };
        let m = if self.mount_time_s.is_finite() {
            self.mount_time_s.max(0.0)
        } else {
            0.0
        };
        let sum = u + m;
        if sum.is_finite() { sum } else { f32::MAX }
    }

    /// Recursive base repair duration in seconds across this node and its entire descendant subtree
    /// (`RBR!0x005b0a50` `Ma50`: unmounting children first, repairing node, remounting node + children).
    #[must_use]
    pub fn subtree_base_repair_time_s(&self) -> f32 {
        let mut total = self.base_repair_time_s();
        let mut stack: Vec<&RepairPartNode> = self.children.iter().collect();
        while let Some(node) = stack.pop() {
            let next = total + node.base_repair_time_s();
            total = if next.is_finite() { next } else { f32::MAX };
            stack.extend(node.children.iter());
        }
        total
    }

    /// Computes scaled repair time in seconds for this node alone using RBR/NGP's exact mechanic
    /// skill (`0..=4`) and mechanic crew-size (`1..=6`) tables (`RBR!0x005b0dc0` + `NGP!0x100f3f44`).
    ///
    /// Both unmount and mount durations scale directly by `skill_mul * crew_mul` whenever the part
    /// requires repair (`damage_01 > 0.001`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b0dc0, ngp_dll:0x100f3f44
    #[must_use]
    pub fn scaled_repair_time_s(&self, damage_01: f32, skill_tier: usize, mechanic_count: usize) -> f32 {
        if !damage_01.is_finite() {
            return 0.0;
        }
        let d = damage_01.clamp(0.0, 1.0);
        if d <= 0.001 {
            return 0.0;
        }
        let skill_mul = REPAIR_SKILL_MULTIPLIERS[skill_tier.min(REPAIR_SKILL_MULTIPLIERS.len() - 1)];
        let crew_idx = mechanic_count
            .saturating_sub(1)
            .min(REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
        let crew_mul = REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
        let scaled = self.base_repair_time_s() * skill_mul * crew_mul;
        if scaled.is_finite() { scaled } else { f32::MAX }
    }

    /// Computes hierarchical subtree scaled repair time in seconds (`RBR!0x005b0a50` + `0x005b0dc0`):
    /// sums `unmount + mount` across this node and all descendants scaled by `skill_mul * crew_mul`.
    #[must_use]
    pub fn subtree_scaled_repair_time_s(
        &self,
        damage_01: f32,
        skill_tier: usize,
        mechanic_count: usize,
    ) -> f32 {
        if !damage_01.is_finite() {
            return 0.0;
        }
        let d = damage_01.clamp(0.0, 1.0);
        if d <= 0.001 {
            return 0.0;
        }
        let skill_mul = REPAIR_SKILL_MULTIPLIERS[skill_tier.min(REPAIR_SKILL_MULTIPLIERS.len() - 1)];
        let crew_idx = mechanic_count
            .saturating_sub(1)
            .min(REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
        let crew_mul = REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
        let scaled = self.subtree_base_repair_time_s() * skill_mul * crew_mul;
        if scaled.is_finite() { scaled } else { f32::MAX }
    }

    /// Flattens this node and all descendants iteratively into `out` in pre-order.
    pub fn flatten_into<'a>(&'a self, out: &mut Vec<&'a RepairPartNode>) {
        let mut stack: Vec<&'a RepairPartNode> = vec![self];
        while let Some(node) = stack.pop() {
            out.push(node);
            for child in node.children.iter().rev() {
                stack.push(child);
            }
        }
    }
}

const MAX_REPAIR_TREE_DEPTH: usize = 64;

/// Complete parsed `Physics/<car>/repair.ini` tree (`RBR!0x005b16f0`).
#[derive(Debug, Clone, Default)]
pub struct RepairPartTree {
    pub declared_part_count: usize,
    pub roots: Vec<RepairPartNode>,
}

impl RepairPartTree {
    /// Parses `Physics/<car>/repair.ini` (`RBR!0x005b16f0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b16f0
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let text = decode_latin1(bytes);
        let mut tokens = Vec::new();
        for raw_line in text.lines() {
            let line = raw_line.split(';').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            // Split braces into standalone tokens if attached to words.
            let mut cur = String::new();
            for ch in line.chars() {
                if ch == '{' || ch == '}' {
                    if !cur.trim().is_empty() {
                        tokens.push(cur.trim().to_string());
                        cur.clear();
                    }
                    tokens.push(ch.to_string());
                } else {
                    cur.push(ch);
                }
            }
            if !cur.trim().is_empty() {
                tokens.push(cur.trim().to_string());
            }
        }

        if tokens.is_empty() {
            return Err(FormatError::InvalidData {
                context: "repair.ini",
                detail: "empty repair.ini".to_string(),
            });
        }
        let declared_part_count: usize = tokens[0].parse().map_err(|_| FormatError::Syntax {
            format: "repair.ini",
            line: 1,
            detail: format!("expected part count, got '{}'", tokens[0]),
        })?;

        let mut pos = 1usize;
        let mut roots = Vec::new();
        while pos < tokens.len() {
            if tokens[pos] == "{" {
                roots.push(parse_repair_node(&tokens, &mut pos, 0)?);
            } else {
                pos += 1;
            }
        }

        Ok(Self {
            declared_part_count,
            roots,
        })
    }

    #[must_use]
    pub fn all_parts(&self) -> Vec<&RepairPartNode> {
        let mut out = Vec::with_capacity(self.declared_part_count.min(4096));
        for root in &self.roots {
            root.flatten_into(&mut out);
        }
        out
    }

    #[must_use]
    pub fn find_by_name(&self, name: &str) -> Option<&RepairPartNode> {
        self.all_parts()
            .into_iter()
            .find(|p| p.name.eq_ignore_ascii_case(name))
    }
}

fn parse_repair_node(
    tokens: &[String],
    pos: &mut usize,
    depth: usize,
) -> Result<RepairPartNode> {
    if depth >= MAX_REPAIR_TREE_DEPTH {
        return Err(FormatError::Syntax {
            format: "repair.ini",
            line: *pos + 1,
            detail: format!("maximum repair tree nesting ({MAX_REPAIR_TREE_DEPTH}) exceeded"),
        });
    }
    if tokens.get(*pos).map(String::as_str) != Some("{") {
        return Err(FormatError::Syntax {
            format: "repair.ini",
            line: *pos + 1,
            detail: "expected '{'".to_string(),
        });
    }
    *pos += 1;
    if *pos + 9 > tokens.len() {
        return Err(FormatError::Syntax {
            format: "repair.ini",
            line: *pos + 1,
            detail: "truncated repair part block".to_string(),
        });
    }
    let physics_id = tokens[*pos].parse::<i32>().unwrap_or(-1);
    let importance = tokens[*pos + 1].parse::<i32>().unwrap_or(0);
    let name = tokens[*pos + 2].clone();
    let unmount_time_s = tokens[*pos + 3].parse::<f32>().unwrap_or(0.0);
    let unmount_min_var_s = tokens[*pos + 4].parse::<f32>().unwrap_or(0.0);
    let unmount_max_var_s = tokens[*pos + 5].parse::<f32>().unwrap_or(0.0);
    let mount_time_s = tokens[*pos + 6].parse::<f32>().unwrap_or(0.0);
    let mount_min_var_s = tokens[*pos + 7].parse::<f32>().unwrap_or(0.0);
    let mount_max_var_s = tokens[*pos + 8].parse::<f32>().unwrap_or(0.0);
    *pos += 9;

    let mut children = Vec::new();
    let mut closed = false;
    while *pos < tokens.len() {
        match tokens[*pos].as_str() {
            "{" => children.push(parse_repair_node(tokens, pos, depth + 1)?),
            "}" => {
                *pos += 1;
                closed = true;
                break;
            }
            _ => *pos += 1,
        }
    }
    if !closed {
        return Err(FormatError::Syntax {
            format: "repair.ini",
            line: *pos + 1,
            detail: format!("unclosed '{{' in repair part '{name}'"),
        });
    }

    Ok(RepairPartNode {
        physics_id,
        importance,
        name,
        unmount_time_s,
        unmount_min_var_s,
        unmount_max_var_s,
        mount_time_s,
        mount_min_var_s,
        mount_max_var_s,
        children,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_trackinfo_times_and_repair_tree() {
        let mut ti = Vec::new();
        let payload = b"\x01rbr pc version 0.42\0";
        let crc = crate::replay::rbr_crc32(payload);
        ti.extend_from_slice(&crc.to_le_bytes());
        ti.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        ti.extend_from_slice(payload);
        let parsed = TrackInfoDat::parse(&ti).unwrap();
        assert_eq!(parsed.flag, 1);
        assert_eq!(parsed.version_string, "rbr pc version 0.42");

        let times_src = b"2 ; count\n13\n01:13:15\n02:32:66\n03:55:64\n41\n01:08:59\n01:55:30\n02:45:78\n$\n";
        let times = StageParTimes::parse_bytes(times_src).unwrap();
        let t13 = times.get(13).unwrap();
        assert!((t13.finish_s - (3.0 * 60.0 + 55.64)).abs() < 1e-3);

        let repair_src = br#"
        2 ; count
        { ; Engine
            10 ; id
            10 ; imp
            EngineBlock
            120.0
            10.0
            20.0
            240.0
            15.0
            30.0
            { ; Radiator
                11
                8
                Radiator
                30.0
                5.0
                5.0
                60.0
                10.0
                10.0
            }
        }
        "#;
        let tree = RepairPartTree::parse_bytes(repair_src).unwrap();
        assert_eq!(tree.declared_part_count, 2);
        assert_eq!(tree.all_parts().len(), 2);
        let rad = tree.find_by_name("Radiator").unwrap();
        assert_eq!(rad.physics_id, 11);
        let expected = (30.0 + 60.0) * REPAIR_SKILL_MULTIPLIERS[2] * REPAIR_CREW_SIZE_MULTIPLIERS[2];
        assert!((rad.scaled_repair_time_s(1.0, 2, 3) - expected).abs() < 1e-3);
        assert!(
            rad.scaled_repair_time_s(1.0, 2, 6) < rad.scaled_repair_time_s(1.0, 2, 1),
            "larger mechanic crew (6) must repair strictly faster than 1 mechanic"
        );
        assert!(
            rad.scaled_repair_time_s(1.0, 4, 3) < rad.scaled_repair_time_s(1.0, 0, 3),
            "higher mechanic skill tier (Expert) must repair strictly faster than Inexperienced"
        );
    }
}
