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

/// Retail `CSeason::Serialize` (`RBR!0x005d3e40`, reader `0x005d5330`) magic header (`'7RBR'`).
pub const BINARY_SEASON_MAGIC: [u8; 4] = *b"7RBR";
/// Supported retail `CSeason` binary version (`19` = `0x13`, `RBR!0x005d3e40`).
pub const BINARY_SEASON_VERSION: u32 = 19;
/// Retail `CSeason` results table byte size (`0x7ea8 = 32_424` bytes).
pub const BINARY_SEASON_RESULTS_TABLE_BYTES: usize = 0x7ea8;
/// Retail `CSeason` standing/auxiliary table byte size (`0x0f48 = 3_912` bytes).
pub const BINARY_SEASON_AUX_TABLE_BYTES: usize = 0x0f48;

/// One serialized itinerary event in `CSeason` `'NEVE'` blocks (`RBR!0x005d4665`, `0x005d56e3`).
/// Retail serializes strictly fixed 24-byte (`6 × u32`) event records with no length prefix.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BinarySeasonEvent {
    /// Fixed 24-byte event record (`6 × u32`).
    pub words: [u32; 6],
}

/// Retail `CSeason` binary career save block embedded in `pf*.rbr` when `has_season == 1`
/// (`RBR!0x005d3e40` writer, `0x005d5330` reader, `'7RBR'` v19 + `'NEVE'` + `'CCCA'` + `'ASOE'`).
///
/// Provenance: rbr_sse_non4gb:0x005d3e40, rbr_sse_non4gb:0x005d5330, rbr_sse_non4gb:0x005d2e70, rbr_sse_non4gb:0x005d0b30, rbr_sse_non4gb:0x005cd510, rbr_sse_non4gb:0x005cd660, rbr_sse_non4gb:0x005ccef0, rbr_sse_non4gb:0x005ccf40, rbr_sse_non4gb:0x005d6b40, rbr_sse_non4gb:0x005d6d40
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BinarySeasonSave {
    pub version: u32,
    pub active_flag: u32,
    pub scalar_words: [u32; 14],
    pub results_table: Vec<u8>,
    pub schedule_words: [u32; 7],
    pub table_a_words: [u32; 14],
    pub aux_table: Vec<u8>,
    pub table_b_words: [u32; 14],
    pub menu_global_words: [u32; 13],
    /// 56-byte (`14 × u32`) sub-object block written immediately before `'NEVE'` (`0x005d2e70`/`0x005d0b30`).
    pub sub_object_words: [u32; 14],
    pub pending_events: Vec<BinarySeasonEvent>,
    pub done_events: Vec<BinarySeasonEvent>,
    pub accc_pairs: Vec<(u32, u32)>,
    /// Conditional AI driver form/tier records (`20 B` = `5 × u32` each; `0x005cd510`/`0x005cd660`),
    /// serialized only for slots `0..14` where `i32(results_table[slot * 0x90c + 0x8d4]) >= 0`
    /// (skipping player slot `-1`).
    pub ai_drivers: [Option<[u32; 5]>; 14],
    /// 14 AI car damage/rating records (`64 B` = `16 × u32` each; `0x005ccef0`/`0x005ccf40`).
    pub ai_cars: [[u32; 16]; 14],
    /// 7 sponsor/team budget/morale records (`32 B` = `8 × u32` each; `0x005d6b40`/`0x005d6d40`).
    pub teams: [[u32; 8]; 7],
}

impl Default for BinarySeasonSave {
    fn default() -> Self {
        Self {
            version: BINARY_SEASON_VERSION,
            active_flag: 1,
            scalar_words: [0; 14],
            results_table: vec![0; BINARY_SEASON_RESULTS_TABLE_BYTES],
            schedule_words: [0; 7],
            table_a_words: [0; 14],
            aux_table: vec![0; BINARY_SEASON_AUX_TABLE_BYTES],
            table_b_words: [0; 14],
            menu_global_words: [0; 13],
            sub_object_words: [0; 14],
            pending_events: Vec::new(),
            done_events: Vec::new(),
            accc_pairs: Vec::new(),
            ai_drivers: [Some([0; 5]); 14],
            ai_cars: [[0; 16]; 14],
            teams: [[0; 8]; 7],
        }
    }
}

fn season_slot_driver_id(results_table: &[u8], slot: usize) -> i32 {
    const SLOT_STRIDE: usize = 0x90c;
    const DRIVER_ID_OFFSET: usize = 0x8d4;
    let off = slot * SLOT_STRIDE + DRIVER_ID_OFFSET;
    if off + 4 <= results_table.len() {
        i32::from_le_bytes([
            results_table[off],
            results_table[off + 1],
            results_table[off + 2],
            results_table[off + 3],
        ])
    } else {
        0
    }
}

impl BinarySeasonSave {
    /// Parses a retail `'7RBR'` v19 binary season block (`RBR!0x005d5330`), returning `(Self, bytes_consumed)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005d5330
    pub fn parse(data: &[u8]) -> Result<(Self, usize)> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<4>()?;
        if magic != BINARY_SEASON_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "7RBR",
                actual: String::from_utf8_lossy(&magic).to_string(),
            });
        }
        let version = r.read_u32()?;
        if version != BINARY_SEASON_VERSION {
            return Err(FormatError::UnsupportedVersion {
                format: "7RBR season",
                version,
            });
        }
        let active_flag = r.read_u32()?;
        let mut scalar_words = [0u32; 14];
        for w in &mut scalar_words {
            *w = r.read_u32()?;
        }
        let results_table = r.read_bytes(BINARY_SEASON_RESULTS_TABLE_BYTES)?.to_vec();
        let mut schedule_words = [0u32; 7];
        for w in &mut schedule_words {
            *w = r.read_u32()?;
        }
        let mut table_a_words = [0u32; 14];
        for w in &mut table_a_words {
            *w = r.read_u32()?;
        }
        let aux_table = r.read_bytes(BINARY_SEASON_AUX_TABLE_BYTES)?.to_vec();
        let mut table_b_words = [0u32; 14];
        for w in &mut table_b_words {
            *w = r.read_u32()?;
        }
        let mut menu_global_words = [0u32; 13];
        for w in &mut menu_global_words {
            *w = r.read_u32()?;
        }
        let mut sub_object_words = [0u32; 14];
        for w in &mut sub_object_words {
            *w = r.read_u32()?;
        }
        let neve = r.read_array::<4>()?;
        if &neve != b"NEVE" {
            return Err(FormatError::InvalidMagic {
                expected: "NEVE",
                actual: String::from_utf8_lossy(&neve).to_string(),
            });
        }
        let read_events = |r: &mut Reader<'_>| -> Result<Vec<BinarySeasonEvent>> {
            let cnt = r.read_u32()? as usize;
            if cnt > 4096 {
                return Err(FormatError::InvalidData {
                    context: "7RBR.NEVE",
                    detail: format!("event count {cnt} exceeds limit"),
                });
            }
            let mut out = Vec::with_capacity(cnt);
            for _ in 0..cnt {
                let mut words = [0u32; 6];
                for w in &mut words {
                    *w = r.read_u32()?;
                }
                out.push(BinarySeasonEvent { words });
            }
            Ok(out)
        };
        let pending_events = read_events(&mut r)?;
        let done_events = read_events(&mut r)?;

        let ccca = r.read_array::<4>()?;
        if &ccca != b"CCCA" {
            return Err(FormatError::InvalidMagic {
                expected: "CCCA",
                actual: String::from_utf8_lossy(&ccca).to_string(),
            });
        }
        let accc_count = r.read_u32()? as usize;
        if accc_count > 4096 {
            return Err(FormatError::InvalidData {
                context: "7RBR.CCCA",
                detail: format!("accc_count {accc_count} exceeds limit"),
            });
        }
        let mut accc_pairs = Vec::with_capacity(accc_count);
        for _ in 0..accc_count {
            accc_pairs.push((r.read_u32()?, r.read_u32()?));
        }

        let mut ai_drivers: [Option<[u32; 5]>; 14] = [None; 14];
        for (slot, drv_slot) in ai_drivers.iter_mut().enumerate() {
            if season_slot_driver_id(&results_table, slot) >= 0 {
                let mut drv = [0u32; 5];
                for w in &mut drv {
                    *w = r.read_u32()?;
                }
                *drv_slot = Some(drv);
            }
        }
        let mut ai_cars = [[0u32; 16]; 14];
        for car in &mut ai_cars {
            for w in car {
                *w = r.read_u32()?;
            }
        }
        let mut teams = [[0u32; 8]; 7];
        for team in &mut teams {
            for w in team {
                *w = r.read_u32()?;
            }
        }
        let asoe = r.read_array::<4>()?;
        if &asoe != b"ASOE" {
            return Err(FormatError::InvalidMagic {
                expected: "ASOE",
                actual: String::from_utf8_lossy(&asoe).to_string(),
            });
        }
        let consumed = r.pos();
        Ok((
            Self {
                version,
                active_flag,
                scalar_words,
                results_table,
                schedule_words,
                table_a_words,
                aux_table,
                table_b_words,
                menu_global_words,
                sub_object_words,
                pending_events,
                done_events,
                accc_pairs,
                ai_drivers,
                ai_cars,
                teams,
            },
            consumed,
        ))
    }

    /// Serializes this season save into retail `'7RBR'` v19 binary layout (`RBR!0x005d3e40`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005d3e40
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(38_600);
        out.extend_from_slice(&BINARY_SEASON_MAGIC);
        out.extend_from_slice(&self.version.to_le_bytes());
        out.extend_from_slice(&self.active_flag.to_le_bytes());
        for w in self.scalar_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        let mut res = vec![0u8; BINARY_SEASON_RESULTS_TABLE_BYTES];
        let rc = self.results_table.len().min(res.len());
        res[..rc].copy_from_slice(&self.results_table[..rc]);
        out.extend_from_slice(&res);
        for w in self.schedule_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        for w in self.table_a_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        let mut aux = vec![0u8; BINARY_SEASON_AUX_TABLE_BYTES];
        let ac = self.aux_table.len().min(aux.len());
        aux[..ac].copy_from_slice(&self.aux_table[..ac]);
        out.extend_from_slice(&aux);
        for w in self.table_b_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        for w in self.menu_global_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        for w in self.sub_object_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out.extend_from_slice(b"NEVE");
        for list in [&self.pending_events, &self.done_events] {
            out.extend_from_slice(&(list.len() as u32).to_le_bytes());
            for ev in list {
                for w in ev.words {
                    out.extend_from_slice(&w.to_le_bytes());
                }
            }
        }
        out.extend_from_slice(b"CCCA");
        out.extend_from_slice(&(self.accc_pairs.len() as u32).to_le_bytes());
        for &(a, b) in &self.accc_pairs {
            out.extend_from_slice(&a.to_le_bytes());
            out.extend_from_slice(&b.to_le_bytes());
        }
        for (slot, drv_opt) in self.ai_drivers.iter().enumerate() {
            if season_slot_driver_id(&res, slot) >= 0 {
                let drv = drv_opt.unwrap_or([0; 5]);
                for w in drv {
                    out.extend_from_slice(&w.to_le_bytes());
                }
            }
        }
        for car in self.ai_cars {
            for w in car {
                out.extend_from_slice(&w.to_le_bytes());
            }
        }
        for team in self.teams {
            for w in team {
                out.extend_from_slice(&w.to_le_bytes());
            }
        }
        out.extend_from_slice(b"ASOE");
        out
    }
}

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
        let rbz = crate::vfs::resolve_path_ci(game_root, "misc.rbz")
            .unwrap_or_else(|| game_root.join("misc.rbz"));
        let bytes = read_rbz_entry(&rbz, entry_path)?;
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
    if !min.is_finite() || !sec.is_finite() || !cs.is_finite() || min < 0.0 || sec < 0.0 || cs < 0.0
    {
        return None;
    }
    let total = min * 60.0 + sec + cs * 0.01;
    (total.is_finite() && total >= 0.0).then_some(total)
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

/// Retail team-to-car-slot mapping (`RBR!0x005d1080`): 7 teams × 2 drivers map to car slots
/// `[0, 1, 3, 4, 5, 6, 7]`, skipping Slot `2` (`MG ZR` in stock `aidrv.ini`).
pub const AI_TEAM_CAR_SLOTS: [usize; 7] = [0, 1, 3, 4, 5, 6, 7];

/// Retail 21-entry driver/manager nationality enum (`0..=20`) mapped to `bstrings.*` keys
/// (`RBR!0x005bc8e0` `CSeasonCompetitorDataUI`).
pub const AI_NATIONALITY_BSTRING_KEYS: [&str; 21] = [
    "N_SE", "N_NO", "N_US", "N_UK", "N_JP", "N_HU", "N_FR", "N_GE", "N_IT", "N_PO", "N_UR",
    "N_DA", "N_FI", "N_BE", "N_ES", "N_SC", "N_SP", "N_WA", "N_AR", "N_BZ", "N_RU",
];

/// Valid RSF `*_aitimes.tsv` difficulty slider levels in ascending order (`0` easiest .. `33` fastest).
pub const AI_THEME_DIFFICULTY_LEVELS: [u8; 12] = [0, 3, 6, 9, 12, 15, 18, 21, 24, 27, 30, 33];

/// Default RSF `*_aitimes.tsv` difficulty slider level (mid-pack balanced pace).
pub const DEFAULT_AI_THEME_DIFFICULTY: u8 = 18;

/// One AI rally team profile parsed from `Misc/ai/aidrv.ini` or `Misc/ai/themes/*_aidrv.tsv`
/// (`RBR!0x005d6e70`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiTeamProfile {
    pub name: String,
    pub budget: u8,
    pub manager_style: u8,
    pub mechanics_count: u8,
    pub engineering_skill: u8,
    pub tech_specialities: Vec<u8>,
    pub tech_difficulties: Vec<u8>,
    pub history_string_id: i32,
    pub manager_nationality: u8,
    pub manager_name: String,
}

/// One AI car rating slot (`0..=7`) parsed from `Misc/ai/aidrv.ini` or `*_aidrv.tsv`
/// (`RBR!0x005cd020`), including RSF `; CarID <u32>` comment metadata when present.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiCarProfile {
    pub car_id: Option<u32>,
    pub name: String,
    pub control: u8,
    pub power: u8,
    pub handling: u8,
    pub durability: u8,
}

impl AiCarProfile {
    /// Retail `CAICar::GetEffectiveControl` (`rbr_sse_non4gb:0x005cce30`): links slots `1`
    /// (Suspension) and `6` (Steering). Returns `1` immediately on exact `slot == 2`
    /// (`STAGE-B-S4-4`: `cmp reg, 2; je ret_1`), else `max(1, control - susp - steer)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cce30
    #[must_use]
    pub fn effective_control(&self, part_damage: &[u8; 8]) -> u8 {
        self.effective_control_with_fidelity(part_damage, crate::fidelity::FidelityMode::AuthenticNgp75)
    }

    /// Fidelity-aware `CAICar::GetEffectiveControl` (`STAGE-B-S4-4`): Stage A (`AuthenticNgp75`)
    /// preserves retail exact `slot == 2`; Stage B (`StageBEnhanced`) treats any severe `slot >= 2`
    /// degradation as forcing effective control to `1`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cce30
    #[must_use]
    pub fn effective_control_with_fidelity(
        &self,
        part_damage: &[u8; 8],
        fidelity: crate::fidelity::FidelityMode,
    ) -> u8 {
        let susp = part_damage[1];
        let steer = part_damage[6];
        let severe = if fidelity.fixes_ai_damage_and_injury_bugs() {
            susp >= 2 || steer >= 2
        } else {
            susp == 2 || steer == 2
        };
        if severe {
            return 1;
        }
        (i32::from(self.control) - i32::from(steer) - i32::from(susp)).max(1) as u8
    }

    /// Retail `CAICar::GetEffectivePower` (`rbr_sse_non4gb:0x005cce60`): links slots `3` (Turbo),
    /// `4` (Engine), and `5` (Transmission). Returns `1` on exact `slot == 2`, else
    /// `max(1, power - turbo - engine - trans)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cce60
    #[must_use]
    pub fn effective_power(&self, part_damage: &[u8; 8]) -> u8 {
        self.effective_power_with_fidelity(part_damage, crate::fidelity::FidelityMode::AuthenticNgp75)
    }

    /// Fidelity-aware `CAICar::GetEffectivePower` (`STAGE-B-S4-4`): Stage B treats `slot >= 2`
    /// as severe degradation (`1`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005cce60
    #[must_use]
    pub fn effective_power_with_fidelity(
        &self,
        part_damage: &[u8; 8],
        fidelity: crate::fidelity::FidelityMode,
    ) -> u8 {
        let turbo = part_damage[3];
        let engine = part_damage[4];
        let trans = part_damage[5];
        let severe = if fidelity.fixes_ai_damage_and_injury_bugs() {
            turbo >= 2 || engine >= 2 || trans >= 2
        } else {
            turbo == 2 || engine == 2 || trans == 2
        };
        if severe {
            return 1;
        }
        (i32::from(self.power) - i32::from(turbo) - i32::from(engine) - i32::from(trans)).max(1)
            as u8
    }

    /// Retail `CAICar::GetEffectiveHandling` (`rbr_sse_non4gb:0x005cce90`): links slots `0`
    /// (Tyres), `2` (Brakes), and `7` (Differential). Returns `1` on exact `slot == 2`, else
    /// `max(1, handling - brakes - tyres - diff)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cce90
    #[must_use]
    pub fn effective_handling(&self, part_damage: &[u8; 8]) -> u8 {
        self.effective_handling_with_fidelity(part_damage, crate::fidelity::FidelityMode::AuthenticNgp75)
    }

    /// Fidelity-aware `CAICar::GetEffectiveHandling` (`STAGE-B-S4-4`): Stage B treats `slot >= 2`
    /// as severe degradation (`1`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005cce90
    #[must_use]
    pub fn effective_handling_with_fidelity(
        &self,
        part_damage: &[u8; 8],
        fidelity: crate::fidelity::FidelityMode,
    ) -> u8 {
        let tyres = part_damage[0];
        let brakes = part_damage[2];
        let diff = part_damage[7];
        let severe = if fidelity.fixes_ai_damage_and_injury_bugs() {
            tyres >= 2 || brakes >= 2 || diff >= 2
        } else {
            tyres == 2 || brakes == 2 || diff == 2
        };
        if severe {
            return 1;
        }
        (i32::from(self.handling) - i32::from(brakes) - i32::from(tyres) - i32::from(diff)).max(1)
            as u8
    }
}

/// One 52-byte (`0x34`, 13-int across 5 lines) `ai.ini` Section 8 accident record
/// (`rbr_sse_non4gb:0x005cbec0`).
///
/// Provenance: rbr_sse_non4gb:0x005cbec0, rbr_sse_non4gb:0x005cba10
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AiAccidentEntry {
    /// Cumulative running weight sum (`+0x00`).
    pub cum_weight: u32,
    /// Index (`0..29`) into rally `Misc/ai/acci*.ini` (`+0x04`).
    pub string_id: u32,
    /// Ordered priority list of 8 car part indices (`0..=7`, `+0x08..+0x27`).
    pub damage_part_order: [u8; 8],
    /// When `true` (`+0x28 != 0`), skips heavy damage, driver/codriver injury rolls, and medium damage.
    pub only_light_damage: bool,
    /// Inclusive lower bound for Section 9 mistake-type roll (`+0x2c`).
    pub mistake_low: u32,
    /// Exclusive upper bound for Section 9 mistake-type roll (`+0x30`).
    pub mistake_high: u32,
}

/// One `ai.ini` Section 8 cumulative accident table (`rbr_sse_non4gb:0x005cbec0`, `0x005cba10`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AiAccidentTable {
    pub total_weight: u32,
    pub entries: Vec<AiAccidentEntry>,
}

impl AiAccidentTable {
    /// Retail `rbr_sse_non4gb:0x005cba10` Section 8 accident selection:
    /// `roll = (rand_u15 % total_weight) as i32 - skill_sum + eff_check_val`, returning the first
    /// entry with `cum_weight as i32 >= roll` (fallback last entry).
    ///
    /// Provenance: rbr_sse_non4gb:0x005cba10
    #[must_use]
    pub fn roll(
        &self,
        rand_u15: u32,
        skill_sum: i32,
        eff_check_val: i32,
    ) -> Option<&AiAccidentEntry> {
        if self.entries.is_empty() || self.total_weight == 0 {
            return None;
        }
        let roll = (rand_u15 % self.total_weight) as i32 - skill_sum + eff_check_val;
        self.entries
            .iter()
            .find(|e| e.cum_weight as i32 >= roll)
            .or_else(|| self.entries.last())
    }

    /// Stock `Misc/ai/ai.ini` Section 8 table (30 entries, `total_weight = 30`, identical across
    /// stock RBR and all 7 RSF theme `*_ai.tsv` templates).
    #[must_use]
    pub fn stock_default() -> Self {
        const RAW: [(u32, u32, [u8; 8], bool, u32, u32); 30] = [
            (1, 0, [0, 1, 2, 3, 4, 5, 6, 7], true, 1, 13),
            (2, 1, [0, 1, 2, 3, 4, 5, 6, 7], true, 1, 13),
            (3, 2, [4, 0, 1, 2, 3, 5, 6, 7], true, 1, 13),
            (4, 3, [0, 1, 2, 3, 4, 5, 6, 7], true, 1, 13),
            (5, 4, [0, 1, 2, 3, 4, 5, 6, 7], true, 1, 13),
            (6, 5, [0, 1, 2, 3, 4, 5, 6, 7], true, 1, 13),
            (7, 6, [0, 1, 2, 3, 4, 5, 6, 7], true, 1, 13),
            (8, 7, [0, 1, 2, 3, 4, 5, 6, 7], true, 4, 16),
            (9, 8, [0, 1, 2, 3, 4, 5, 6, 7], true, 4, 16),
            (10, 9, [0, 1, 2, 3, 4, 5, 6, 7], true, 10, 20),
            (11, 10, [1, 0, 2, 3, 4, 5, 6, 7], true, 10, 20),
            (12, 11, [0, 1, 2, 3, 4, 5, 6, 7], true, 10, 22),
            (13, 12, [0, 1, 2, 3, 4, 5, 6, 7], true, 14, 22),
            (14, 13, [4, 3, 5, 0, 1, 2, 6, 7], false, 14, 22),
            (15, 14, [1, 0, 2, 3, 4, 5, 6, 7], false, 16, 22),
            (16, 15, [0, 1, 2, 3, 4, 5, 6, 7], true, 16, 23),
            (17, 16, [0, 2, 5, 3, 4, 1, 6, 7], false, 17, 23),
            (18, 17, [7, 6, 2, 0, 1, 3, 4, 5], false, 18, 23),
            (19, 18, [7, 6, 4, 0, 1, 3, 2, 5], false, 19, 23),
            (20, 19, [4, 0, 1, 2, 3, 7, 5, 6], true, 20, 23),
            (21, 20, [1, 7, 2, 0, 3, 4, 5, 6], false, 21, 23),
            (22, 21, [0, 1, 7, 2, 3, 4, 5, 6], false, 22, 23),
            (23, 22, [0, 1, 5, 2, 3, 4, 7, 6], true, 22, 23),
            (24, 23, [6, 4, 1, 2, 3, 0, 5, 6], false, 19, 23),
            (25, 24, [4, 6, 2, 0, 3, 1, 5, 7], false, 19, 23),
            (26, 25, [1, 7, 2, 0, 3, 4, 5, 6], false, 19, 24),
            (27, 26, [1, 7, 5, 2, 3, 4, 0, 6], false, 19, 25),
            (28, 27, [7, 1, 2, 0, 3, 4, 5, 6], false, 21, 25),
            (29, 28, [0, 1, 2, 3, 4, 5, 6, 7], false, 21, 28),
            (30, 29, [1, 6, 5, 2, 3, 4, 0, 7], false, 21, 30),
        ];
        Self {
            total_weight: 30,
            entries: RAW
                .into_iter()
                .map(
                    |(cum_weight, string_id, damage_part_order, only_light_damage, mistake_low, mistake_high)| {
                        AiAccidentEntry {
                            cum_weight,
                            string_id,
                            damage_part_order,
                            only_light_damage,
                            mistake_low,
                            mistake_high,
                        }
                    },
                )
                .collect(),
        }
    }
}

/// Per-rally localized `bstrings.*` accident headline keys parsed from
/// `Misc/ai/acci{aust,brit,finl,fran,jap,usa}.ini` (`rbr_sse_non4gb:0x005cc580`, `0x005c8a20`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AiAccidentStrings {
    pub keys: Vec<String>,
}

impl AiAccidentStrings {
    /// Parses strictly `count` (`30` in stock RBR) `bstrings` keys (`rbr_sse_non4gb:0x005cc580`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005cc580
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let text = decode_utf8_or_cp1252(bytes);
        let lines: Vec<&str> = text
            .split('$')
            .next()
            .unwrap_or(&text)
            .lines()
            .filter_map(|raw| {
                let s = raw.split(';').next().unwrap_or("").trim();
                if s.is_empty() { None } else { Some(s) }
            })
            .collect();
        let count = lines
            .first()
            .and_then(|l| l.split_whitespace().next())
            .and_then(|t| t.parse::<usize>().ok())
            .ok_or_else(|| FormatError::InvalidData {
                context: "acci*.ini",
                detail: "missing accident string count".to_string(),
            })?;
        let keys = lines
            .iter()
            .skip(1)
            .take(count.min(256))
            .map(|s| (*s).to_string())
            .collect();
        Ok(Self { keys })
    }

    /// Loads `Misc/ai/acci{aust,brit,finl,fran,jap,usa}.ini` from `misc.rbz` matching `rally_name`.
    pub fn load_for_rally(game_root: &Path, rally_name: &str) -> Result<Self> {
        let low = rally_name.to_ascii_lowercase();
        let suffix = if low.contains("aust") {
            "aust"
        } else if low.contains("brit") || low.contains("gb") || low.contains("uk") {
            "brit"
        } else if low.contains("fin") {
            "finl"
        } else if low.contains("fran") {
            "fran"
        } else if low.contains("jap") {
            "jap"
        } else {
            "usa"
        };
        let rbz = crate::vfs::resolve_path_ci(game_root, "misc.rbz")
            .unwrap_or_else(|| game_root.join("misc.rbz"));
        let bytes = read_rbz_entry(&rbz, &format!("Misc/ai/acci{suffix}.ini"))?;
        Self::parse_bytes(&bytes)
    }

    #[must_use]
    pub fn get(&self, string_id: u32) -> Option<&str> {
        self.keys.get(string_id as usize).map(String::as_str)
    }
}

/// Roster of AI rally drivers, teams, and cars loaded from `Misc/ai/aidrv.ini` or
/// `Misc/ai/themes/*_aidrv.tsv` (`RBR!0x005cb670`, `0x005d1080`).
#[derive(Debug, Clone, Default)]
pub struct AiDriverRoster {
    pub drivers: Vec<AiDriverProfile>,
    pub teams: Vec<AiTeamProfile>,
    pub cars: Vec<AiCarProfile>,
}

impl AiDriverRoster {
    /// Parses `Misc/ai/aidrv.ini` or RSF `Misc/ai/themes/*_aidrv.tsv` (`14` drivers, `7` teams,
    /// `8` cars in stock/themed RBR/RSF), honoring retail's `$` EOF sentinel (`RBR!0x005cb6a5`),
    /// `; CarID <u32>` comments, and UTF-8/CP1252 decoding.
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let full_text = decode_utf8_or_cp1252(bytes);
        let text = full_text.split('$').next().unwrap_or(&full_text);
        let mut lines: Vec<(String, Option<u32>)> = Vec::new();
        let mut pending_car_id: Option<u32> = None;
        for raw in text.lines() {
            if let Some(id) = parse_car_id_comment(raw) {
                pending_car_id = Some(id);
            }
            let trimmed = raw.split(';').next().unwrap_or("").trim();
            if !trimmed.is_empty() {
                lines.push((trimmed.to_string(), pending_car_id.take()));
            }
        }
        if lines.is_empty() {
            return Err(FormatError::InvalidData {
                context: "aidrv.ini",
                detail: "empty AI driver file".to_string(),
            });
        }
        let count: usize = lines[0].0.parse().map_err(|_| FormatError::Syntax {
            format: "aidrv.ini",
            line: 1,
            detail: format!("expected driver count, got '{}'", lines[0].0),
        })?;
        let avail_drivers = lines.len().saturating_sub(1) / 14;
        let actual_count = count.min(avail_drivers);
        let mut drivers = Vec::with_capacity(actual_count);
        let mut cursor = 1usize;
        for _ in 0..actual_count {
            let name = lines[cursor].0.clone();
            let photo_id = lines[cursor + 1].0.parse::<i32>().unwrap_or(0);
            let technique = lines[cursor + 2].0.parse::<u8>().unwrap_or(3);
            let temperament = lines[cursor + 3].0.parse::<u8>().unwrap_or(0);
            let gravel_skill = lines[cursor + 4].0.parse::<u8>().unwrap_or(3);
            let tarmac_skill = lines[cursor + 5].0.parse::<u8>().unwrap_or(3);
            let snow_skill = lines[cursor + 6].0.parse::<u8>().unwrap_or(3);
            let wet_skill = lines[cursor + 7].0.parse::<u8>().unwrap_or(3);
            let speed = lines[cursor + 8].0.parse::<u8>().unwrap_or(3);
            let endurance = lines[cursor + 9].0.parse::<u8>().unwrap_or(3);
            let physical_condition = lines[cursor + 10].0.parse::<u8>().unwrap_or(9);
            let history_string_id = lines[cursor + 11].0.parse::<i32>().unwrap_or(0);
            let nationality = lines[cursor + 12].0.parse::<u8>().unwrap_or(0);
            let codriver = lines[cursor + 13].0.clone();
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

        // Section 2: Teams (`RBR!0x005d6e70`). Optional for compact synthetic fixtures.
        let mut teams = Vec::new();
        if cursor < lines.len()
            && let Ok(team_count) = lines[cursor].0.parse::<usize>()
        {
            cursor += 1;
            let capped = team_count.min(64);
            for _ in 0..capped {
                if cursor + 9 >= lines.len() {
                    break;
                }
                let name = lines[cursor].0.clone();
                let budget = lines[cursor + 1].0.parse::<u8>().unwrap_or(3);
                let manager_style = lines[cursor + 2].0.parse::<u8>().unwrap_or(1);
                let mechanics_count = lines[cursor + 3].0.parse::<u8>().unwrap_or(5);
                let engineering_skill = lines[cursor + 4].0.parse::<u8>().unwrap_or(3);
                let num_spec = lines[cursor + 5].0.parse::<usize>().unwrap_or(0);
                cursor += 6;
                let tech_specialities = if num_spec > 0 && cursor < lines.len() {
                    let parts = lines[cursor]
                        .0
                        .split_whitespace()
                        .filter_map(|t| t.parse::<u8>().ok())
                        .collect();
                    cursor += 1;
                    parts
                } else {
                    Vec::new()
                };
                if cursor >= lines.len() {
                    break;
                }
                let num_diff = lines[cursor].0.parse::<usize>().unwrap_or(0);
                cursor += 1;
                let tech_difficulties = if num_diff > 0 && cursor < lines.len() {
                    let parts = lines[cursor]
                        .0
                        .split_whitespace()
                        .filter_map(|t| t.parse::<u8>().ok())
                        .collect();
                    cursor += 1;
                    parts
                } else {
                    Vec::new()
                };
                if cursor + 2 >= lines.len() {
                    break;
                }
                let history_string_id = lines[cursor].0.parse::<i32>().unwrap_or(0);
                let manager_nationality = lines[cursor + 1].0.parse::<u8>().unwrap_or(0);
                let manager_name = lines[cursor + 2].0.clone();
                cursor += 3;
                teams.push(AiTeamProfile {
                    name,
                    budget,
                    manager_style,
                    mechanics_count,
                    engineering_skill,
                    tech_specialities,
                    tech_difficulties,
                    history_string_id,
                    manager_nationality,
                    manager_name,
                });
            }
        }

        // Section 3: Cars (`RBR!0x005cd020`, 8 slots `0..=7`). Optional for compact synthetic fixtures.
        let mut cars = Vec::new();
        if cursor < lines.len()
            && let Ok(car_count) = lines[cursor].0.parse::<usize>()
        {
            cursor += 1;
            let capped = car_count.min(64);
            for _ in 0..capped {
                if cursor + 4 >= lines.len() {
                    break;
                }
                let (ref name, car_id) = lines[cursor];
                let control = lines[cursor + 1].0.parse::<u8>().unwrap_or(3);
                let power = lines[cursor + 2].0.parse::<u8>().unwrap_or(3);
                let handling = lines[cursor + 3].0.parse::<u8>().unwrap_or(3);
                let durability = lines[cursor + 4].0.parse::<u8>().unwrap_or(3);
                cursor += 5;
                cars.push(AiCarProfile {
                    car_id,
                    name: name.clone(),
                    control,
                    power,
                    handling,
                    durability,
                });
            }
        }

        Ok(Self {
            drivers,
            teams,
            cars,
        })
    }

    /// Maps 0-based driver index to their retail `(team, car)` assignment (`RBR!0x005d1080`:
    /// 2 drivers per team, teams `0..7` assigned to car slots `[0, 1, 3, 4, 5, 6, 7]` skipping Slot 2).
    #[must_use]
    pub fn driver_team_and_car(
        &self,
        driver_idx: usize,
    ) -> (Option<&AiTeamProfile>, Option<&AiCarProfile>) {
        let team_idx = driver_idx / 2;
        let team = self.teams.get(team_idx);
        let car = AI_TEAM_CAR_SLOTS
            .get(team_idx)
            .and_then(|&slot| self.cars.get(slot))
            .or_else(|| self.cars.get(team_idx));
        (team, car)
    }

    pub fn load_from_misc_rbz(game_root: &Path) -> Result<Self> {
        let rbz = crate::vfs::resolve_path_ci(game_root, "misc.rbz")
            .unwrap_or_else(|| game_root.join("misc.rbz"));
        let bytes = read_rbz_entry(&rbz, "Misc/ai/aidrv.ini")?;
        Self::parse_bytes(&bytes)
    }
}

fn parse_car_id_comment(raw_line: &str) -> Option<u32> {
    let trimmed = raw_line.trim_start();
    let after_semi = trimmed.strip_prefix(';')?;
    let rest = after_semi.trim_start();
    let lower = rest.to_ascii_lowercase();
    let after_key = lower.strip_prefix("carid")?;
    let tail = after_key.trim_start_matches([' ', '\t', ':', '=']);
    let digits: String = tail.chars().take_while(char::is_ascii_digit).collect();
    if digits.is_empty() {
        None
    } else {
        digits.parse::<u32>().ok()
    }
}

/// One driver temperament row from `Misc/ai/ai.ini` (`0=Aggressive..4=Perfectionist`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiTemperamentParams {
    pub accident_chance: f32,
    pub inspired_chance: f32,
    pub mood_resist: [f32; 5],
}

/// One mistake severity tier from `Misc/ai/ai.ini` (`0x005cc230`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiMistakeType {
    pub max_roll: u8,
    pub desc_string_id: i32,
    pub min_penalty_s: f32,
    pub max_penalty_s: f32,
    pub light_dmg_prob: u8,
    pub med_dmg_prob: u8,
    pub heavy_dmg_prob: u8,
    pub injury_delta: i8,
}

/// One of the 3 sections for a classic stage inside `Misc/ai/ai.ini` / `*_ai.tsv` (`RBR!0x005cb2b0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiTrackSection {
    /// Cumulative PAR time at the end of this section (`None` for `#SPLIT1_TIME#`/`#SPLIT2_TIME#`/`#FINISH_TIME#` templates).
    pub par_cum_s: Option<f32>,
    /// Retail material index: `0 = Gravel`, `1 = Tarmac`, `2 = Ice/Snow`.
    pub material: u8,
    /// Two `(check_type, check_value)` pairs (`type: 0=Curves, 1=Rough, 2=Obstacles, 3=Straights`; `val: 1..=5`).
    pub checks: [(u8, u8); 2],
    pub acc_table: u8,
}

/// One 3-section stage block inside `Misc/ai/ai.ini` / `*_ai.tsv`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiTrackConfig {
    pub stage_id: u32,
    pub default_wet: bool,
    pub sections: [AiTrackSection; 3],
}

impl AiTrackConfig {
    /// Returns the 3 per-section PAR durations `(s1, s2 - s1, finish - s2)` (`RBR!0x005cb444`)
    /// when all 3 cumulative PAR times are concrete and monotonic.
    #[must_use]
    pub fn sector_par_durations_s(&self) -> Option<[f32; 3]> {
        let c0 = self.sections[0].par_cum_s?;
        let c1 = self.sections[1].par_cum_s?;
        let c2 = self.sections[2].par_cum_s?;
        if !(c0.is_finite() && c1.is_finite() && c2.is_finite() && c0 > 0.0 && c1 > c0 && c2 > c1)
        {
            return None;
        }
        Some([c0, c1 - c0, c2 - c1])
    }
}

/// Master retail AI simulation table parsed from `Misc/ai/ai.ini` or RSF `*_ai.tsv`
/// (`RBR!0x005caa70`).
#[derive(Debug, Clone, PartialEq)]
pub struct AiSimConfig {
    pub mistake_table: [[u8; 18]; 5],
    pub skill_check_modifiers: [i8; 5],
    pub par_time_low: [f32; 5],
    pub par_time_high: [f32; 5],
    /// Section 4a (`+0x1a4`, `0x005c91c0`): 8 driver injury roll thresholds `[0,8,11,14,16,18,19,20]`.
    pub driver_injury_thresholds: [u8; 8],
    /// Section 4b (`+0x1c4`, `0x005c91f0`): 8 codriver injury roll thresholds `[0,8,11,14,16,18,19,20]`.
    pub codriver_injury_thresholds: [u8; 8],
    pub tech_speciality_ignore_pct: u8,
    /// Section 6a (`+0x1e8`, `0x005c9ec0`): per-part AI repair base monetary cost `[5,5,5,10,15,15,10,10]`.
    pub part_repair_values: [u32; 8],
    /// Section 6a (`+0x208`, `0x005c9ec0`): per-part AI repair base duration in minutes `[5,5,5,10,20,25,10,15]`.
    pub part_repair_times_min: [u32; 8],
    /// Section 6b (`+0x228`, `0x005c9130`): 1-based hit blow limits for tiers 1..=3 (`[2, 2, 1]`).
    pub damage_blow_limits: [u8; 3],
    /// Section 6c (`+0x234/+0x240`, `0x005c9140`): `(base_pct, dur_mod)` for tiers 1..=3 (`[(20,1),(70,10),(100,10)]`).
    pub breakdown_ratios: [(i32, i32); 3],
    pub temperaments: [AiTemperamentParams; 5],
    /// Section 8 (`+0x2d8/+0x2dc`, `0x005cbec0`): cumulative accident tables.
    pub accident_tables: Vec<AiAccidentTable>,
    pub mistake_types: Vec<AiMistakeType>,
    /// `CAICarDmgPenaltyTable` (`RBR!0x005caa70`): `(damage_sum, penalty_s)`.
    pub damage_penalties: Vec<(u32, f32)>,
    pub tracks: BTreeMap<u32, AiTrackConfig>,
}

impl Default for AiSimConfig {
    /// Authentic stock `Misc/ai/ai.ini` defaults so synthetic tests and fallbacks match retail RBR.
    fn default() -> Self {
        Self {
            mistake_table: [
                [20, 15, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 1, 1, 1, 1, 1, 1],
                [25, 25, 23, 20, 17, 15, 12, 10, 8, 7, 5, 3, 2, 1, 1, 1, 1, 1],
                [30, 30, 29, 26, 23, 20, 17, 13, 10, 9, 7, 5, 3, 2, 1, 1, 1, 1],
                [35, 35, 30, 27, 25, 23, 20, 17, 15, 12, 10, 7, 5, 4, 3, 2, 1, 1],
                [45, 40, 35, 30, 27, 25, 23, 22, 20, 18, 15, 13, 10, 8, 5, 3, 2, 1],
            ],
            skill_check_modifiers: [-3, -1, 0, 1, 3],
            par_time_low: [-0.05, -0.11, -0.15, -0.22, -0.30],
            par_time_high: [4.225, 2.425, 0.975, 0.50, 0.20],
            driver_injury_thresholds: [0, 8, 11, 14, 16, 18, 19, 20],
            codriver_injury_thresholds: [0, 8, 11, 14, 16, 18, 19, 20],
            tech_speciality_ignore_pct: 50,
            part_repair_values: [5, 5, 5, 10, 15, 15, 10, 10],
            part_repair_times_min: [5, 5, 5, 10, 20, 25, 10, 15],
            damage_blow_limits: [2, 2, 1],
            breakdown_ratios: [(20, 1), (70, 10), (100, 10)],
            temperaments: [
                AiTemperamentParams {
                    accident_chance: 1.6,
                    inspired_chance: 3.5,
                    mood_resist: [0.0, 0.5, 0.0, 0.0, 0.0],
                },
                AiTemperamentParams {
                    accident_chance: 0.8,
                    inspired_chance: 0.5,
                    mood_resist: [0.5, 0.0, 0.0, 0.0, 0.0],
                },
                AiTemperamentParams {
                    accident_chance: 0.25,
                    inspired_chance: 0.0,
                    mood_resist: [0.0; 5],
                },
                AiTemperamentParams {
                    accident_chance: 2.0,
                    inspired_chance: 5.5,
                    mood_resist: [0.5, 0.5, 1.0, 0.5, 0.5],
                },
                AiTemperamentParams {
                    accident_chance: 1.2,
                    inspired_chance: 1.3,
                    mood_resist: [0.0; 5],
                },
            ],
            accident_tables: vec![AiAccidentTable::stock_default()],
            mistake_types: vec![
                AiMistakeType { max_roll: 10, desc_string_id: 0, min_penalty_s: 0.5, max_penalty_s: 4.5, light_dmg_prob: 50, med_dmg_prob: 0, heavy_dmg_prob: 0, injury_delta: -25 },
                AiMistakeType { max_roll: 12, desc_string_id: 0, min_penalty_s: 1.0, max_penalty_s: 6.5, light_dmg_prob: 70, med_dmg_prob: 5, heavy_dmg_prob: 0, injury_delta: -5 },
                AiMistakeType { max_roll: 14, desc_string_id: 0, min_penalty_s: 3.0, max_penalty_s: 10.5, light_dmg_prob: 70, med_dmg_prob: 20, heavy_dmg_prob: 1, injury_delta: -4 },
                AiMistakeType { max_roll: 16, desc_string_id: 0, min_penalty_s: 3.5, max_penalty_s: 16.5, light_dmg_prob: 40, med_dmg_prob: 30, heavy_dmg_prob: 10, injury_delta: -1 },
                AiMistakeType { max_roll: 18, desc_string_id: 0, min_penalty_s: 4.0, max_penalty_s: 35.0, light_dmg_prob: 50, med_dmg_prob: 40, heavy_dmg_prob: 50, injury_delta: 0 },
                AiMistakeType { max_roll: 20, desc_string_id: 0, min_penalty_s: 6.0, max_penalty_s: 75.0, light_dmg_prob: 50, med_dmg_prob: 50, heavy_dmg_prob: 50, injury_delta: 1 },
                AiMistakeType { max_roll: 21, desc_string_id: 0, min_penalty_s: 18.0, max_penalty_s: 120.0, light_dmg_prob: 40, med_dmg_prob: 60, heavy_dmg_prob: 70, injury_delta: 2 },
                AiMistakeType { max_roll: 22, desc_string_id: 0, min_penalty_s: 50.0, max_penalty_s: 220.0, light_dmg_prob: 40, med_dmg_prob: 70, heavy_dmg_prob: 80, injury_delta: 3 },
                AiMistakeType { max_roll: 23, desc_string_id: 0, min_penalty_s: 50.0, max_penalty_s: 340.0, light_dmg_prob: 30, med_dmg_prob: 50, heavy_dmg_prob: 100, injury_delta: 4 },
                AiMistakeType { max_roll: 24, desc_string_id: 0, min_penalty_s: -1.0, max_penalty_s: -1.0, light_dmg_prob: 0, med_dmg_prob: 0, heavy_dmg_prob: 80, injury_delta: 5 },
                AiMistakeType { max_roll: 25, desc_string_id: 0, min_penalty_s: -1.0, max_penalty_s: -1.0, light_dmg_prob: 0, med_dmg_prob: 0, heavy_dmg_prob: 90, injury_delta: 5 },
            ],
            damage_penalties: vec![
                (0, 0.0),
                (1, 0.5),
                (2, 1.5),
                (3, 3.5),
                (4, 4.5),
                (5, 6.5),
                (6, 7.5),
                (7, 8.5),
                (8, 9.5),
                (9, 10.5),
                (10, 11.5),
            ],
            tracks: BTreeMap::new(),
        }
    }
}

impl AiSimConfig {
    /// Parses `Misc/ai/ai.ini` or an RSF `<Theme>_ai.tsv` template (`RBR!0x005caa70`).
    ///
    /// Accepts both concrete `MM:SS:CC` PAR times (stock `ai.ini`) and `#SPLIT1_TIME#` /
    /// `#SPLIT2_TIME#` / `#FINISH_TIME#` placeholders (RSF theme `*_ai.tsv`).
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let full_text = decode_utf8_or_cp1252(bytes);
        let text = full_text.split('$').next().unwrap_or(&full_text);
        let lines: Vec<String> = text
            .lines()
            .filter_map(|raw| {
                let s = raw.split(';').next().unwrap_or("").trim();
                if s.is_empty() {
                    None
                } else {
                    Some(s.to_string())
                }
            })
            .collect();
        if lines.len() < 40 {
            return Err(FormatError::InvalidData {
                context: "ai.ini",
                detail: format!("truncated ai.ini ({} data lines)", lines.len()),
            });
        }
        let mut cfg = Self::default();
        let mut cur = 0usize;
        let next_line = |c: &mut usize| -> Option<&str> {
            let line = lines.get(*c)?;
            *c += 1;
            Some(line.as_str())
        };

        // 1. 5x18 mistake table.
        for row in &mut cfg.mistake_table {
            let Some(l) = next_line(&mut cur) else {
                break;
            };
            for (dst, tok) in row.iter_mut().zip(l.split_whitespace()) {
                if let Ok(v) = tok.parse::<u8>() {
                    *dst = v;
                }
            }
        }
        // 2. 5 skill check modifiers.
        if let Some(l) = next_line(&mut cur) {
            for (dst, tok) in cfg.skill_check_modifiers.iter_mut().zip(l.split_whitespace()) {
                if let Ok(v) = tok.parse::<i8>() {
                    *dst = v;
                }
            }
        }
        // 3. par_time_low[5] & par_time_high[5].
        if let Some(l) = next_line(&mut cur) {
            for (dst, tok) in cfg.par_time_low.iter_mut().zip(l.split_whitespace()) {
                if let Ok(v) = tok.parse::<f32>()
                    && v.is_finite()
                {
                    *dst = v;
                }
            }
        }
        if let Some(l) = next_line(&mut cur) {
            for (dst, tok) in cfg.par_time_high.iter_mut().zip(l.split_whitespace()) {
                if let Ok(v) = tok.parse::<f32>()
                    && v.is_finite()
                {
                    *dst = v;
                }
            }
        }
        // 4. 8 driver + 8 codriver injury thresholds (`0x005caa70`, `0x005c91c0`, `0x005c91f0`).
        for dst in &mut cfg.driver_injury_thresholds {
            if let Some(l) = next_line(&mut cur)
                && let Ok(v) = l.parse::<u8>()
            {
                *dst = v;
            }
        }
        for dst in &mut cfg.codriver_injury_thresholds {
            if let Some(l) = next_line(&mut cur)
                && let Ok(v) = l.parse::<u8>()
            {
                *dst = v;
            }
        }
        // 5. tech_speciality_ignore_pct.
        if let Some(l) = next_line(&mut cur)
            && let Ok(v) = l.parse::<u8>()
        {
            cfg.tech_speciality_ignore_pct = v;
        }
        // 6. 8 car part repair `(value, time_min)` + 3 blow limits + 3 `(base_pct, dur_mod)` pairs.
        for i in 0..8 {
            if let Some(l) = next_line(&mut cur) {
                let mut toks = l.split_whitespace();
                if let Some(v) = toks.next().and_then(|t| t.parse::<u32>().ok()) {
                    cfg.part_repair_values[i] = v;
                }
                if let Some(t) = toks.next().and_then(|t| t.parse::<u32>().ok()) {
                    cfg.part_repair_times_min[i] = t;
                }
            }
        }
        for dst in &mut cfg.damage_blow_limits {
            if let Some(l) = next_line(&mut cur)
                && let Ok(v) = l.parse::<u8>()
            {
                *dst = v;
            }
        }
        for dst in &mut cfg.breakdown_ratios {
            let base = next_line(&mut cur)
                .and_then(|s| s.parse::<i32>().ok())
                .unwrap_or(dst.0);
            let dur_mod = next_line(&mut cur)
                .and_then(|s| s.parse::<i32>().ok())
                .unwrap_or(dst.1);
            *dst = (base, dur_mod);
        }
        // 7. 5 temperaments × 3 lines.
        for temp in &mut cfg.temperaments {
            let acc = next_line(&mut cur)
                .and_then(|s| s.parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(temp.accident_chance);
            let insp = next_line(&mut cur)
                .and_then(|s| s.parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(temp.inspired_chance);
            let mut mood = temp.mood_resist;
            if let Some(l) = next_line(&mut cur) {
                for (dst, tok) in mood.iter_mut().zip(l.split_whitespace()) {
                    if let Ok(v) = tok.parse::<f32>()
                        && v.is_finite()
                    {
                        *dst = v;
                    }
                }
            }
            *temp = AiTemperamentParams {
                accident_chance: acc,
                inspired_chance: insp,
                mood_resist: mood,
            };
        }
        // 8. Accident tables (`rbr_sse_non4gb:0x005cbec0`: 13 ints / 52 B across 5 lines per entry).
        if let Some(l) = next_line(&mut cur)
            && let Ok(num_tables) = l.parse::<usize>()
        {
            let mut tables = Vec::with_capacity(num_tables.min(32));
            for _ in 0..num_tables.min(32) {
                let Some(el) = next_line(&mut cur) else {
                    break;
                };
                let n = el.parse::<usize>().unwrap_or(0).min(512);
                let mut entries = Vec::with_capacity(n);
                let mut cum_weight = 0u32;
                for _ in 0..n {
                    if cur + 4 >= lines.len() {
                        cur = lines.len();
                        break;
                    }
                    let prob = lines[cur].parse::<u32>().unwrap_or(1);
                    cum_weight = cum_weight.saturating_add(prob);
                    let string_id = lines[cur + 1].parse::<u32>().unwrap_or(0);
                    let mut damage_part_order = [0u8, 1, 2, 3, 4, 5, 6, 7];
                    for (dst, tok) in damage_part_order
                        .iter_mut()
                        .zip(lines[cur + 2].split_whitespace())
                    {
                        if let Ok(p) = tok.parse::<u8>() {
                            *dst = p.min(7);
                        }
                    }
                    let only_light_damage = lines[cur + 3].parse::<u32>().unwrap_or(0) != 0;
                    let mut rtoks = lines[cur + 4].split_whitespace();
                    let mistake_low = rtoks
                        .next()
                        .and_then(|t| t.parse::<u32>().ok())
                        .unwrap_or(1);
                    let mistake_high = rtoks
                        .next()
                        .and_then(|t| t.parse::<u32>().ok())
                        .unwrap_or(mistake_low.saturating_add(1))
                        .max(mistake_low.saturating_add(1));
                    cur += 5;
                    entries.push(AiAccidentEntry {
                        cum_weight,
                        string_id,
                        damage_part_order,
                        only_light_damage,
                        mistake_low,
                        mistake_high,
                    });
                }
                tables.push(AiAccidentTable {
                    total_weight: cum_weight,
                    entries,
                });
            }
            if !tables.is_empty() {
                cfg.accident_tables = tables;
            }
        }
        // 9. Mistake type table (`num_entries`, each 7 lines).
        if let Some(l) = next_line(&mut cur)
            && let Ok(num_mistakes) = l.parse::<usize>()
        {
            let mut parsed = Vec::with_capacity(num_mistakes.min(64));
            for _ in 0..num_mistakes.min(64) {
                if cur + 6 >= lines.len() {
                    break;
                }
                let max_roll = lines[cur].parse::<u8>().unwrap_or(10);
                let desc_string_id = lines[cur + 1].parse::<i32>().unwrap_or(0);
                let mut pen_toks = lines[cur + 2].split_whitespace();
                let min_penalty_s = pen_toks
                    .next()
                    .and_then(|t| t.parse::<f32>().ok())
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.5);
                let max_penalty_s = pen_toks
                    .next()
                    .and_then(|t| t.parse::<f32>().ok())
                    .filter(|v| v.is_finite())
                    .unwrap_or(min_penalty_s);
                let light_dmg_prob = lines[cur + 3].parse::<u8>().unwrap_or(0);
                let med_dmg_prob = lines[cur + 4].parse::<u8>().unwrap_or(0);
                let heavy_dmg_prob = lines[cur + 5].parse::<u8>().unwrap_or(0);
                let injury_delta = lines[cur + 6].parse::<i8>().unwrap_or(0);
                cur += 7;
                parsed.push(AiMistakeType {
                    max_roll,
                    desc_string_id,
                    min_penalty_s,
                    max_penalty_s,
                    light_dmg_prob,
                    med_dmg_prob,
                    heavy_dmg_prob,
                    injury_delta,
                });
            }
            if !parsed.is_empty() {
                cfg.mistake_types = parsed;
            }
        }
        // 10. Car damage time penalties (`CAICarDmgPenaltyTable` `0x005c9240`).
        if let Some(l) = next_line(&mut cur)
            && let Ok(num_dmg) = l.parse::<usize>()
        {
            let mut penalties = Vec::with_capacity(num_dmg.min(64));
            for _ in 0..num_dmg.min(64) {
                let Some(dl) = next_line(&mut cur) else {
                    break;
                };
                let mut toks = dl.split_whitespace();
                if let (Some(k), Some(t)) = (toks.next(), toks.next())
                    && let (Ok(dmg_sum), Some(pen_s)) = (k.parse::<u32>(), parse_mm_ss_cc(t))
                {
                    penalties.push((dmg_sum, pen_s));
                }
            }
            if !penalties.is_empty() {
                cfg.damage_penalties = penalties;
            }
        }
        // 11. Track blocks (`num_tracks`, each: `stage_id`, `wet_flag`, 3 × 7 section lines).
        if let Some(l) = next_line(&mut cur)
            && let Ok(num_tracks) = l.parse::<usize>()
        {
            for _ in 0..num_tracks.min(256) {
                if cur + 22 >= lines.len() {
                    break;
                }
                let Ok(stage_id) = lines[cur].parse::<u32>() else {
                    break;
                };
                let default_wet = lines[cur + 1].parse::<u8>().unwrap_or(0) != 0;
                cur += 2;
                let mut sections = [AiTrackSection {
                    par_cum_s: None,
                    material: 0,
                    checks: [(0, 3), (0, 3)],
                    acc_table: 0,
                }; 3];
                for sec in &mut sections {
                    let par_cum_s = parse_mm_ss_cc(&lines[cur]);
                    let material = lines[cur + 1].parse::<u8>().unwrap_or(0).min(2);
                    let c0_t = lines[cur + 2].parse::<u8>().unwrap_or(0).min(3);
                    let c0_v = lines[cur + 3].parse::<u8>().unwrap_or(3).clamp(1, 5);
                    let c1_t = lines[cur + 4].parse::<u8>().unwrap_or(0).min(3);
                    let c1_v = lines[cur + 5].parse::<u8>().unwrap_or(3).clamp(1, 5);
                    let acc_table = lines[cur + 6].parse::<u8>().unwrap_or(0);
                    cur += 7;
                    *sec = AiTrackSection {
                        par_cum_s,
                        material,
                        checks: [(c0_t, c0_v), (c1_t, c1_v)],
                        acc_table,
                    };
                }
                cfg.tracks.insert(
                    stage_id,
                    AiTrackConfig {
                        stage_id,
                        default_wet,
                        sections,
                    },
                );
            }
        }

        Ok(cfg)
    }

    pub fn load_from_misc_rbz(game_root: &Path) -> Result<Self> {
        let rbz = crate::vfs::resolve_path_ci(game_root, "misc.rbz")
            .unwrap_or_else(|| game_root.join("misc.rbz"));
        let bytes = read_rbz_entry(&rbz, "Misc/ai/ai.ini")?;
        Self::parse_bytes(&bytes)
    }

    /// Extracts all stages with concrete `MM:SS:CC` PAR times (stock `Misc/ai/ai.ini`) into a
    /// [`StageParTimes`] lookup table.
    #[must_use]
    pub fn stage_par_times(&self) -> StageParTimes {
        let mut entries = BTreeMap::new();
        for (&stage_id, trk) in &self.tracks {
            if let (Some(cp1_s), Some(cp2_s), Some(finish_s)) = (
                trk.sections[0].par_cum_s,
                trk.sections[1].par_cum_s,
                trk.sections[2].par_cum_s,
            ) && cp1_s.is_finite()
                && cp2_s.is_finite()
                && finish_s.is_finite()
                && cp1_s > 0.0
                && cp2_s > cp1_s
                && finish_s > cp2_s
            {
                entries.insert(
                    stage_id,
                    StageParTime {
                        stage_id,
                        cp1_s,
                        cp2_s,
                        finish_s,
                    },
                );
            }
        }
        StageParTimes { entries }
    }

    /// Looks up the retail `CAICarDmgPenaltyTable` time loss (s) for excess car part damage
    /// (`rbr_sse_non4gb:0x005c9da1`: first entry with `threshold >= excess_damage`, fallback last).
    ///
    /// Provenance: rbr_sse_non4gb:0x005ca940, rbr_sse_non4gb:0x005c9d95
    #[must_use]
    pub fn damage_penalty_s(&self, excess_damage: u32) -> f32 {
        if excess_damage == 0 || self.damage_penalties.is_empty() {
            return 0.0;
        }
        self.damage_penalties
            .iter()
            .find(|&&(threshold, _)| threshold >= excess_damage)
            .or_else(|| self.damage_penalties.last())
            .map_or(0.0, |&(_, pen_s)| pen_s)
    }

    /// Retail `rbr_sse_non4gb:0x005c9130`: 1-based blow limit for damage tier `1..=3` (`[2, 2, 1]`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005c9130
    #[must_use]
    pub fn blow_limit_for_tier(&self, tier: u8) -> u8 {
        let idx = usize::from(tier.clamp(1, 3) - 1);
        self.damage_blow_limits[idx]
    }

    /// Retail `rbr_sse_non4gb:0x005c9140`: 1-based `(base_pct, dur_mod)` breakdown chance table
    /// for damage tier `1..=3` (`[(20, 1), (70, 10), (100, 10)]`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005c9140
    #[must_use]
    pub fn breakdown_ratio_for_tier(&self, tier: u8) -> (i32, i32) {
        let idx = usize::from(tier.clamp(1, 3) - 1);
        self.breakdown_ratios[idx]
    }

    /// Retail `rbr_sse_non4gb:0x005c91c0`: scans Section 4a driver injury thresholds for the first
    /// `entry >= roll` (returns `0..=7`, fallback `7`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005c91c0
    #[must_use]
    pub fn lookup_driver_injury(&self, roll: i32) -> u8 {
        for (i, &t) in self.driver_injury_thresholds.iter().enumerate() {
            if i32::from(t) >= roll {
                return i as u8;
            }
        }
        7
    }

    /// Retail `rbr_sse_non4gb:0x005c91f0`: scans Section 4b codriver injury thresholds for the first
    /// `entry >= roll` (returns `0..=7`, fallback `7`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005c91f0
    #[must_use]
    pub fn lookup_codriver_injury(&self, roll: i32) -> u8 {
        for (i, &t) in self.codriver_injury_thresholds.iter().enumerate() {
            if i32::from(t) >= roll {
                return i as u8;
            }
        }
        7
    }

    /// Retail `rbr_sse_non4gb:0x005c9190`: manager mood transition resistance `[cur_mood][target_mood]`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005c9190
    #[must_use]
    pub fn mood_resistance(&self, cur_mood: u8, target_mood: u8) -> f32 {
        let c = usize::from(cur_mood.min(4));
        let t = usize::from(target_mood.min(4));
        self.temperaments[c].mood_resist[t]
    }

    /// Retail `rbr_sse_non4gb:0x005cbb10`: scans Section 9 `mistake_types` for the first entry
    /// with `max_roll >= roll`, falling back to the last entry.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cbb10
    #[must_use]
    pub fn lookup_mistake_type(&self, roll: u32) -> Option<&AiMistakeType> {
        self.mistake_types
            .iter()
            .find(|m| u32::from(m.max_roll) >= roll)
            .or_else(|| self.mistake_types.last())
    }
}

/// 12-level RSF AI theme par times matrix parsed from `Misc/ai/themes/<Theme>_aitimes.tsv`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AiThemeTimes {
    /// Sorted ascending difficulty levels present in this TSV (shipped: `[0, 3, ..., 33]`).
    pub levels: Vec<u8>,
    /// Stage par times keyed by `(stage_id, difficulty_level)`.
    pub entries: BTreeMap<(u32, u8), StageParTime>,
}

impl AiThemeTimes {
    /// Parses `<Theme>_aitimes.tsv` by keying off Line 2 `{L}_S1` / `{L}_S2` / `{L}_FINISH`
    /// headers (immune to Line 1 trailing-tab column count differences in `WRC1981` vs `WRC1994`).
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let text = decode_utf8_or_cp1252(bytes);
        let mut raw_lines = text.lines().filter(|l| !l.trim().is_empty());
        // Skip Line 1 (`;<Theme>ai\t33...`) if it starts with ';', else treat it as the header row.
        let first = raw_lines.next().ok_or_else(|| FormatError::InvalidData {
            context: "aitimes.tsv",
            detail: "empty aitimes.tsv".to_string(),
        })?;
        let header_line = if first.trim_start().starts_with(';') {
            raw_lines.next().ok_or_else(|| FormatError::InvalidData {
                context: "aitimes.tsv",
                detail: "missing header row in aitimes.tsv".to_string(),
            })?
        } else {
            first
        };

        // Map column indices for each difficulty level `{L}_S1`, `{L}_S2`, `{L}_FINISH`.
        let mut level_cols: BTreeMap<u8, [Option<usize>; 3]> = BTreeMap::new();
        for (col_idx, raw_col) in header_line.split('\t').enumerate() {
            let col = raw_col.trim();
            if col.eq_ignore_ascii_case("ID") || col.is_empty() {
                continue;
            }
            if let Some((lvl_str, slot_str)) = col.split_once('_')
                && let Ok(lvl) = lvl_str.parse::<u8>()
            {
                let slot = match slot_str.to_ascii_uppercase().as_str() {
                    "S1" => Some(0),
                    "S2" => Some(1),
                    "FINISH" => Some(2),
                    _ => None,
                };
                if let Some(s_idx) = slot {
                    level_cols.entry(lvl).or_insert([None; 3])[s_idx] = Some(col_idx);
                }
            }
        }
        let complete_levels: Vec<(u8, [usize; 3])> = level_cols
            .into_iter()
            .filter_map(|(lvl, cols)| match cols {
                [Some(c0), Some(c1), Some(c2)] => Some((lvl, [c0, c1, c2])),
                _ => None,
            })
            .collect();
        if complete_levels.is_empty() {
            return Err(FormatError::InvalidData {
                context: "aitimes.tsv",
                detail: "no complete {L}_S1/{L}_S2/{L}_FINISH difficulty columns found".to_string(),
            });
        }

        let mut entries = BTreeMap::new();
        for row in raw_lines {
            let trimmed = row.trim();
            if trimmed.is_empty() || trimmed.starts_with(';') || trimmed == "$" {
                continue;
            }
            let cols: Vec<&str> = row.split('\t').collect();
            let Some(stage_id) = cols.first().and_then(|c| c.trim().parse::<u32>().ok()) else {
                continue;
            };
            for &(lvl, [c0, c1, c2]) in &complete_levels {
                if let (Some(cp1_s), Some(cp2_s), Some(finish_s)) = (
                    cols.get(c0).and_then(|s| parse_mm_ss_cc(s)),
                    cols.get(c1).and_then(|s| parse_mm_ss_cc(s)),
                    cols.get(c2).and_then(|s| parse_mm_ss_cc(s)),
                ) && cp1_s.is_finite()
                    && cp2_s.is_finite()
                    && finish_s.is_finite()
                    && cp1_s > 0.0
                    && cp2_s > cp1_s
                    && finish_s > cp2_s
                {
                    entries.insert(
                        (stage_id, lvl),
                        StageParTime {
                            stage_id,
                            cp1_s,
                            cp2_s,
                            finish_s,
                        },
                    );
                }
            }
        }

        Ok(Self {
            levels: complete_levels.into_iter().map(|(l, _)| l).collect(),
            entries,
        })
    }

    /// Snaps `level` to the nearest available difficulty level in this theme TSV.
    #[must_use]
    pub fn nearest_level(&self, level: u8) -> u8 {
        self.levels
            .iter()
            .copied()
            .min_by_key(|&l| l.abs_diff(level))
            .unwrap_or(DEFAULT_AI_THEME_DIFFICULTY)
    }

    /// Extracts a [`StageParTimes`] table for all stages at the nearest available `level`.
    #[must_use]
    pub fn par_times_for_level(&self, level: u8) -> StageParTimes {
        let snapped = self.nearest_level(level);
        let mut out = BTreeMap::new();
        for (&(stage_id, lvl), &pt) in &self.entries {
            if lvl == snapped {
                out.insert(stage_id, pt);
            }
        }
        StageParTimes { entries: out }
    }

    /// Computes the median finish-time ratio `theme_finish / stock_finish` across all shared
    /// classic stages at `level` (e.g. `~0.85` for `WRC2019` L33, `~1.08` for `106Cup` L18),
    /// used to scale synthetic PAR times for BTB/RSF stages accurately.
    #[must_use]
    pub fn pace_ratio_vs_stock(&self, level: u8, stock_par: &StageParTimes) -> f32 {
        let themed = self.par_times_for_level(level);
        let mut ratios: Vec<f32> = themed
            .entries
            .iter()
            .filter_map(|(&stage_id, pt)| {
                let stock = stock_par.get(stage_id)?;
                if stock.finish_s > 1.0 && pt.finish_s > 1.0 {
                    let r = pt.finish_s / stock.finish_s;
                    if r.is_finite() { Some(r) } else { None }
                } else {
                    None
                }
            })
            .collect();
        if ratios.is_empty() {
            return 1.0;
        }
        ratios.sort_by(f32::total_cmp);
        let mid = ratios.len() / 2;
        let median = if ratios.len() % 2 == 1 {
            ratios[mid]
        } else {
            0.5 * (ratios[mid - 1] + ratios[mid])
        };
        median.clamp(0.70, 1.40)
    }
}

/// One selectable offline AI Theme Pack (`"stock"` from `misc.rbz`, or a shipped/user-dropped
/// `Misc/ai/themes/<Stem>_{ai,aidrv,aitimes}.tsv` pack).
#[derive(Debug, Clone)]
pub struct AiThemePack {
    pub id: String,
    pub display_name: String,
    pub author: String,
    pub is_stock: bool,
    pub readme_excerpt: Option<String>,
    pub roster: AiDriverRoster,
    pub ai_config: AiSimConfig,
    pub times: Option<AiThemeTimes>,
    pub available_levels: Vec<u8>,
}

/// Catalog of all discovered AI themes (index `0` is always Stock RBR 2004, followed by
/// alphabetically sorted themes from `Misc/ai/themes/`).
#[derive(Debug, Clone)]
pub struct AiThemeCatalog {
    pub packs: Vec<AiThemePack>,
    /// Stock `Misc/ai/ai.ini` PAR times baseline (used for BTB/RSF theme pace ratio scaling).
    pub stock_ai_par: StageParTimes,
}

impl Default for AiThemeCatalog {
    fn default() -> Self {
        Self {
            packs: vec![AiThemePack {
                id: "stock".to_string(),
                display_name: "Stock RBR 2004".to_string(),
                author: "SCi / Warthog".to_string(),
                is_stock: true,
                readme_excerpt: None,
                roster: AiDriverRoster::default(),
                ai_config: AiSimConfig::default(),
                times: None,
                available_levels: Vec::new(),
            }],
            stock_ai_par: StageParTimes::default(),
        }
    }
}

impl AiThemeCatalog {
    /// Discovers Stock RBR 2004 (`misc.rbz`) plus every complete AI theme pack under
    /// `<game_root>/Misc/ai/themes/` (all 7 shipped RSF packs + any user-dropped themes).
    #[must_use]
    pub fn discover(game_root: &Path) -> Self {
        let stock_roster = AiDriverRoster::load_from_misc_rbz(game_root).unwrap_or_default();
        let stock_ai = AiSimConfig::load_from_misc_rbz(game_root).unwrap_or_default();
        let mut stock_ai_par = stock_ai.stage_par_times();
        if stock_ai_par.entries.is_empty() {
            stock_ai_par =
                StageParTimes::load_from_misc_rbz(game_root, "Misc/times.ini").unwrap_or_default();
        }
        let mut packs = vec![AiThemePack {
            id: "stock".to_string(),
            display_name: "Stock RBR 2004".to_string(),
            author: "SCi / Warthog".to_string(),
            is_stock: true,
            readme_excerpt: None,
            roster: stock_roster.clone(),
            ai_config: stock_ai.clone(),
            times: None,
            available_levels: Vec::new(),
        }];

        let Some(themes_dir) = crate::vfs::resolve_path_ci(game_root, "Misc/ai/themes") else {
            return Self {
                packs,
                stock_ai_par,
            };
        };
        let Ok(rd) = std::fs::read_dir(&themes_dir) else {
            return Self {
                packs,
                stock_ai_par,
            };
        };

        // Group files by case-preserving stem (deduplicated case-insensitively).
        #[derive(Default)]
        struct ThemeFiles {
            stem: String,
            ai_tsv: Option<std::path::PathBuf>,
            aidrv_tsv: Option<std::path::PathBuf>,
            aitimes_tsv: Option<std::path::PathBuf>,
            readme_txt: Option<std::path::PathBuf>,
        }
        let mut by_key: BTreeMap<String, ThemeFiles> = BTreeMap::new();
        for entry in rd.flatten() {
            let path = entry.path();
            if !path.is_file() {
                continue;
            }
            let Some(fname) = path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            let lower = fname.to_ascii_lowercase();
            let (stem_len, slot) = if lower.ends_with("_aidrv.tsv") {
                (fname.len() - "_aidrv.tsv".len(), 1u8)
            } else if lower.ends_with("_aitimes.tsv") {
                (fname.len() - "_aitimes.tsv".len(), 2u8)
            } else if lower.ends_with("_ai.tsv") {
                (fname.len() - "_ai.tsv".len(), 0u8)
            } else if lower.ends_with("_readme.txt") {
                (fname.len() - "_readme.txt".len(), 3u8)
            } else {
                continue;
            };
            if stem_len == 0 {
                continue;
            }
            let stem = &fname[..stem_len];
            let key = stem.to_ascii_lowercase();
            let slot_entry = by_key.entry(key).or_insert_with(|| ThemeFiles {
                stem: stem.to_string(),
                ..ThemeFiles::default()
            });
            match slot {
                0 => slot_entry.ai_tsv = Some(path),
                1 => slot_entry.aidrv_tsv = Some(path),
                2 => slot_entry.aitimes_tsv = Some(path),
                3 => slot_entry.readme_txt = Some(path),
                _ => {}
            }
        }

        let mut discovered = Vec::new();
        for tf in by_key.into_values() {
            if tf.aidrv_tsv.is_none() && tf.ai_tsv.is_none() {
                continue;
            }
            let aidrv_bytes = tf.aidrv_tsv.as_ref().and_then(|p| std::fs::read(p).ok());
            let ai_bytes = tf.ai_tsv.as_ref().and_then(|p| std::fs::read(p).ok());
            let times_bytes = tf.aitimes_tsv.as_ref().and_then(|p| std::fs::read(p).ok());

            let roster = aidrv_bytes
                .as_deref()
                .and_then(|b| AiDriverRoster::parse_bytes(b).ok())
                .filter(|r| !r.drivers.is_empty())
                .unwrap_or_else(|| stock_roster.clone());
            let ai_config = ai_bytes
                .as_deref()
                .and_then(|b| AiSimConfig::parse_bytes(b).ok())
                .unwrap_or_else(|| stock_ai.clone());
            let times = times_bytes
                .as_deref()
                .and_then(|b| AiThemeTimes::parse_bytes(b).ok());
            let available_levels = times
                .as_ref()
                .map(|t| t.levels.clone())
                .unwrap_or_default();

            let (mut display_name, mut author) = aidrv_bytes
                .as_deref()
                .and_then(parse_theme_header_meta)
                .or_else(|| ai_bytes.as_deref().and_then(parse_theme_header_meta))
                .unwrap_or_else(|| (tf.stem.clone(), String::new()));
            if display_name.is_empty() {
                display_name = tf.stem.clone();
            }
            if author.is_empty() {
                author = "RSF Community".to_string();
            }
            let readme_excerpt = tf.readme_txt.as_ref().and_then(|p| {
                let bytes = std::fs::read(p).ok()?;
                let text = decode_utf8_or_cp1252(&bytes);
                let excerpt: String = text
                    .lines()
                    .map(str::trim)
                    .filter(|l| !l.is_empty())
                    .take(4)
                    .collect::<Vec<_>>()
                    .join(" ");
                if excerpt.is_empty() {
                    None
                } else {
                    Some(excerpt)
                }
            });

            discovered.push(AiThemePack {
                id: tf.stem,
                display_name,
                author,
                is_stock: false,
                readme_excerpt,
                roster,
                ai_config,
                times,
                available_levels,
            });
        }
        discovered.sort_by_key(|a| a.id.to_ascii_lowercase());
        packs.extend(discovered);

        Self {
            packs,
            stock_ai_par,
        }
    }

    #[must_use]
    pub fn find_by_id(&self, id: &str) -> Option<&AiThemePack> {
        self.packs
            .iter()
            .find(|p| p.id.eq_ignore_ascii_case(id))
    }

    #[must_use]
    pub fn index_of(&self, id: &str) -> usize {
        self.packs
            .iter()
            .position(|p| p.id.eq_ignore_ascii_case(id))
            .unwrap_or(0)
    }

    /// Resolves stage PAR times for `(theme_id, difficulty_level)`:
    /// - Themed pack with `aitimes.tsv` -> `aitimes.par_times_for_level(level)`
    /// - Stock / pack without `aitimes.tsv` -> `ai_config.stage_par_times()`, falling back to `times.ini`.
    #[must_use]
    pub fn resolve_par_times(
        &self,
        theme_id: &str,
        difficulty_level: u8,
        fallback_times_ini: &StageParTimes,
    ) -> StageParTimes {
        let pack = self.find_by_id(theme_id).unwrap_or(&self.packs[0]);
        if let Some(times) = &pack.times {
            let themed = times.par_times_for_level(difficulty_level);
            if !themed.entries.is_empty() {
                return themed;
            }
        }
        let from_ai = pack.ai_config.stage_par_times();
        if !from_ai.entries.is_empty() {
            return from_ai;
        }
        if !self.stock_ai_par.entries.is_empty() {
            return self.stock_ai_par.clone();
        }
        fallback_times_ini.clone()
    }

    /// Returns the median pace multiplier of `(theme_id, difficulty_level)` relative to stock RBR
    /// (`1.0` for stock; `< 1.0` faster such as `WRC2019`; `> 1.0` slower such as `106Cup`).
    #[must_use]
    pub fn pace_ratio_for(
        &self,
        theme_id: &str,
        difficulty_level: u8,
        fallback_times_ini: &StageParTimes,
    ) -> f32 {
        let Some(pack) = self.find_by_id(theme_id) else {
            return 1.0;
        };
        let Some(times) = &pack.times else {
            return 1.0;
        };
        let baseline = if !self.stock_ai_par.entries.is_empty() {
            &self.stock_ai_par
        } else {
            fallback_times_ini
        };
        times.pace_ratio_vs_stock(difficulty_level, baseline)
    }
}

fn parse_theme_header_meta(bytes: &[u8]) -> Option<(String, String)> {
    let text = decode_utf8_or_cp1252(bytes);
    for line in text.lines().take(8) {
        let trimmed = line.trim().trim_start_matches(';').trim();
        let lower = trimmed.to_ascii_lowercase();
        if lower.starts_with("theme:") {
            let after_theme = trimmed["theme:".len()..].trim();
            if let Some(pos) = after_theme.to_ascii_lowercase().find("author:") {
                let name = after_theme[..pos].trim().to_string();
                let author = after_theme[pos + "author:".len()..].trim().to_string();
                return Some((name, author));
            }
            return Some((after_theme.to_string(), String::new()));
        }
    }
    None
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
    /// Returns the canonical retail `country_id` (`0..=5`) matching `RBR!0x007d615c`
    /// (`0 = USA`, `1 = Finland`, `2 = England/Britain`, `3 = Canberra/Australia`,
    /// `4 = Japan`, `5 = France`) rather than the alphabetical `SeasonData::rallies` index.
    ///
    /// Provenance: rbr_sse_non4gb:0x005d6450, rbr_sse_non4gb:0x00599bf0
    #[must_use]
    pub fn country_id(&self) -> Option<u8> {
        let low = self.name.to_ascii_lowercase();
        if low.contains("usa") {
            return Some(0);
        }
        if low.contains("finland") || low.contains("arctic") {
            return Some(1);
        }
        if low.contains("england") || low.contains("britain") || low == "uk" {
            return Some(2);
        }
        if low.contains("canberra") || low.contains("australia") {
            return Some(3);
        }
        if low.contains("japan") {
            return Some(4);
        }
        if low.contains("france") {
            return Some(5);
        }
        self.stages.first().and_then(|st| match st.stage_id {
            60..=69 => Some(0),
            10..=19 => Some(1),
            20..=29 => Some(2),
            30..=39 => Some(3),
            50..=59 => Some(4),
            40..=49 => Some(5),
            _ => None,
        })
    }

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
        let p = crate::vfs::resolve_path_ci(game_root, "season.dat")
            .unwrap_or_else(|| game_root.join("season.dat"));
        let bytes = std::fs::read(p)?;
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
    /// (`RBR!0x005b0b50` `GetEstimatedSubtreeRepairTime`: unmounting children first, repairing node,
    /// remounting node + children unconditionally).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b0b50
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

    /// Computes hierarchical subtree scaled repair time in seconds (`RBR!0x005b0b50` + `0x005b0dc0`):
    /// sums `unmount + mount` across this node and all descendants scaled by `skill_mul * crew_mul`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b0b50, rbr_sse_non4gb:0x005b0dc0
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

    /// Returns scaled nominal `(unmount_s, mount_s)` for this node using RBR/NGP's exact
    /// mechanic skill (`0..=4`) and crew-size (`1..=6`, `NGP!0x100f3f4c` `crew - 1`) tables
    /// (`rbr_sse_non4gb:0x005b0dc0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b0dc0, ngp_dll:0x100f3f4c
    #[must_use]
    pub fn scaled_nominal_unmount_mount_s(
        &self,
        skill_tier: usize,
        mechanic_count: usize,
    ) -> (f32, f32) {
        let skill_mul = REPAIR_SKILL_MULTIPLIERS[skill_tier.min(REPAIR_SKILL_MULTIPLIERS.len() - 1)];
        let crew_idx = mechanic_count
            .saturating_sub(1)
            .min(REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
        let crew_mul = REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
        let mult = skill_mul * crew_mul;
        let u = if self.unmount_time_s.is_finite() {
            (self.unmount_time_s.max(0.0) * mult).max(0.0)
        } else {
            0.0
        };
        let m = if self.mount_time_s.is_finite() {
            (self.mount_time_s.max(0.0) * mult).max(0.0)
        } else {
            0.0
        };
        (
            if u.is_finite() { u } else { f32::MAX },
            if m.is_finite() { m } else { f32::MAX },
        )
    }

    /// Samples randomized actual `(unmount_s, mount_s)` per `rbr_sse_non4gb:0x005b0dc0`:
    /// `r = (rand_u15 / 32767.0) * 2.0`, `actual = if r <= 1.0 { nom - r * min_var } else { nom + (r - 1.0) * max_var }`,
    /// then multiplies by `skill_mul * crew_mul`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b0dc0, ngp_dll:0x100f3f4c
    #[must_use]
    pub fn sample_actual_durations_s(
        &self,
        skill_tier: usize,
        mechanic_count: usize,
        rand_u15_unmount: u16,
        rand_u15_mount: u16,
    ) -> (f32, f32) {
        let skill_mul = REPAIR_SKILL_MULTIPLIERS[skill_tier.min(REPAIR_SKILL_MULTIPLIERS.len() - 1)];
        let crew_idx = mechanic_count
            .saturating_sub(1)
            .min(REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
        let crew_mul = REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
        let mult = skill_mul * crew_mul;
        let sample_one = |nom: f32, min_v: f32, max_v: f32, raw_u15: u16| -> f32 {
            let nom = if nom.is_finite() { nom.max(0.0) } else { 0.0 };
            let min_v = if min_v.is_finite() { min_v.max(0.0) } else { 0.0 };
            let max_v = if max_v.is_finite() { max_v.max(0.0) } else { 0.0 };
            let r = (f32::from(raw_u15 & 0x7fff) / 32_767.0) * 2.0;
            let varied = if r <= 1.0 {
                (nom - r * min_v).max(0.0)
            } else {
                nom + (r - 1.0) * max_v
            };
            let scaled = varied * mult;
            if scaled.is_finite() { scaled.max(0.0) } else { f32::MAX }
        };
        (
            sample_one(
                self.unmount_time_s,
                self.unmount_min_var_s,
                self.unmount_max_var_s,
                rand_u15_unmount,
            ),
            sample_one(
                self.mount_time_s,
                self.mount_min_var_s,
                self.mount_max_var_s,
                rand_u15_mount,
            ),
        )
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
    let raw_physics_id = tokens[*pos].parse::<i32>().unwrap_or(-1);
    // Exact `NGP.dll!0x10062fa0` hook on `RBR!0x005b16f0`:
    // 1. Remaps retail RF copy-paste IDs `115 -> 125` (`wheel_RF`) and `116 -> 126` (`tyre_RF`).
    // 2. Injects `unmount = 30.0 s` (`0x1015b1b8`) and `mount = 45.0 s` (`0x1015b1bc`) = `75.0 s`
    //    base time whenever `mount_time_s <= 0.0` (`NGP.dll!0x10063188` -> `[ecx + 0x3c]`) on
    //    any of the 8 wheel/tyre nodes (`105/106/125/126/145/146/165/166`).
    let physics_id = match raw_physics_id {
        115 => 125,
        116 => 126,
        other => other,
    };
    let importance = tokens[*pos + 1].parse::<i32>().unwrap_or(0);
    let name = tokens[*pos + 2].clone();
    let mut unmount_time_s = tokens[*pos + 3].parse::<f32>().unwrap_or(0.0);
    let unmount_min_var_s = tokens[*pos + 4].parse::<f32>().unwrap_or(0.0);
    let unmount_max_var_s = tokens[*pos + 5].parse::<f32>().unwrap_or(0.0);
    let mut mount_time_s = tokens[*pos + 6].parse::<f32>().unwrap_or(0.0);
    let mount_min_var_s = tokens[*pos + 7].parse::<f32>().unwrap_or(0.0);
    let mount_max_var_s = tokens[*pos + 8].parse::<f32>().unwrap_or(0.0);
    if matches!(physics_id, 105 | 106 | 125 | 126 | 145 | 146 | 165 | 166)
        && (!mount_time_s.is_finite() || mount_time_s <= 0.0)
    {
        unmount_time_s = 30.0;
        mount_time_s = 45.0;
    }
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

    #[test]
    fn ai_driver_roster_cp1252_dollar_sentinel_car_id_and_team_slot_map() {
        // Synthetic aidrv with CP1252 manager name (`Jörg` = 0xF6, `Hrabánek` = 0xE1),
        // CarID comments, 3 teams (checking team 2 -> car slot 3 skipping slot 2), and `$` tail.
        let mut raw = Vec::new();
        raw.extend_from_slice(b"; Theme: Test Era   Author: QA\r\n");
        raw.extend_from_slice(b"6 ; drivers\r\n");
        for i in 0..6 {
            raw.extend_from_slice(format!("Driver {i}\r\n0\r\n4\r\n1\r\n4\r\n4\r\n3\r\n3\r\n5\r\n4\r\n9\r\n0\r\n6\r\nCo {i}\r\n").as_bytes());
        }
        raw.extend_from_slice(b"3 ; teams\r\n");
        raw.extend_from_slice(b"Team Zero\r\n5\r\n1\r\n6\r\n4\r\n1\r\n0\r\n1\r\n2\r\n4\r\n7\r\nJ");
        raw.push(0xF6);
        raw.extend_from_slice(b"rg Schrott\r\n");
        raw.extend_from_slice(b"Team One\r\n4\r\n2\r\n5\r\n3\r\n2\r\n1 4\r\n1\r\n5\r\n4\r\n5\r\nMichal Hrab");
        raw.push(0xE1);
        raw.extend_from_slice(b"nek\r\n");
        raw.extend_from_slice(b"Team Two\r\n3\r\n0\r\n4\r\n3\r\n1\r\n3\r\n1\r\n6\r\n4\r\n3\r\nBoss Two\r\n");
        raw.extend_from_slice(b"4 ; cars\r\n");
        raw.extend_from_slice(b"; CarID 101\t; note\r\nCar Slot 0\r\n5\r\n5\r\n5\r\n4\r\n");
        raw.extend_from_slice(b"; CarID 102\r\nCar Slot 1\r\n4\r\n4\r\n4\r\n4\r\n");
        raw.extend_from_slice(b"; CarID 0\r\nMG ZR Skipped\r\n3\r\n3\r\n3\r\n2\r\n");
        raw.extend_from_slice(b"; CarID 103\r\nCar Slot 3\r\n5\r\n4\r\n5\r\n5\r\n");
        raw.extend_from_slice(b"$\r\nGARBAGE AFTER DOLLAR SENTINEL\r\n");

        let roster = AiDriverRoster::parse_bytes(&raw).expect("parse aidrv");
        assert_eq!(roster.drivers.len(), 6);
        assert_eq!(roster.teams.len(), 3);
        assert_eq!(roster.cars.len(), 4);
        assert_eq!(roster.teams[0].manager_name, "Jörg Schrott");
        assert_eq!(roster.teams[1].manager_name, "Michal Hrabánek");
        assert_eq!(roster.teams[1].tech_specialities, vec![1, 4]);
        assert_eq!(roster.cars[0].car_id, Some(101));
        assert_eq!(roster.cars[3].car_id, Some(103));
        // Retail `RBR!0x005d1080`: driver 4 -> Team 2 -> Car Slot 3 (skipping Slot 2 MG ZR!).
        let (t2, c2) = roster.driver_team_and_car(4);
        assert_eq!(t2.unwrap().name, "Team Two");
        assert_eq!(c2.unwrap().name, "Car Slot 3");
        assert_eq!(c2.unwrap().car_id, Some(103));

        // UTF-8 with BOM roundtrip.
        let mut bom = vec![0xEF, 0xBB, 0xBF];
        bom.extend_from_slice("Sébastien Loeb".as_bytes());
        assert_eq!(decode_utf8_or_cp1252(&bom), "Sébastien Loeb");
    }

    #[test]
    fn ai_theme_times_and_custom_theme_discovery_handle_edge_headers() {
        // Line 1 has uneven tab count (WRC1981/WRC1994 quirk); Line 2 headers are authoritative.
        let tsv = b";Testai\t33\t\t\t0\n\
ID\t33_S1\t33_S2\t33_FINISH\t0_S1\t0_S2\t0_FINISH\n\
10\t01:30:00\t03:00:00\t04:00:00\t01:45:00\t03:30:00\t04:40:00\n\
13\t01:00:00\t02:00:00\t03:00:00\t01:12:00\t02:24:00\t03:36:00\n";
        let times = AiThemeTimes::parse_bytes(tsv).expect("parse aitimes");
        assert_eq!(times.levels, vec![0, 33]);
        assert_eq!(times.nearest_level(30), 33);
        assert_eq!(times.nearest_level(6), 0);
        let fast = times.par_times_for_level(33);
        let slow = times.par_times_for_level(0);
        assert!(fast.get(10).unwrap().finish_s < slow.get(10).unwrap().finish_s);

        // Discover synthetic drop-in custom theme from a temp game_root.
        let tmp_root = std::env::temp_dir().join("rbr_test_custom_ai_theme");
        let themes_dir = tmp_root.join("Misc/ai/themes");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&themes_dir).unwrap();
        std::fs::write(
            themes_dir.join("CustomRally_aidrv.tsv"),
            b";CustomRally\n; Theme: Custom 2026   Author: Tester\n1\nAce Driver\n0\n5\n0\n5\n5\n5\n5\n5\n5\n9\n0\n3\nAce Co\n$\n",
        )
        .unwrap();
        std::fs::write(themes_dir.join("CustomRally_aitimes.tsv"), tsv).unwrap();
        let cat = AiThemeCatalog::discover(&tmp_root);
        let _ = std::fs::remove_dir_all(&tmp_root);
        assert_eq!(cat.packs.len(), 2);
        assert!(cat.packs[0].is_stock);
        let custom = cat.find_by_id("CustomRally").expect("discovered custom theme");
        assert_eq!(custom.display_name, "Custom 2026");
        assert_eq!(custom.author, "Tester");
        assert_eq!(custom.roster.drivers[0].name, "Ace Driver");
        assert_eq!(custom.available_levels, vec![0, 33]);

        // Audit C L14: Reject non-finite or negative `MM:SS:CC` strings in `parse_mm_ss_cc`.
        assert_eq!(parse_mm_ss_cc("inf:00:00"), None);
        assert_eq!(parse_mm_ss_cc("NaN:00:00"), None);
        assert_eq!(parse_mm_ss_cc("-1:00:00"), None);
    }

    #[test]
    fn ngp_repair_tree_remaps_rf_ids_and_injects_wheel_tyre_durations() {
        let src = br#"
        5
        {
            105
            10
            wheel_LF
            0.0
            0.0
            0.0
            0.0
            0.0
            0.0
        }
        {
            115
            10
            wheel_RF
            12.0
            0.0
            0.0
            0.0
            0.0
            0.0
        }
        {
            116
            10
            tyre_RF
            0.0
            0.0
            0.0
            0.0
            0.0
            0.0
        }
        {
            146
            8
            tyre_LB
            0.0
            0.0
            0.0
            20.0
            0.0
            0.0
        }
        {
            166
            8
            tyre_RB
            10.0
            0.0
            0.0
            20.0
            0.0
            0.0
        }
        "#;
        let tree = RepairPartTree::parse_bytes(src).expect("parse repair tree");
        let w_lf = tree.find_by_name("wheel_LF").unwrap();
        let w_rf = tree.find_by_name("wheel_RF").unwrap();
        let t_rf = tree.find_by_name("tyre_RF").unwrap();
        let t_lb = tree.find_by_name("tyre_LB").unwrap();
        let t_rb = tree.find_by_name("tyre_RB").unwrap();

        assert_eq!(w_rf.physics_id, 125, "NGP!0x10062fa0 must remap 115 -> 125");
        assert_eq!(t_rf.physics_id, 126, "NGP!0x10062fa0 must remap 116 -> 126");
        // D3-9: `NGP.dll!0x10063188` gates on `mount_time_s <= 0.0` (`+0x3c`), so `wheel_RF`
        // (`unmount=12, mount=0`) gets injected `30+45=75 s`, while `tyre_LB` (`unmount=0, mount=20`)
        // preserves its positive `mount_time_s`!
        for n in [w_lf, w_rf, t_rf] {
            assert!((n.unmount_time_s - 30.0).abs() < 1e-5);
            assert!((n.mount_time_s - 45.0).abs() < 1e-5);
            assert!((n.base_repair_time_s() - 75.0).abs() < 1e-5);
        }
        assert!((t_lb.unmount_time_s - 0.0).abs() < 1e-5);
        assert!((t_lb.mount_time_s - 20.0).abs() < 1e-5);
        assert!((t_lb.base_repair_time_s() - 20.0).abs() < 1e-5);
        assert!((t_rb.base_repair_time_s() - 30.0).abs() < 1e-5);

        // Retail `0x005b0dc0` scaled nominal + variance sampling (`r = (u15 / 32767) * 2.0`).
        let mut node = t_rb.clone();
        node.unmount_time_s = 100.0;
        node.unmount_max_var_s = 20.0;
        node.unmount_min_var_s = 10.0;
        node.mount_time_s = 200.0;
        node.mount_max_var_s = 40.0;
        node.mount_min_var_s = 30.0;
        // skill=2 (`1.50`), crew=4 (NGP index `3` -> `0.225`), mult = `0.3375`.
        let mult = 1.50 * 0.225;
        let (nom_u, nom_m) = node.scaled_nominal_unmount_mount_s(2, 4);
        assert!((nom_u - 100.0 * mult).abs() < 1e-4);
        assert!((nom_m - 200.0 * mult).abs() < 1e-4);
        // `u15 = 16383` -> `r ~= 1.0` (`nom - min_var`); `u15 = 32767` -> `r = 2.0` (`nom + max_var`).
        let (act_u, act_m) = node.sample_actual_durations_s(2, 4, 16_383, 32_767);
        assert!((act_u - (100.0 - 10.0) * mult).abs() < 1e-3);
        assert!((act_m - (200.0 + 40.0) * mult).abs() < 1e-3);
    }

    #[test]
    fn bundle2_ai_ini_sections_4_6_8_acci_strings_and_damaged_car_ratings() {
        // Retail `CAICar::GetEffective{Control,Power,Handling}` (`0x005cce30/60/90`):
        // exact `slot == 2 -> 1`, else `max(1, base - sum)` (so `base = 5, slot = 3 -> 2`!).
        let car = AiCarProfile {
            car_id: Some(0),
            name: "Impreza".to_string(),
            control: 5,
            power: 5,
            handling: 5,
            durability: 4,
        };
        assert_eq!(car.effective_control(&[0, 2, 0, 0, 0, 0, 0, 0]), 1);
        assert_eq!(car.effective_control(&[0, 3, 0, 0, 0, 0, 0, 0]), 2);
        assert_eq!(car.effective_power(&[0, 0, 0, 0, 2, 0, 0, 0]), 1);
        assert_eq!(car.effective_power(&[0, 0, 0, 1, 1, 1, 0, 0]), 2);
        assert_eq!(car.effective_handling(&[0, 0, 2, 0, 0, 0, 0, 0]), 1);
        assert_eq!(car.effective_handling(&[1, 0, 0, 0, 0, 0, 0, 3]), 1);
        // `STAGE-B-S4-4`: Stage B treats `slot >= 2` (e.g. `3`) as severe (`1`).
        assert_eq!(
            car.effective_control_with_fidelity(
                &[0, 3, 0, 0, 0, 0, 0, 0],
                crate::fidelity::FidelityMode::StageBEnhanced,
            ),
            1
        );
        assert_eq!(
            car.effective_power_with_fidelity(
                &[0, 0, 0, 0, 3, 0, 0, 0],
                crate::fidelity::FidelityMode::AuthenticNgp75,
            ),
            2
        );
        assert_eq!(
            car.effective_power_with_fidelity(
                &[0, 0, 0, 0, 3, 0, 0, 0],
                crate::fidelity::FidelityMode::StageBEnhanced,
            ),
            1
        );
        assert_eq!(
            car.effective_handling_with_fidelity(
                &[0, 0, 3, 0, 0, 0, 0, 0],
                crate::fidelity::FidelityMode::AuthenticNgp75,
            ),
            2
        );
        assert_eq!(
            car.effective_handling_with_fidelity(
                &[0, 0, 3, 0, 0, 0, 0, 0],
                crate::fidelity::FidelityMode::StageBEnhanced,
            ),
            1
        );

        // Verify shipped stock `Misc/ai/ai.ini` + all 6 `Misc/ai/acci*.ini` + RSF themes.
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("misc.rbz").is_file() {
            let cfg = AiSimConfig::load_from_misc_rbz(&root).expect("load stock ai.ini");
            assert_eq!(cfg.driver_injury_thresholds, [0, 8, 11, 14, 16, 18, 19, 20]);
            assert_eq!(cfg.codriver_injury_thresholds, [0, 8, 11, 14, 16, 18, 19, 20]);
            assert_eq!(cfg.damage_blow_limits, [2, 2, 1]);
            assert_eq!(cfg.breakdown_ratios, [(20, 1), (70, 10), (100, 10)]);
            assert_eq!(cfg.part_repair_values, [5, 5, 5, 10, 15, 15, 10, 10]);
            assert_eq!(cfg.part_repair_times_min, [5, 5, 5, 10, 20, 25, 10, 15]);
            assert_eq!(cfg.accident_tables.len(), 1);
            assert_eq!(cfg.accident_tables[0].entries.len(), 30);
            assert_eq!(cfg.accident_tables[0].total_weight, 30);
            assert_eq!(
                cfg.accident_tables[0]
                    .entries
                    .iter()
                    .filter(|e| e.only_light_damage)
                    .count(),
                16
            );
            let rolled = cfg.accident_tables[0].roll(25, 5, 3).expect("roll entry");
            assert_eq!(rolled.cum_weight, 23); // 25 - 5 + 3 = 23

            for rally in ["Australia", "Britain", "Finland", "France", "Japan", "USA"] {
                let strs = AiAccidentStrings::load_for_rally(&root, rally).expect(rally);
                assert_eq!(strs.keys.len(), 30, "acci*.ini for {rally} must read strictly 30 keys");
            }
        }
    }

    #[test]
    fn bundle4_binary_season_7rbr_v19_encode_parse_roundtrip() {
        let mut save = BinarySeasonSave::default();
        save.scalar_words[0] = 3;
        save.scalar_words[13] = 42;
        // Mark slot 0 as player (`driver_id == -1`) per retail `0x005d4816`:
        // `results_table[slot * 0x90c + 0x8d4] = -1i32` skips serializing slot 0's AI driver.
        save.results_table[0x8d4..0x8d8].copy_from_slice(&(-1i32).to_le_bytes());
        save.ai_drivers[0] = None;
        save.schedule_words = [10, 20, 31, 41, 51, 61, 71];
        save.sub_object_words = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14];
        save.pending_events.push(BinarySeasonEvent {
            words: [1, 2, 3, 4, 5, 6],
        });
        save.done_events.push(BinarySeasonEvent {
            words: [9, 8, 7, 6, 5, 4],
        });
        save.accc_pairs = vec![(1, 100), (2, 200)];
        save.ai_drivers[1] = Some([5, 4, 3, 2, 1]);
        save.ai_cars[13][15] = 99;
        save.teams[6] = [10, 20, 30, 40, 50, 60, 70, 80];

        let encoded = save.encode();
        assert_eq!(&encoded[0..4], b"7RBR");
        assert_eq!(&encoded[encoded.len() - 4..], b"ASOE");
        // Verify exact byte offset of `'NEVE'` after `sub_object_words` (56 B):
        // 4 + 4 + 4 + 56 + 0x7ea8 + 28 + 56 + 0x0f48 + 56 + 52 + 56 = 36_656
        let neve_off = 4 + 4 + 4 + 56 + BINARY_SEASON_RESULTS_TABLE_BYTES + 28 + 56
            + BINARY_SEASON_AUX_TABLE_BYTES + 56 + 52 + 56;
        assert_eq!(&encoded[neve_off..neve_off + 4], b"NEVE");
        // Fixed 24 B per event: NEVE(4) + 1(4)+24 + 1(4)+24 => CCCA at neve_off + 60
        let ccca_off = neve_off + 4 + 4 + 24 + 4 + 24;
        assert_eq!(&encoded[ccca_off..ccca_off + 4], b"CCCA");
        // Exact tail after CCCA: 4 + 2*8 + 13*20 (slot 0 skipped!) + 14*64 + 7*32 + 4 = 1404
        assert_eq!(encoded.len() - (ccca_off + 4), 4 + 16 + 13 * 20 + 14 * 64 + 7 * 32 + 4);

        let (parsed, consumed) = BinarySeasonSave::parse(&encoded).expect("parse 7RBR");
        assert_eq!(consumed, encoded.len());
        assert_eq!(parsed, save);

        // Corrupt trailing ASOE tag must fail cleanly.
        let mut bad = encoded;
        *bad.last_mut().unwrap() = b'X';
        assert!(BinarySeasonSave::parse(&bad).is_err());
    }

    #[test]
    fn phase2_season_rally_canonical_country_id_matches_retail_0x007d615c() {
        let mk = |name: &str, stage_id: u32| SeasonRally {
            name: name.to_string(),
            setup: SeasonRallySetup::default(),
            stages: vec![SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id,
                time_of_day: 0,
                tint_set: 0,
                hour: 10,
                minute: 0,
            }],
        };
        // Retail `0x007d615c`: 0=USA, 1=Finland, 2=England, 3=Canberra, 4=Japan, 5=France
        assert_eq!(mk("USA", 61).country_id(), Some(0));
        assert_eq!(mk("Finland", 10).country_id(), Some(1));
        assert_eq!(mk("England", 20).country_id(), Some(2));
        assert_eq!(mk("Canberra", 31).country_id(), Some(3));
        assert_eq!(mk("Japan", 51).country_id(), Some(4));
        assert_eq!(mk("France", 41).country_id(), Some(5));
        // Stage-ID fallback when rally name is localized/custom
        assert_eq!(mk("CustomRally", 33).country_id(), Some(3));
        assert_eq!(mk("CustomRally", 45).country_id(), Some(5));
        assert_eq!(mk("CustomRally", 62).country_id(), Some(0));
        assert_eq!(mk("CustomRally", 999).country_id(), None);
    }
}
