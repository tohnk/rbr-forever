//! Declarative parser and regional resolver for RBR's `Scripts.rbz` character & hazard Lua
//! scripts (`RBR!0x0043cdd0`, `RBR!0x0043d0a0`).
//!
//! Resolves `.lbs` chunk `(2, 0x0e)` `load_script` references (e.g.
//! `MAPS/GENERIC OBJECTS/SCRIPTS/LOAD_MARSHAL_WALK.LUA`) through RBR's exact two-tier regional
//! fallback (`Scripts/<region>/<name>` -> `Scripts/<name>`) and extracts character `.sgs`
//! variants, `.sga` state clips (`idle`, `triggered`/`action`, `end`), role tag, and scale.

use std::collections::HashMap;
use std::fs;
use std::path::Path;

/// Extracted character asset specification from a `load_*.lua` script in `Scripts.rbz`.
///
/// Provenance: rbr_sse_non4gb:0x0043cdd0, rbr_sse_non4gb:0x0043d0a0, rbr_sse_non4gb:0x0043bf40
#[derive(Debug, Clone, PartialEq)]
pub struct ScriptCharacterSpec {
    pub script_name: String,
    pub role: String,
    pub lua_scale: f32,
    /// Candidate `.sgs` relative paths (e.g. `["SGS/ar_marshal_00.sgs", "SGS/ar_marshal_01.sgs"]`).
    pub sgs_candidates: Vec<String>,
    /// Idle / pre-trigger `.sga` animation clip path (e.g. `"SGA/anim_left_idle.sga"`).
    pub idle_sga: Option<String>,
    /// Primary triggered / active / walk / fly-in `.sga` animation clip path.
    pub action_sga: Option<String>,
    /// Secondary action `.sga` clips in declaration order (e.g. `animate_b` in
    /// `load_birdstrike.lua` or `stretcher` in `load_rescuechopper.lua`).
    pub extra_action_sgas: Vec<String>,
    /// Post-trigger / end idle `.sga` animation clip path.
    pub end_sga: Option<String>,
    /// Spawn probability denominator parsed from `local LoadOrNot = LuaRandom(1, N)`
    /// (`200` = 0.5% in global `load_birdstrike.lua`, `1` = 100% in `montblanc/load_birdstrike.lua`).
    pub spawn_prob_denom: u32,
    /// `true` when the script invokes `app:LoadCharacterNoCull(...)` (e.g. `load_rescuechopper.lua`).
    pub no_cull: bool,
}

/// In-memory index of `Scripts.rbz` (plus loose `Scripts/` overrides) supporting RBR's exact
/// regional fallback (`RBR!0x0043cdd0`).
#[derive(Debug, Clone, Default)]
pub struct ScriptsIndex {
    /// Lowercased normalized path (e.g. `"scripts/arctic/load_marshal_walk.lua"`) -> source text.
    entries: HashMap<String, String>,
}

impl ScriptsIndex {
    /// Loads all `.lua` entries from `game_root/Scripts.rbz` (and any loose `game_root/Scripts/`).
    #[must_use]
    pub fn load(game_root: &Path) -> Self {
        const MAX_SCRIPT_BYTES: u64 = 4 * 1024 * 1024;
        const MAX_SCRIPTS_TOTAL_BYTES: usize = 32 * 1024 * 1024;
        let mut entries = HashMap::new();
        let mut total_bytes = 0usize;
        let rbz = game_root.join("Scripts.rbz");
        if let Ok(file) = fs::File::open(rbz)
            && let Ok(mut zip) = zip::ZipArchive::new(file)
        {
            for i in 0..zip.len() {
                if total_bytes >= MAX_SCRIPTS_TOTAL_BYTES {
                    break;
                }
                if let Ok(mut entry) = zip.by_index(i) {
                    let key = entry.name().replace('\\', "/").to_ascii_lowercase();
                    if key.ends_with(".lua") {
                        let remaining_budget =
                            (MAX_SCRIPTS_TOTAL_BYTES - total_bytes) as u64;
                        let limit = MAX_SCRIPT_BYTES.min(remaining_budget);
                        let sz = entry.size();
                        if let Ok(buf) =
                            crate::vfs::read_zip_entry_bounded(&mut entry, sz, limit, &key)
                        {
                            total_bytes = total_bytes.saturating_add(buf.len());
                            entries.insert(key, crate::reader::decode_latin1(&buf));
                        }
                    }
                }
            }
        }
        // Loose `game_root/Scripts/` overrides take precedence over `Scripts.rbz`, matching
        // `RBR!0x0043cdd0` file search order while respecting the same byte budget.
        let loose_root = game_root.join("Scripts");
        if loose_root.is_dir() && total_bytes < MAX_SCRIPTS_TOTAL_BYTES {
            let mut dirs = vec![loose_root.clone()];
            while let Some(dir) = dirs.pop() {
                if total_bytes >= MAX_SCRIPTS_TOTAL_BYTES {
                    break;
                }
                let Ok(rd) = fs::read_dir(&dir) else {
                    continue;
                };
                for entry in rd.flatten() {
                    let path = entry.path();
                    if path.is_dir() {
                        dirs.push(path);
                        continue;
                    }
                    let Ok(rel) = path.strip_prefix(game_root) else {
                        continue;
                    };
                    let key = rel.to_string_lossy().replace('\\', "/").to_ascii_lowercase();
                    if !key.ends_with(".lua") {
                        continue;
                    }
                    let Ok(meta) = entry.metadata() else {
                        continue;
                    };
                    let remaining_budget = (MAX_SCRIPTS_TOTAL_BYTES - total_bytes) as u64;
                    if meta.len() > MAX_SCRIPT_BYTES.min(remaining_budget) {
                        continue;
                    }
                    if let Ok(buf) = fs::read(&path) {
                        total_bytes = total_bytes.saturating_add(buf.len());
                        entries.insert(key, crate::reader::decode_latin1(&buf));
                    }
                }
            }
        }
        Self { entries }
    }

    /// Number of indexed `.lua` scripts.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Resolves `script_basename` (e.g. `"load_marshal_walk.lua"`) using RBR's exact lookup
    /// (`RBR!0x0043cdd0`): `scripts/<region>/<basename>`, then `scripts/<basename>`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0043cdd0, rbr_sse_non4gb:0x0043d0a0
    #[must_use]
    pub fn resolve_character_script(
        &self,
        region: &str,
        script_path_or_name: &str,
    ) -> Option<ScriptCharacterSpec> {
        let base = script_path_or_name
            .replace('\\', "/")
            .rsplit('/')
            .next()
            .unwrap_or("")
            .to_ascii_lowercase();
        if base.is_empty() {
            return None;
        }
        let reg_key = format!("scripts/{}/{base}", region.to_ascii_lowercase());
        let fallback_key = format!("scripts/{base}");
        let src = self
            .entries
            .get(&reg_key)
            .or_else(|| self.entries.get(&fallback_key))?;
        parse_character_lua(&base, src)
    }
}

/// Maps a stage stem / texture prefix (`AR_`, `AU_`, `HO_`, `BR_`, `MO_`, `US_`) or track ID
/// (`track-10`..`track-79`) to RBR's regional `Scripts.rbz` folder name.
#[must_use]
pub fn infer_stage_script_region(stage_stem_or_tex: &str) -> &'static str {
    let low = stage_stem_or_tex.to_ascii_lowercase();
    if low.contains("arctic") || low.contains("ar_") {
        return "arctic";
    }
    if low.contains("canberra") || low.contains("au_") {
        return "canberra";
    }
    if low.contains("hokkaido") || low.contains("ho_") {
        return "hokkaido";
    }
    if low.contains("montblanc") || low.contains("cote") || low.contains("mo_") || low.contains("france") {
        return "montblanc";
    }
    if low.contains("pirelli") || low.contains("br_") || low.contains("gb_") || low.contains("england") {
        return "pirelli";
    }
    if low.contains("ramada") || low.contains("us_") || low.contains("usa") {
        return "ramada";
    }
    // Classic vanilla RBR track ID bands (`Maps/Tracks.ini` -> `Maps/ps_*`):
    // 10..=19 Finland (`ps_arctic`), 20..=29 Britain (`ps_british`),
    // 30..=39 Australia (`PS_Australia`), 40..=49 France (`ps_montblanc`),
    // 50..=59 Japan (`ps_japan`), 60..=69 USA (`ps_usa`), 70..=79 Rally School (`ps_british`).
    if let Some(id) = extract_track_id(&low) {
        return match id {
            10..=19 => "arctic",    // Finland (Kaihuavaara / Mustaselka / Sikakama / Autiovaara)
            20..=29 => "pirelli",   // Britain (Harwood / Falstone / Chirdonhead / Shepherds)
            30..=39 => "canberra",  // Australia (NewBobs / Greenhills / Mineshaft / East-West)
            40..=49 => "montblanc", // France (Cote d'Arbroz / Joux Verte / Bisanne / Joux Plane)
            50..=59 => "hokkaido",  // Japan (Noiker / Sipirkakim / Pirka Menoko / Tanner)
            60..=69 => "ramada",    // USA (Fraizer Wells / Prospect Ridge / Diamond Creek / Hualapai)
            70..=79 => "pirelli",   // Rally School (Britain)
            _ => "pirelli",
        };
    }
    "pirelli"
}

fn extract_track_id(s: &str) -> Option<u32> {
    let idx = s.find("track-")?;
    let rest = &s[idx + 6..];
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<u32>().ok()
}

/// Parses declarative `app:LoadCharacter` / `app:LoadAnimation` / `scale = ...` statements from
/// one RBR Lua character script.
#[must_use]
pub fn parse_character_lua(script_name: &str, source: &str) -> Option<ScriptCharacterSpec> {
    let mut lua_scale = 0.001f32;
    let mut role = String::new();
    let mut sgs_candidates = Vec::new();
    let mut idle_sga: Option<String> = None;
    let mut action_sga: Option<String> = None;
    let mut extra_action_sgas: Vec<String> = Vec::new();
    let mut end_sga: Option<String> = None;
    let mut spawn_prob_denom: u32 = 1;
    let mut no_cull = false;

    for raw_line in source.lines() {
        let line = match raw_line.find("--") {
            Some(i) => &raw_line[..i],
            None => raw_line,
        }
        .trim();
        if line.is_empty() {
            continue;
        }
        if line.contains("LoadOrNot")
            && let Some(idx) = line.find("LuaRandom")
        {
            let rest = &line[idx + "LuaRandom".len()..];
            if let Some(open) = rest.find('(')
                && let Some(close) = rest[open + 1..].find(')')
            {
                let args: Vec<&str> = rest[open + 1..open + 1 + close].split(',').collect();
                if args.len() == 2
                    && let Ok(n) = args[1].trim().parse::<u32>()
                    && n >= 1
                {
                    spawn_prob_denom = n;
                }
            }
        }
        if let Some(rest) = line.strip_prefix("scale") {
            let rest = rest.trim_start();
            if let Some(rhs) = rest.strip_prefix('=')
                && let Ok(v) = rhs.trim().parse::<f32>()
                && v > 0.0
            {
                lua_scale = v;
            }
        }
        if line.contains("LoadCharacter") {
            if line.contains("LoadCharacterNoCull") {
                no_cull = true;
            }
            let quoted = extract_quoted_strings(line);
            if let Some(sgs) = quoted.iter().find(|q| q.to_ascii_lowercase().ends_with(".sgs")) {
                let norm = normalize_rel_asset_path(sgs);
                if !sgs_candidates.contains(&norm) {
                    sgs_candidates.push(norm);
                }
            }
            if role.is_empty()
                && let Some(last) = quoted.last()
                && !last.contains('.')
            {
                role = last.clone();
            }
        } else if line.contains("LoadAnimation") {
            let quoted = extract_quoted_strings(line);
            if let Some(sga) = quoted.iter().find(|q| q.to_ascii_lowercase().ends_with(".sga")) {
                let norm = normalize_rel_asset_path(sga);
                let tag = quoted
                    .iter()
                    .find(|q| !q.to_ascii_lowercase().ends_with(".sga"))
                    .map(|s| s.to_ascii_lowercase())
                    .unwrap_or_default();
                if tag.contains("end") {
                    if end_sga.is_none() {
                        end_sga = Some(norm);
                    }
                } else if tag.contains("idle") || tag == "start" || tag.contains("start_idle") {
                    if idle_sga.is_none() {
                        idle_sga = Some(norm);
                    }
                } else if action_sga.is_none() {
                    action_sga = Some(norm);
                } else if action_sga.as_deref() != Some(norm.as_str())
                    && !extra_action_sgas.contains(&norm)
                {
                    extra_action_sgas.push(norm);
                }
            }
        }
    }

    if sgs_candidates.is_empty() {
        return None;
    }
    if role.is_empty() {
        role = "official".to_string();
    }
    Some(ScriptCharacterSpec {
        script_name: script_name.to_string(),
        role,
        lua_scale,
        sgs_candidates,
        idle_sga,
        action_sga,
        extra_action_sgas,
        end_sga,
        spawn_prob_denom,
        no_cull,
    })
}

fn normalize_rel_asset_path(raw: &str) -> String {
    raw.replace("\\\\", "/")
        .replace('\\', "/")
        .trim_start_matches('/')
        .to_string()
}

fn extract_quoted_strings(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let bytes = line.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'"' {
            let start = i + 1;
            i += 1;
            let mut s = String::new();
            while i < bytes.len() && bytes[i] != b'"' {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    s.push(bytes[i + 1] as char);
                    i += 2;
                } else {
                    s.push(bytes[i] as char);
                    i += 1;
                }
            }
            if i < bytes.len() {
                let _ = start;
                out.push(s);
                i += 1;
            }
        } else {
            i += 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn game_root() -> Option<PathBuf> {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        p.is_dir().then_some(p)
    }

    #[test]
    fn resolves_shipped_regional_and_wildlife_scripts_from_scripts_rbz() {
        let Some(root) = game_root() else {
            return;
        };
        let idx = ScriptsIndex::load(&root);
        assert!(idx.len() > 700, "expected >700 Lua scripts, got {}", idx.len());

        let marshal = idx
            .resolve_character_script("arctic", "MAPS/GENERIC OBJECTS/SCRIPTS/LOAD_MARSHAL_WALK.LUA")
            .expect("arctic marshal walk");
        assert!(marshal.sgs_candidates.iter().any(|s| s.to_ascii_lowercase().contains("ar_marshal")));
        assert!(marshal.idle_sga.is_some());
        assert!(marshal.action_sga.is_some());

        let media = idx
            .resolve_character_script("pirelli", "LOAD_MEDIA_RIGHT_SLOPE.LUA")
            .expect("pirelli media right slope");
        assert!(media.sgs_candidates.iter().any(|s| s.to_ascii_lowercase().contains("br_media")));
        assert!(media.action_sga.is_some());

        let deer = idx
            .resolve_character_script("arctic", "load_deer_flat.lua")
            .expect("deer_flat");
        assert!(deer.sgs_candidates.iter().any(|s| s.to_ascii_lowercase().contains("deer_01")));

        let bird = idx
            .resolve_character_script("pirelli", "load_bird.lua")
            .expect("global fallback bird");
        assert!(bird.sgs_candidates.iter().any(|s| s.to_ascii_lowercase().contains("bird_03")));

        // Bird strike global (1/200) vs France/montblanc (1/1) and 2-leg animation clips.
        let bs_global = idx
            .resolve_character_script("pirelli", "load_birdstrike.lua")
            .expect("global load_birdstrike.lua");
        assert_eq!(bs_global.spawn_prob_denom, 200);
        assert!(bs_global.idle_sga.as_deref().unwrap_or("").to_ascii_lowercase().contains("anim_bird_03"));
        assert!(bs_global.action_sga.as_deref().unwrap_or("").to_ascii_lowercase().contains("anim_bird_strike1a"));
        assert!(
            bs_global.extra_action_sgas.iter().any(|s| s.to_ascii_lowercase().contains("anim_bird_strike1b")),
            "expected animate_b clip in extra_action_sgas: {:?}",
            bs_global.extra_action_sgas
        );

        let bs_fr = idx
            .resolve_character_script("montblanc", "load_birdstrike.lua")
            .expect("montblanc load_birdstrike.lua");
        assert_eq!(bs_fr.spawn_prob_denom, 1);

        // Rescue chopper: LoadCharacterNoCull, scale 1.0, flyin + stretcher + idle.
        let heli = idx
            .resolve_character_script("pirelli", "load_rescuechopper.lua")
            .expect("load_rescuechopper.lua");
        assert!(heli.no_cull);
        assert!((heli.lua_scale - 1.0).abs() < 1e-6);
        assert!(heli.action_sga.as_deref().unwrap_or("").to_ascii_lowercase().contains("rescuechopper_fly_in"));
        assert!(heli.extra_action_sgas.iter().any(|s| s.to_ascii_lowercase().contains("rescuechopper_takeoff")));
        assert!(heli.idle_sga.as_deref().unwrap_or("").to_ascii_lowercase().contains("rescuechopper.sga"));
    }
}
