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
    /// `true` when `CreateCollisionMesh()` returns nonzero (`146/217` shipped `load_*.lua` scripts;
    /// `RBR!0x00441480` -> `0x00440a20` spawns an `r = 0.3 m, z = +1.0 m` `"animationobject"` sphere).
    pub create_collision_mesh: bool,
    /// Next animation state returned by paired `run_*.lua`'s `Trigger(0, 1)` (`Some(4)` for
    /// `run_cow_walk_*`, `Some(1)` for marshal/spectator/photographer scripts; `RBR!0x00443d00`).
    pub trigger_next_state: Option<u32>,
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
        if let Some(rbz) = crate::vfs::resolve_path_ci(game_root, "Scripts.rbz")
            && let Ok(file) = fs::File::open(rbz)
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
        if let Some(loose_root) =
            crate::vfs::resolve_path_ci(game_root, "Scripts").filter(|p| p.is_dir())
            && total_bytes < MAX_SCRIPTS_TOTAL_BYTES
        {
            fn walk_scripts(
                game_root: &Path,
                dir: &Path,
                depth: usize,
                ancestors: &mut Vec<std::path::PathBuf>,
                dirs_visited: &mut usize,
                total_bytes: &mut usize,
                entries: &mut HashMap<String, String>,
            ) {
                const MAX_DEPTH: usize = 32;
                const MAX_DIRS: usize = 4_096;
                if depth > MAX_DEPTH
                    || *dirs_visited >= MAX_DIRS
                    || *total_bytes >= MAX_SCRIPTS_TOTAL_BYTES
                {
                    return;
                }
                let Ok(canon) = fs::canonicalize(dir) else {
                    return;
                };
                if ancestors.contains(&canon) {
                    return;
                }
                *dirs_visited += 1;
                ancestors.push(canon);
                if let Ok(rd) = fs::read_dir(dir) {
                    for entry in rd.flatten() {
                        if *total_bytes >= MAX_SCRIPTS_TOTAL_BYTES {
                            break;
                        }
                        let path = entry.path();
                        let Ok(meta) = fs::metadata(&path) else {
                            continue;
                        };
                        if meta.is_dir() {
                            walk_scripts(
                                game_root,
                                &path,
                                depth + 1,
                                ancestors,
                                dirs_visited,
                                total_bytes,
                                entries,
                            );
                            continue;
                        }
                        if !meta.is_file() {
                            continue;
                        }
                        let Ok(rel) = path.strip_prefix(game_root) else {
                            continue;
                        };
                        let key = rel.to_string_lossy().replace('\\', "/").to_ascii_lowercase();
                        if !key.ends_with(".lua") {
                            continue;
                        }
                        let remaining_budget = (MAX_SCRIPTS_TOTAL_BYTES - *total_bytes) as u64;
                        if meta.len() > MAX_SCRIPT_BYTES.min(remaining_budget) {
                            continue;
                        }
                        if let Ok(buf) = fs::read(&path) {
                            *total_bytes = total_bytes.saturating_add(buf.len());
                            entries.insert(key, crate::reader::decode_latin1(&buf));
                        }
                    }
                }
                ancestors.pop();
            }
            let mut ancestors = Vec::new();
            let mut dirs_visited = 0usize;
            walk_scripts(
                game_root,
                &loose_root,
                0,
                &mut ancestors,
                &mut dirs_visited,
                &mut total_bytes,
                &mut entries,
            );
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

    /// Returns the raw Lua source for `script_path_or_name` via RBR's regional fallback
    /// (`scripts/<region>/<basename>` -> `scripts/<basename>`, `RBR!0x0043cdd0`).
    #[must_use]
    pub fn get_script(&self, region: &str, script_path_or_name: &str) -> Option<&str> {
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
        self.entries
            .get(&reg_key)
            .or_else(|| self.entries.get(&fallback_key))
            .map(String::as_str)
    }

    /// Iterates over all indexed `(normalized_path, source)` pairs in `ScriptsIndex`.
    pub fn all_scripts(&self) -> impl Iterator<Item = (&str, &str)> {
        self.entries.iter().map(|(k, v)| (k.as_str(), v.as_str()))
    }

    /// Resolves `script_basename` (e.g. `"load_marshal_walk.lua"`) using RBR's exact lookup
    /// (`RBR!0x0043cdd0`): `scripts/<region>/<basename>`, then `scripts/<basename>`.
    /// Also resolves any paired `run_*.lua` `Trigger(0, 1)` state transition (`RBR!0x00443d00`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0043cdd0, rbr_sse_non4gb:0x0043d0a0, rbr_sse_non4gb:0x00443d00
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
        let src = self.get_script(region, &base)?;
        let mut spec = parse_character_lua(&base, src)?;
        if let Some(stem) = base.strip_prefix("load_") {
            let run_name = format!("run_{stem}");
            if let Some(run_src) = self.get_script(region, &run_name) {
                spec.trigger_next_state = extract_trigger_next_state(run_src);
            }
        }
        Some(spec)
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
    let create_collision_mesh = extract_create_collision_mesh(source);
    let trigger_next_state = extract_trigger_next_state(source);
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
        create_collision_mesh,
        trigger_next_state,
    })
}

fn extract_create_collision_mesh(source: &str) -> bool {
    let mut rt = LuaScriptRuntime::new();
    let mut host = RecordingLuaHost::default();
    if rt.load_script(source).is_ok()
        && rt.has_function("CreateCollisionMesh")
        && let Ok(vals) = rt.call("CreateCollisionMesh", &[], &mut host)
        && let Some(first) = vals.first()
    {
        return first.as_i32() != 0;
    }
    false
}

fn extract_trigger_next_state(source: &str) -> Option<u32> {
    let mut rt = LuaScriptRuntime::new();
    let mut host = RecordingLuaHost::default();
    if rt.load_script(source).is_ok()
        && rt.has_function("Trigger")
        && let Ok(vals) = rt.call("Trigger", &[LuaValue::Number(0.0), LuaValue::Number(1.0)], &mut host)
        && let Some(first) = vals.first()
    {
        let n = first.as_i32();
        if n > 0 {
            return Some(n as u32);
        }
    }
    None
}

/// Retail deterministic LCG PRNG used by `LuaRandom(min, max)` (`RBR!0x0043bdb0`).
///
/// `seed = seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3)`.
///
/// Provenance: rbr_sse_non4gb:0x0043bdb0, rbr_sse_non4gb:0x0043be90
#[must_use]
pub fn rbr_lua_random_step(seed: &mut u32, min: i32, max: i32) -> i32 {
    *seed = seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3);
    if max <= min {
        return min;
    }
    let span = (max as i64 - min as i64 + 1) as u64;
    min + (u64::from(*seed) % span) as i32
}

/// Retail `LuaRandom(min, max)` with optional without-replacement unique-draw mode
/// (`RBR!0x0043bce0`, `0x0043bd30`, `0x0043bdb0` `0x43be26..0x43be45`).
///
/// When `unique_group_id == 0` or `drawn_values.len() >= range`, behaves identically to
/// [`rbr_lua_random_step`]. Otherwise writes `*seed` once (`RBR!0x0043bddb`) and linearly probes
/// a local `probe` counter (`0x0043be2b: inc ecx`) without mutating `*seed` on collision until an
/// undrawn value is found, then records it into `drawn_values`. Faithfully reproduces retail
/// `0x0043be40..0x0043be45`, whose collision re-scan resets `i = 0; i++` (continuing from index `1`
/// and skipping `drawn_values[0]` after the first collision).
///
/// Provenance: rbr_sse_non4gb:0x0043bce0, rbr_sse_non4gb:0x0043bd30, rbr_sse_non4gb:0x0043bdb0
#[must_use]
pub fn rbr_lua_random_step_unique(
    seed: &mut u32,
    unique_group_id: u32,
    drawn_values: &mut Vec<i32>,
    min: i32,
    max: i32,
) -> i32 {
    *seed = seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3);
    if max <= min {
        return min;
    }
    let span = (max as i64 - min as i64 + 1) as u64;
    let mut probe = *seed;
    let mut val = min + (u64::from(probe) % span) as i32;
    if unique_group_id != 0 && (drawn_values.len() as u64) < span {
        let mut i = 0usize;
        let mut guard = 0u64;
        while i < drawn_values.len() && guard < span {
            if drawn_values[i] == val {
                probe = probe.wrapping_add(1);
                val = min + (u64::from(probe) % span) as i32;
                guard += 1;
                // Retail `0x0043be40..0x0043be45`: `xor eax, eax` followed by loop `inc eax` -> `i = 1`.
                i = 1;
                continue;
            }
            i += 1;
        }
        drawn_values.push(val);
    }
    val
}

/// Standalone retail Lua PRNG state matching globals `DAT_007ea1f4` (`seed`), `DAT_007ea1f8`
/// (`unique_group_id`), and `DAT_007ea200` (`drawn_values`) (`RBR!0x0043bce0`, `0x0043bd30`,
/// `0x0043bdb0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LuaRandomState {
    pub seed: u32,
    pub unique_group_id: u32,
    pub drawn_values: Vec<i32>,
}

impl Default for LuaRandomState {
    fn default() -> Self {
        Self {
            seed: 0x1234_5678,
            unique_group_id: 0,
            drawn_values: Vec::new(),
        }
    }
}

impl LuaRandomState {
    /// Activates without-replacement unique-draw mode for `group_id` (`RBR!0x0043bce0`), clearing
    /// prior draw history whenever `group_id` changes.
    ///
    /// Provenance: rbr_sse_non4gb:0x0043bce0
    pub fn set_unique_draw_group(&mut self, group_id: u32) {
        if group_id != self.unique_group_id {
            self.drawn_values.clear();
            self.unique_group_id = group_id;
        }
    }

    /// Disables unique-draw mode and clears draw history (`RBR!0x0043bd30`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0043bd30
    pub fn clear_unique_draw(&mut self) {
        self.drawn_values.clear();
        self.unique_group_id = 0;
    }

    /// Steps the PRNG over inclusive `[min, max]` (`RBR!0x0043bdb0`).
    #[must_use]
    pub fn step(&mut self, min: i32, max: i32) -> i32 {
        rbr_lua_random_step_unique(
            &mut self.seed,
            self.unique_group_id,
            &mut self.drawn_values,
            min,
            max,
        )
    }
}

/// Dynamic value in [`LuaScriptRuntime`].
#[derive(Debug, Clone, PartialEq)]
pub enum LuaValue {
    Nil,
    Number(f64),
    Str(String),
}

impl LuaValue {
    #[must_use]
    pub fn is_truthy(&self) -> bool {
        !matches!(self, Self::Nil)
    }

    #[must_use]
    pub fn as_f64(&self) -> f64 {
        match self {
            Self::Number(n) => *n,
            Self::Str(s) => s.trim().parse::<f64>().unwrap_or(0.0),
            Self::Nil => 0.0,
        }
    }

    #[must_use]
    pub fn as_i32(&self) -> i32 {
        self.as_f64().trunc() as i32
    }

    #[must_use]
    pub fn as_bool_lua4(&self) -> bool {
        match self {
            Self::Nil => false,
            Self::Number(n) => *n != 0.0,
            Self::Str(s) => !s.is_empty(),
        }
    }

    #[must_use]
    pub fn to_lua_string(&self) -> String {
        match self {
            Self::Nil => "nil".to_string(),
            Self::Number(n) => {
                if n.fract() == 0.0 && n.abs() < 1e15 {
                    format!("{}", *n as i64)
                } else {
                    format!("{n}")
                }
            }
            Self::Str(s) => s.clone(),
        }
    }
}

/// Host bindings invoked by shipped `Scripts.rbz` Lua scripts (`tolua_CPC_Application_open`
/// `RBR!0x0043bf40` — all 10 active runtime bindings across all 750 shipped `.lua` files).
///
/// Provenance: rbr_sse_non4gb:0x0043bf40, rbr_sse_non4gb:0x00439e30, rbr_sse_non4gb:0x0043be90
pub trait RbrLuaHost {
    fn load_character(
        &mut self,
        sgs: &str,
        ini: &str,
        shaders: &str,
        id: &str,
        role: &str,
        no_cull: bool,
    );
    fn load_human_character(
        &mut self,
        sgs: &str,
        ini: &str,
        shaders: &str,
        driver_ini: &str,
        id: &str,
        role: &str,
    );
    fn load_animation(&mut self, sga: &str, name: &str);
    fn add_animation_to_character(&mut self, char_id: &str, anim_name: &str);
    fn place_character_at_car(&mut self, b0: bool, b1: bool, attach: bool);
    fn trigger_birdstrike(&mut self);
    fn get_crashed_car_id(&self, site_idx: i32) -> i32;
    fn get_rally_place(&self, place_1based: i32) -> i32;
    fn lua_random(&mut self, min: i32, max: i32) -> i32;
}

/// Recorded `app:LoadCharacter` / `LoadHumanCharacter` invocation captured by [`RecordingLuaHost`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedLuaCharacter {
    pub sgs: String,
    pub ini: String,
    pub shaders: String,
    pub driver_ini: Option<String>,
    pub id: String,
    pub role: String,
    pub no_cull: bool,
}

/// Recording default implementation of [`RbrLuaHost`] using exact retail `0x0043bdb0` LCG PRNG.
#[derive(Debug, Clone)]
pub struct RecordingLuaHost {
    pub rng_seed: u32,
    pub unique_draw_group: u32,
    pub drawn_random_values: Vec<i32>,
    pub crashed_car_ids: [i32; 8],
    pub rally_places: [i32; 4],
    pub characters: Vec<RecordedLuaCharacter>,
    pub animations: Vec<(String, String)>,
    pub char_animations: Vec<(String, String)>,
    pub place_at_car_calls: Vec<(bool, bool, bool)>,
    pub birdstrike_count: u32,
}

impl Default for RecordingLuaHost {
    fn default() -> Self {
        Self {
            rng_seed: 0x1234_5678,
            unique_draw_group: 0,
            drawn_random_values: Vec::new(),
            crashed_car_ids: [-1; 8],
            rally_places: [0, 1, 2, 14],
            characters: Vec::new(),
            animations: Vec::new(),
            char_animations: Vec::new(),
            place_at_car_calls: Vec::new(),
            birdstrike_count: 0,
        }
    }
}

impl RecordingLuaHost {
    /// Enables unique without-replacement draws for a character group (`RBR!0x0043bce0`).
    pub fn set_unique_draw_group(&mut self, group_id: u32) {
        if group_id != self.unique_draw_group {
            self.drawn_random_values.clear();
            self.unique_draw_group = group_id;
        }
    }

    /// Resets unique-draw mode and clears drawn history (`RBR!0x0043bd30`).
    pub fn clear_unique_draw(&mut self) {
        self.drawn_random_values.clear();
        self.unique_draw_group = 0;
    }
}

impl RbrLuaHost for RecordingLuaHost {
    fn load_character(
        &mut self,
        sgs: &str,
        ini: &str,
        shaders: &str,
        id: &str,
        role: &str,
        no_cull: bool,
    ) {
        self.characters.push(RecordedLuaCharacter {
            sgs: normalize_rel_asset_path(sgs),
            ini: normalize_rel_asset_path(ini),
            shaders: normalize_rel_asset_path(shaders),
            driver_ini: None,
            id: id.to_string(),
            role: role.to_string(),
            no_cull,
        });
    }

    fn load_human_character(
        &mut self,
        sgs: &str,
        ini: &str,
        shaders: &str,
        driver_ini: &str,
        id: &str,
        role: &str,
    ) {
        self.characters.push(RecordedLuaCharacter {
            sgs: normalize_rel_asset_path(sgs),
            ini: normalize_rel_asset_path(ini),
            shaders: normalize_rel_asset_path(shaders),
            driver_ini: Some(normalize_rel_asset_path(driver_ini)),
            id: id.to_string(),
            role: role.to_string(),
            no_cull: false,
        });
    }

    fn load_animation(&mut self, sga: &str, name: &str) {
        self.animations
            .push((normalize_rel_asset_path(sga), name.to_string()));
    }

    fn add_animation_to_character(&mut self, char_id: &str, anim_name: &str) {
        self.char_animations
            .push((char_id.to_string(), anim_name.to_string()));
    }

    fn place_character_at_car(&mut self, b0: bool, b1: bool, attach: bool) {
        self.place_at_car_calls.push((b0, b1, attach));
    }

    fn trigger_birdstrike(&mut self) {
        self.birdstrike_count += 1;
    }

    fn get_crashed_car_id(&self, site_idx: i32) -> i32 {
        usize::try_from(site_idx)
            .ok()
            .and_then(|i| self.crashed_car_ids.get(i).copied())
            .unwrap_or(-1)
    }

    fn get_rally_place(&self, place_1based: i32) -> i32 {
        usize::try_from(place_1based.saturating_sub(1))
            .ok()
            .and_then(|i| self.rally_places.get(i).copied())
            .unwrap_or(-1)
    }

    fn lua_random(&mut self, min: i32, max: i32) -> i32 {
        rbr_lua_random_step_unique(
            &mut self.rng_seed,
            self.unique_draw_group,
            &mut self.drawn_random_values,
            min,
            max,
        )
    }
}

#[derive(Debug, Clone, PartialEq)]
enum LuaTok {
    Ident(String),
    Number(f64),
    Str(String),
    Local,
    Function,
    End,
    If,
    Then,
    ElseIf,
    Else,
    Return,
    And,
    Or,
    Not,
    Nil,
    LParen,
    RParen,
    Comma,
    Colon,
    Dot,
    Concat,
    Eq,
    EqEq,
    NotEq,
    Lt,
    Le,
    Gt,
    Ge,
    Plus,
    Minus,
    Star,
    Slash,
    Semi,
    Eof,
}

fn lex_lua(src: &str) -> std::result::Result<Vec<LuaTok>, String> {
    let b = src.as_bytes();
    let mut i = 0usize;
    let mut toks = Vec::new();
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        // Line comment `-- ...`
        if c == b'-' && i + 1 < b.len() && b[i + 1] == b'-' {
            i += 2;
            while i < b.len() && b[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        // String literal `"..."` or `'...'`
        if c == b'"' || c == b'\'' {
            let quote = c;
            i += 1;
            let mut s = String::new();
            while i < b.len() && b[i] != quote {
                if b[i] == b'\\' && i + 1 < b.len() {
                    let esc_ch = src[i + 1..].chars().next().unwrap_or('\0');
                    let esc = match esc_ch {
                        'n' => '\n',
                        'r' => '\r',
                        't' => '\t',
                        other => other,
                    };
                    s.push(esc);
                    i += 1 + esc_ch.len_utf8();
                } else {
                    let ch = src[i..].chars().next().unwrap_or('\0');
                    s.push(ch);
                    i += ch.len_utf8();
                }
            }
            if i >= b.len() {
                return Err("unterminated Lua string literal".to_string());
            }
            i += 1;
            toks.push(LuaTok::Str(s));
            continue;
        }
        // Number literal
        if c.is_ascii_digit() || (c == b'.' && i + 1 < b.len() && b[i + 1].is_ascii_digit()) {
            let start = i;
            let mut seen_dot = c == b'.';
            i += 1;
            while i < b.len() {
                if b[i].is_ascii_digit() {
                    i += 1;
                } else if b[i] == b'.' && !seen_dot && (i + 1 >= b.len() || b[i + 1] != b'.') {
                    seen_dot = true;
                    i += 1;
                } else {
                    break;
                }
            }
            let num_str = std::str::from_utf8(&b[start..i]).unwrap_or("0");
            let val = num_str
                .parse::<f64>()
                .map_err(|_| format!("invalid Lua number '{num_str}'"))?;
            toks.push(LuaTok::Number(val));
            continue;
        }
        // Identifier or keyword
        if c.is_ascii_alphabetic() || c == b'_' {
            let start = i;
            i += 1;
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_') {
                i += 1;
            }
            let word = std::str::from_utf8(&b[start..i]).unwrap_or("");
            let tok = match word {
                "local" => LuaTok::Local,
                "function" => LuaTok::Function,
                "end" => LuaTok::End,
                "if" => LuaTok::If,
                "then" => LuaTok::Then,
                "elseif" => LuaTok::ElseIf,
                "else" => LuaTok::Else,
                "return" => LuaTok::Return,
                "and" => LuaTok::And,
                "or" => LuaTok::Or,
                "not" => LuaTok::Not,
                "nil" => LuaTok::Nil,
                _ => LuaTok::Ident(word.to_string()),
            };
            toks.push(tok);
            continue;
        }
        // Two-char punctuation
        if i + 1 < b.len() {
            let pair = (c, b[i + 1]);
            let two = match pair {
                (b'.', b'.') => Some(LuaTok::Concat),
                (b'=', b'=') => Some(LuaTok::EqEq),
                (b'~', b'=') => Some(LuaTok::NotEq),
                (b'<', b'=') => Some(LuaTok::Le),
                (b'>', b'=') => Some(LuaTok::Ge),
                _ => None,
            };
            if let Some(t) = two {
                toks.push(t);
                i += 2;
                continue;
            }
        }
        let single = match c {
            b'(' => LuaTok::LParen,
            b')' => LuaTok::RParen,
            b',' => LuaTok::Comma,
            b':' => LuaTok::Colon,
            b'.' => LuaTok::Dot,
            b'=' => LuaTok::Eq,
            b'<' => LuaTok::Lt,
            b'>' => LuaTok::Gt,
            b'+' => LuaTok::Plus,
            b'-' => LuaTok::Minus,
            b'*' => LuaTok::Star,
            b'/' => LuaTok::Slash,
            b';' => LuaTok::Semi,
            other => return Err(format!("unexpected Lua token '{}'", other as char)),
        };
        toks.push(single);
        i += 1;
    }
    toks.push(LuaTok::Eof);
    Ok(toks)
}

#[derive(Debug, Clone)]
enum LuaBinOp {
    Or,
    And,
    Eq,
    NotEq,
    Lt,
    Le,
    Gt,
    Ge,
    Concat,
    Add,
    Sub,
    Mul,
    Div,
}

#[derive(Debug, Clone)]
enum LuaExpr {
    Nil,
    Number(f64),
    Str(String),
    Var(String),
    UnaryNeg(Box<LuaExpr>),
    UnaryNot(Box<LuaExpr>),
    Binary(LuaBinOp, Box<LuaExpr>, Box<LuaExpr>),
    Call {
        target: String,
        method: Option<String>,
        args: Vec<LuaExpr>,
    },
}

#[derive(Debug, Clone)]
enum LuaStmt {
    Local {
        names: Vec<String>,
        values: Vec<LuaExpr>,
    },
    Assign {
        names: Vec<String>,
        values: Vec<LuaExpr>,
    },
    FuncDef {
        name: String,
        params: Vec<String>,
        body: Vec<LuaStmt>,
    },
    If {
        branches: Vec<(LuaExpr, Vec<LuaStmt>)>,
        else_body: Vec<LuaStmt>,
    },
    Return(Vec<LuaExpr>),
    Expr(LuaExpr),
}

/// Maximum nesting depth for Lua blocks, statements, and expressions (`A1-O1-10`).
const MAX_LUA_PARSE_DEPTH: usize = 128;

struct LuaParser {
    toks: Vec<LuaTok>,
    pos: usize,
    depth: usize,
}

impl LuaParser {
    fn enter_depth(&mut self) -> std::result::Result<(), String> {
        if self.depth >= MAX_LUA_PARSE_DEPTH {
            return Err("Lua nesting depth limit exceeded".to_string());
        }
        self.depth += 1;
        Ok(())
    }

    fn leave_depth(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }
    fn peek(&self) -> &LuaTok {
        self.toks.get(self.pos).unwrap_or(&LuaTok::Eof)
    }

    fn peek_n(&self, n: usize) -> &LuaTok {
        self.toks.get(self.pos + n).unwrap_or(&LuaTok::Eof)
    }

    fn bump(&mut self) -> LuaTok {
        let t = self.peek().clone();
        if self.pos < self.toks.len() {
            self.pos += 1;
        }
        t
    }

    fn expect(&mut self, expected: &LuaTok) -> std::result::Result<(), String> {
        if self.peek() == expected {
            self.bump();
            Ok(())
        } else {
            Err(format!("expected {expected:?}, got {:?}", self.peek()))
        }
    }

    fn parse_block(&mut self) -> std::result::Result<Vec<LuaStmt>, String> {
        self.enter_depth()?;
        let res = (|| {
            let mut stmts = Vec::new();
            while !matches!(
                self.peek(),
                LuaTok::Eof | LuaTok::End | LuaTok::Else | LuaTok::ElseIf
            ) {
                if matches!(self.peek(), LuaTok::Semi) {
                    self.bump();
                    continue;
                }
                stmts.push(self.parse_stmt()?);
            }
            Ok(stmts)
        })();
        self.leave_depth();
        res
    }

    fn parse_stmt(&mut self) -> std::result::Result<LuaStmt, String> {
        match self.peek().clone() {
            LuaTok::Local => {
                self.bump();
                let mut names = Vec::new();
                loop {
                    match self.bump() {
                        LuaTok::Ident(s) => names.push(s),
                        other => return Err(format!("expected identifier after local, got {other:?}")),
                    }
                    if matches!(self.peek(), LuaTok::Comma) {
                        self.bump();
                    } else {
                        break;
                    }
                }
                let mut values = Vec::new();
                if matches!(self.peek(), LuaTok::Eq) {
                    self.bump();
                    values = self.parse_expr_list()?;
                }
                Ok(LuaStmt::Local { names, values })
            }
            LuaTok::Function => {
                self.bump();
                let name = match self.bump() {
                    LuaTok::Ident(s) => s,
                    other => return Err(format!("expected function name, got {other:?}")),
                };
                self.expect(&LuaTok::LParen)?;
                let mut params = Vec::new();
                if !matches!(self.peek(), LuaTok::RParen) {
                    loop {
                        match self.bump() {
                            LuaTok::Ident(s) => params.push(s),
                            other => return Err(format!("expected parameter name, got {other:?}")),
                        }
                        if matches!(self.peek(), LuaTok::Comma) {
                            self.bump();
                        } else {
                            break;
                        }
                    }
                }
                self.expect(&LuaTok::RParen)?;
                let body = self.parse_block()?;
                self.expect(&LuaTok::End)?;
                Ok(LuaStmt::FuncDef { name, params, body })
            }
            LuaTok::If => {
                self.bump();
                let mut branches = Vec::new();
                let cond = self.parse_expr()?;
                self.expect(&LuaTok::Then)?;
                let body = self.parse_block()?;
                branches.push((cond, body));
                while matches!(self.peek(), LuaTok::ElseIf) {
                    self.bump();
                    let c = self.parse_expr()?;
                    self.expect(&LuaTok::Then)?;
                    let b = self.parse_block()?;
                    branches.push((c, b));
                }
                let else_body = if matches!(self.peek(), LuaTok::Else) {
                    self.bump();
                    self.parse_block()?
                } else {
                    Vec::new()
                };
                self.expect(&LuaTok::End)?;
                Ok(LuaStmt::If {
                    branches,
                    else_body,
                })
            }
            LuaTok::Return => {
                self.bump();
                if matches!(
                    self.peek(),
                    LuaTok::End | LuaTok::Else | LuaTok::ElseIf | LuaTok::Eof | LuaTok::Semi
                ) {
                    Ok(LuaStmt::Return(Vec::new()))
                } else {
                    Ok(LuaStmt::Return(self.parse_expr_list()?))
                }
            }
            LuaTok::Ident(_)
                if matches!(self.peek_n(1), LuaTok::Eq | LuaTok::Comma) =>
            {
                let mut names = Vec::new();
                loop {
                    match self.bump() {
                        LuaTok::Ident(s) => names.push(s),
                        other => return Err(format!("expected lhs identifier, got {other:?}")),
                    }
                    if matches!(self.peek(), LuaTok::Comma) {
                        self.bump();
                    } else {
                        break;
                    }
                }
                self.expect(&LuaTok::Eq)?;
                let values = self.parse_expr_list()?;
                Ok(LuaStmt::Assign { names, values })
            }
            _ => {
                let expr = self.parse_expr()?;
                if matches!(expr, LuaExpr::Call { .. }) {
                    Ok(LuaStmt::Expr(expr))
                } else {
                    Err(format!("expected call or assignment statement, got {expr:?}"))
                }
            }
        }
    }

    fn parse_expr_list(&mut self) -> std::result::Result<Vec<LuaExpr>, String> {
        let mut out = vec![self.parse_expr()?];
        while matches!(self.peek(), LuaTok::Comma) {
            self.bump();
            out.push(self.parse_expr()?);
        }
        Ok(out)
    }

    fn parse_expr(&mut self) -> std::result::Result<LuaExpr, String> {
        self.enter_depth()?;
        let res = self.parse_or();
        self.leave_depth();
        res
    }

    fn parse_or(&mut self) -> std::result::Result<LuaExpr, String> {
        let mut lhs = self.parse_and()?;
        while matches!(self.peek(), LuaTok::Or) {
            self.bump();
            let rhs = self.parse_and()?;
            lhs = LuaExpr::Binary(LuaBinOp::Or, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_and(&mut self) -> std::result::Result<LuaExpr, String> {
        let mut lhs = self.parse_cmp()?;
        while matches!(self.peek(), LuaTok::And) {
            self.bump();
            let rhs = self.parse_cmp()?;
            lhs = LuaExpr::Binary(LuaBinOp::And, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_cmp(&mut self) -> std::result::Result<LuaExpr, String> {
        let mut lhs = self.parse_concat()?;
        loop {
            let op = match self.peek() {
                LuaTok::EqEq => LuaBinOp::Eq,
                LuaTok::NotEq => LuaBinOp::NotEq,
                LuaTok::Lt => LuaBinOp::Lt,
                LuaTok::Le => LuaBinOp::Le,
                LuaTok::Gt => LuaBinOp::Gt,
                LuaTok::Ge => LuaBinOp::Ge,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_concat()?;
            lhs = LuaExpr::Binary(op, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_concat(&mut self) -> std::result::Result<LuaExpr, String> {
        let mut lhs = self.parse_add()?;
        while matches!(self.peek(), LuaTok::Concat) {
            self.bump();
            let rhs = self.parse_add()?;
            lhs = LuaExpr::Binary(LuaBinOp::Concat, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_add(&mut self) -> std::result::Result<LuaExpr, String> {
        let mut lhs = self.parse_mul()?;
        loop {
            let op = match self.peek() {
                LuaTok::Plus => LuaBinOp::Add,
                LuaTok::Minus => LuaBinOp::Sub,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_mul()?;
            lhs = LuaExpr::Binary(op, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_mul(&mut self) -> std::result::Result<LuaExpr, String> {
        let mut lhs = self.parse_unary()?;
        loop {
            let op = match self.peek() {
                LuaTok::Star => LuaBinOp::Mul,
                LuaTok::Slash => LuaBinOp::Div,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_unary()?;
            lhs = LuaExpr::Binary(op, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> std::result::Result<LuaExpr, String> {
        self.enter_depth()?;
        let res = match self.peek() {
            LuaTok::Minus => {
                self.bump();
                Ok(LuaExpr::UnaryNeg(Box::new(self.parse_unary()?)))
            }
            LuaTok::Not => {
                self.bump();
                Ok(LuaExpr::UnaryNot(Box::new(self.parse_unary()?)))
            }
            _ => self.parse_primary(),
        };
        self.leave_depth();
        res
    }

    fn parse_primary(&mut self) -> std::result::Result<LuaExpr, String> {
        match self.bump() {
            LuaTok::Nil => Ok(LuaExpr::Nil),
            LuaTok::Number(n) => Ok(LuaExpr::Number(n)),
            LuaTok::Str(s) => Ok(LuaExpr::Str(s)),
            LuaTok::LParen => {
                let e = self.parse_expr()?;
                self.expect(&LuaTok::RParen)?;
                Ok(e)
            }
            LuaTok::Ident(name) => {
                if matches!(self.peek(), LuaTok::Colon | LuaTok::Dot) {
                    self.bump();
                    let method = match self.bump() {
                        LuaTok::Ident(m) => m,
                        other => return Err(format!("expected method name, got {other:?}")),
                    };
                    let args = self.parse_call_args()?;
                    Ok(LuaExpr::Call {
                        target: name,
                        method: Some(method),
                        args,
                    })
                } else if matches!(self.peek(), LuaTok::LParen) {
                    let args = self.parse_call_args()?;
                    Ok(LuaExpr::Call {
                        target: name,
                        method: None,
                        args,
                    })
                } else {
                    Ok(LuaExpr::Var(name))
                }
            }
            other => Err(format!("unexpected Lua primary token {other:?}")),
        }
    }

    fn parse_call_args(&mut self) -> std::result::Result<Vec<LuaExpr>, String> {
        self.expect(&LuaTok::LParen)?;
        let mut args = Vec::new();
        if !matches!(self.peek(), LuaTok::RParen) {
            args = self.parse_expr_list()?;
        }
        self.expect(&LuaTok::RParen)?;
        Ok(args)
    }
}

#[derive(Debug, Clone)]
struct LuaFn {
    params: Vec<String>,
    body: Vec<LuaStmt>,
}

/// Zero-dependency pure-Rust Lua 4.0 subset runtime executing RBR's shipped `Scripts.rbz`
/// character & trigger scripts (`RBR!0x005f1170`, `0x0043bf40`, `0x00443a10`, `0x00443d00`).
///
/// Provenance: rbr_sse_non4gb:0x005f1170, rbr_sse_non4gb:0x0043bf40, rbr_sse_non4gb:0x00443a10, rbr_sse_non4gb:0x00443d00
#[derive(Debug, Clone)]
pub struct LuaScriptRuntime {
    globals: HashMap<String, LuaValue>,
    functions: HashMap<String, LuaFn>,
}

impl Default for LuaScriptRuntime {
    fn default() -> Self {
        Self::new()
    }
}

impl LuaScriptRuntime {
    /// Creates a new Lua 4.0 state initialized with RBR's `startup.lua` globals
    /// (`false = 0`, `true = 1`, `rootpath = ".\\"`).
    #[must_use]
    pub fn new() -> Self {
        let mut globals = HashMap::new();
        globals.insert("false".to_string(), LuaValue::Number(0.0));
        globals.insert("true".to_string(), LuaValue::Number(1.0));
        globals.insert("rootpath".to_string(), LuaValue::Str(".\\".to_string()));
        Self {
            globals,
            functions: HashMap::new(),
        }
    }

    /// Parses and executes top-level statements of a Lua script (defining globals and functions).
    pub fn load_script(&mut self, source: &str) -> std::result::Result<(), String> {
        let mut host = RecordingLuaHost::default();
        self.load_script_with_host(source, &mut host)
    }

    /// Parses and executes top-level statements with a live [`RbrLuaHost`].
    pub fn load_script_with_host(
        &mut self,
        source: &str,
        host: &mut dyn RbrLuaHost,
    ) -> std::result::Result<(), String> {
        let toks = lex_lua(source)?;
        let mut parser = LuaParser {
            toks,
            pos: 0,
            depth: 0,
        };
        let stmts = parser.parse_block()?;
        if !matches!(parser.peek(), LuaTok::Eof) {
            return Err(format!("trailing Lua token {:?}", parser.peek()));
        }
        let mut locals = Vec::new();
        let mut steps = 0usize;
        let _ = self.exec_block(&stmts, &mut locals, host, &mut steps)?;
        Ok(())
    }

    #[must_use]
    pub fn has_function(&self, name: &str) -> bool {
        self.functions.contains_key(name)
    }

    #[must_use]
    pub fn get_global(&self, name: &str) -> Option<&LuaValue> {
        self.globals.get(name)
    }

    /// Invokes a named Lua function (e.g. `"Load"`, `"CreateCollisionMesh"`, `"Update"`,
    /// `"Trigger"`) and returns its multi-return values.
    pub fn call(
        &mut self,
        func_name: &str,
        args: &[LuaValue],
        host: &mut dyn RbrLuaHost,
    ) -> std::result::Result<Vec<LuaValue>, String> {
        let func = self
            .functions
            .get(func_name)
            .cloned()
            .ok_or_else(|| format!("Lua function '{func_name}' not defined"))?;
        let mut scope = HashMap::new();
        for (i, p) in func.params.iter().enumerate() {
            scope.insert(p.clone(), args.get(i).cloned().unwrap_or(LuaValue::Nil));
        }
        let mut locals = vec![scope];
        let mut steps = 0usize;
        Ok(self
            .exec_block(&func.body, &mut locals, host, &mut steps)?
            .unwrap_or_default())
    }

    fn lookup_var(&self, name: &str, locals: &[HashMap<String, LuaValue>]) -> LuaValue {
        for scope in locals.iter().rev() {
            if let Some(v) = scope.get(name) {
                return v.clone();
            }
        }
        self.globals.get(name).cloned().unwrap_or(LuaValue::Nil)
    }

    fn assign_var(&mut self, name: &str, val: LuaValue, locals: &mut [HashMap<String, LuaValue>]) {
        for scope in locals.iter_mut().rev() {
            if scope.contains_key(name) {
                scope.insert(name.to_string(), val);
                return;
            }
        }
        self.globals.insert(name.to_string(), val);
    }

    fn exec_block(
        &mut self,
        stmts: &[LuaStmt],
        locals: &mut Vec<HashMap<String, LuaValue>>,
        host: &mut dyn RbrLuaHost,
        steps: &mut usize,
    ) -> std::result::Result<Option<Vec<LuaValue>>, String> {
        const MAX_LUA_STEPS: usize = 50_000;
        for stmt in stmts {
            *steps += 1;
            if *steps > MAX_LUA_STEPS {
                return Err("Lua step budget exceeded".to_string());
            }
            match stmt {
                LuaStmt::Local { names, values } => {
                    let mut evaled = Vec::new();
                    for (i, expr) in values.iter().enumerate() {
                        let vs = self.eval_expr_multi(expr, locals, host, steps)?;
                        if i + 1 == values.len() {
                            evaled.extend(vs);
                        } else {
                            evaled.push(vs.into_iter().next().unwrap_or(LuaValue::Nil));
                        }
                    }
                    if locals.is_empty() {
                        locals.push(HashMap::new());
                    }
                    let top = locals.last_mut().unwrap();
                    for (idx, n) in names.iter().enumerate() {
                        top.insert(n.clone(), evaled.get(idx).cloned().unwrap_or(LuaValue::Nil));
                    }
                }
                LuaStmt::Assign { names, values } => {
                    let mut evaled = Vec::new();
                    for (i, expr) in values.iter().enumerate() {
                        let vs = self.eval_expr_multi(expr, locals, host, steps)?;
                        if i + 1 == values.len() {
                            evaled.extend(vs);
                        } else {
                            evaled.push(vs.into_iter().next().unwrap_or(LuaValue::Nil));
                        }
                    }
                    for (idx, n) in names.iter().enumerate() {
                        let val = evaled.get(idx).cloned().unwrap_or(LuaValue::Nil);
                        self.assign_var(n, val, locals);
                    }
                }
                LuaStmt::FuncDef { name, params, body } => {
                    self.functions.insert(
                        name.clone(),
                        LuaFn {
                            params: params.clone(),
                            body: body.clone(),
                        },
                    );
                }
                LuaStmt::If {
                    branches,
                    else_body,
                } => {
                    let mut matched = false;
                    for (cond, body) in branches {
                        let cv = self.eval_expr(cond, locals, host, steps)?;
                        if cv.is_truthy() {
                            matched = true;
                            locals.push(HashMap::new());
                            let ret = self.exec_block(body, locals, host, steps)?;
                            locals.pop();
                            if ret.is_some() {
                                return Ok(ret);
                            }
                            break;
                        }
                    }
                    if !matched && !else_body.is_empty() {
                        locals.push(HashMap::new());
                        let ret = self.exec_block(else_body, locals, host, steps)?;
                        locals.pop();
                        if ret.is_some() {
                            return Ok(ret);
                        }
                    }
                }
                LuaStmt::Return(exprs) => {
                    let mut vals = Vec::with_capacity(exprs.len());
                    for (i, expr) in exprs.iter().enumerate() {
                        let vs = self.eval_expr_multi(expr, locals, host, steps)?;
                        if i + 1 == exprs.len() {
                            vals.extend(vs);
                        } else {
                            vals.push(vs.into_iter().next().unwrap_or(LuaValue::Nil));
                        }
                    }
                    return Ok(Some(vals));
                }
                LuaStmt::Expr(expr) => {
                    let _ = self.eval_expr(expr, locals, host, steps)?;
                }
            }
        }
        Ok(None)
    }

    fn eval_expr_multi(
        &mut self,
        expr: &LuaExpr,
        locals: &mut Vec<HashMap<String, LuaValue>>,
        host: &mut dyn RbrLuaHost,
        steps: &mut usize,
    ) -> std::result::Result<Vec<LuaValue>, String> {
        if let LuaExpr::Call {
            target,
            method,
            args,
        } = expr
        {
            return self.eval_call(target, method.as_deref(), args, locals, host, steps);
        }
        Ok(vec![self.eval_expr(expr, locals, host, steps)?])
    }

    fn eval_expr(
        &mut self,
        expr: &LuaExpr,
        locals: &mut Vec<HashMap<String, LuaValue>>,
        host: &mut dyn RbrLuaHost,
        steps: &mut usize,
    ) -> std::result::Result<LuaValue, String> {
        match expr {
            LuaExpr::Nil => Ok(LuaValue::Nil),
            LuaExpr::Number(n) => Ok(LuaValue::Number(*n)),
            LuaExpr::Str(s) => Ok(LuaValue::Str(s.clone())),
            LuaExpr::Var(name) => Ok(self.lookup_var(name, locals)),
            LuaExpr::UnaryNeg(e) => Ok(LuaValue::Number(-self.eval_expr(e, locals, host, steps)?.as_f64())),
            LuaExpr::UnaryNot(e) => {
                let v = self.eval_expr(e, locals, host, steps)?;
                Ok(if v.is_truthy() {
                    LuaValue::Nil
                } else {
                    LuaValue::Number(1.0)
                })
            }
            LuaExpr::Binary(op, lhs, rhs) => match op {
                LuaBinOp::And => {
                    let lv = self.eval_expr(lhs, locals, host, steps)?;
                    if !lv.is_truthy() {
                        Ok(lv)
                    } else {
                        self.eval_expr(rhs, locals, host, steps)
                    }
                }
                LuaBinOp::Or => {
                    let lv = self.eval_expr(lhs, locals, host, steps)?;
                    if lv.is_truthy() {
                        Ok(lv)
                    } else {
                        self.eval_expr(rhs, locals, host, steps)
                    }
                }
                _ => {
                    let lv = self.eval_expr(lhs, locals, host, steps)?;
                    let rv = self.eval_expr(rhs, locals, host, steps)?;
                    let b = |cond: bool| {
                        if cond {
                            LuaValue::Number(1.0)
                        } else {
                            LuaValue::Nil
                        }
                    };
                    Ok(match op {
                        LuaBinOp::Eq => b(lv == rv),
                        LuaBinOp::NotEq => b(lv != rv),
                        LuaBinOp::Lt => b(lv.as_f64() < rv.as_f64()),
                        LuaBinOp::Le => b(lv.as_f64() <= rv.as_f64()),
                        LuaBinOp::Gt => b(lv.as_f64() > rv.as_f64()),
                        LuaBinOp::Ge => b(lv.as_f64() >= rv.as_f64()),
                        LuaBinOp::Concat => {
                            LuaValue::Str(format!("{}{}", lv.to_lua_string(), rv.to_lua_string()))
                        }
                        LuaBinOp::Add => LuaValue::Number(lv.as_f64() + rv.as_f64()),
                        LuaBinOp::Sub => LuaValue::Number(lv.as_f64() - rv.as_f64()),
                        LuaBinOp::Mul => LuaValue::Number(lv.as_f64() * rv.as_f64()),
                        LuaBinOp::Div => {
                            let d = rv.as_f64();
                            LuaValue::Number(if d.abs() < 1e-12 { 0.0 } else { lv.as_f64() / d })
                        }
                        LuaBinOp::And | LuaBinOp::Or => unreachable!(),
                    })
                }
            },
            LuaExpr::Call {
                target,
                method,
                args,
            } => {
                let vs = self.eval_call(target, method.as_deref(), args, locals, host, steps)?;
                Ok(vs.into_iter().next().unwrap_or(LuaValue::Nil))
            }
        }
    }

    fn eval_call(
        &mut self,
        target: &str,
        method: Option<&str>,
        arg_exprs: &[LuaExpr],
        locals: &mut Vec<HashMap<String, LuaValue>>,
        host: &mut dyn RbrLuaHost,
        steps: &mut usize,
    ) -> std::result::Result<Vec<LuaValue>, String> {
        let mut args = Vec::with_capacity(arg_exprs.len());
        for e in arg_exprs {
            args.push(self.eval_expr(e, locals, host, steps)?);
        }
        let s_arg = |i: usize| args.get(i).map(LuaValue::to_lua_string).unwrap_or_default();
        let i_arg = |i: usize| args.get(i).map_or(0, LuaValue::as_i32);
        let b_arg = |i: usize| args.get(i).is_some_and(LuaValue::as_bool_lua4);

        if let Some(m) = method {
            if target.eq_ignore_ascii_case("app") {
                match m {
                    "LoadCharacter" => {
                        host.load_character(&s_arg(0), &s_arg(1), &s_arg(2), &s_arg(3), &s_arg(4), false);
                    }
                    "LoadCharacterNoCull" => {
                        host.load_character(&s_arg(0), &s_arg(1), &s_arg(2), &s_arg(3), &s_arg(4), true);
                    }
                    "LoadHumanCharacter" => {
                        host.load_human_character(
                            &s_arg(0),
                            &s_arg(1),
                            &s_arg(2),
                            &s_arg(3),
                            &s_arg(4),
                            &s_arg(5),
                        );
                    }
                    "LoadAnimation" => {
                        host.load_animation(&s_arg(0), &s_arg(1));
                    }
                    "AddAnimationToCharacter" => {
                        host.add_animation_to_character(&s_arg(0), &s_arg(1));
                    }
                    "PlaceCharacterAtCar" => {
                        host.place_character_at_car(b_arg(0), b_arg(1), b_arg(2));
                    }
                    "Birdstrike" => {
                        host.trigger_birdstrike();
                    }
                    // Remaining uncalled `CPC_Application` methods are clean no-ops.
                    _ => {}
                }
            }
            // `dbg:*` (`CPC_DebugSettings`) methods are clean no-ops in release offline play.
            return Ok(vec![LuaValue::Nil]);
        }

        // User-defined Lua function in current script (`A1-O2-8`: cap dynamic call depth so
        // unbounded recursion like `function f() return f() end; f()` returns `Err` instead of
        // overflowing the Rust call stack before `MAX_LUA_STEPS` fires).
        if let Some(func) = self.functions.get(target).cloned() {
            const MAX_LUA_CALL_DEPTH: usize = 64;
            if locals.len() >= MAX_LUA_CALL_DEPTH {
                return Err("Lua call depth exceeded".to_string());
            }
            let mut scope = HashMap::new();
            for (i, p) in func.params.iter().enumerate() {
                scope.insert(p.clone(), args.get(i).cloned().unwrap_or(LuaValue::Nil));
            }
            locals.push(scope);
            let ret = self.exec_block(&func.body, locals, host, steps);
            locals.pop();
            return Ok(ret?.unwrap_or_default());
        }

        // Global C / stdlib bindings (`0x0043bf40`).
        match target {
            "LuaRandom" => {
                let v = host.lua_random(i_arg(0), i_arg(1));
                Ok(vec![LuaValue::Number(f64::from(v))])
            }
            "GetCrashedCarID" => {
                let v = host.get_crashed_car_id(i_arg(0));
                Ok(vec![LuaValue::Number(f64::from(v))])
            }
            "GetRallyPlace" => {
                let v = host.get_rally_place(i_arg(0));
                Ok(vec![LuaValue::Number(f64::from(v))])
            }
            "floor" => Ok(vec![LuaValue::Number(
                args.first().map_or(0.0, LuaValue::as_f64).floor(),
            )]),
            "ceil" => Ok(vec![LuaValue::Number(
                args.first().map_or(0.0, LuaValue::as_f64).ceil(),
            )]),
            "abs" => Ok(vec![LuaValue::Number(
                args.first().map_or(0.0, LuaValue::as_f64).abs(),
            )]),
            "tostring" => Ok(vec![LuaValue::Str(s_arg(0))]),
            "tonumber" => Ok(vec![LuaValue::Number(
                args.first().map_or(0.0, LuaValue::as_f64),
            )]),
            _ => Ok(vec![LuaValue::Nil]),
        }
    }
}

fn normalize_rel_asset_path(raw: &str) -> String {
    let mut s = raw.replace("\\\\", "/").replace('\\', "/");
    while s.contains("//") {
        s = s.replace("//", "/");
    }
    let mut slice = s.trim_start_matches('/');
    while let Some(rest) = slice.strip_prefix("./") {
        slice = rest.trim_start_matches('/');
    }
    slice.to_string()
}

fn extract_quoted_strings(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let bytes = line.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'"' {
            i += 1;
            let mut s = String::new();
            while i < bytes.len() && bytes[i] != b'"' {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    let ch = line[i + 1..].chars().next().unwrap_or('\0');
                    s.push(ch);
                    i += 1 + ch.len_utf8();
                } else {
                    let ch = line[i..].chars().next().unwrap_or('\0');
                    s.push(ch);
                    i += ch.len_utf8();
                }
            }
            if i < bytes.len() {
                out.push(s);
                i += 1;
            }
        } else {
            let ch = line[i..].chars().next().unwrap_or('\0');
            i += ch.len_utf8().max(1);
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
        assert!(!heli.create_collision_mesh, "rescuechopper has CreateCollisionMesh() == 0");
    }

    #[test]
    fn bundle4_lua_runtime_executes_all_750_shipped_scripts_and_collision_triggers() {
        let Some(root) = game_root() else {
            return;
        };
        // 1. Parse and execute `startup.lua` + 100% of `Scripts.rbz` (750 files total) with 0 errors.
        let startup_path = root.join("startup.lua");
        let startup_src = fs::read_to_string(&startup_path).expect("read startup.lua");
        let idx = ScriptsIndex::load(&root);
        let mut total = 0usize;
        let mut collision_yes = 0usize;
        let mut collision_no = 0usize;
        let mut trigger_scripts = 0usize;
        let mut parse_errors = Vec::new();
        for (path, src) in idx.all_scripts() {
            let mut rt = LuaScriptRuntime::new();
            let mut host = RecordingLuaHost::default();
            rt.load_script_with_host(&startup_src, &mut host)
                .expect("startup.lua");
            if let Err(e) = rt.load_script_with_host(src, &mut host) {
                parse_errors.push((path.to_string(), e));
                continue;
            }
            if rt.has_function("CreateCollisionMesh") {
                let vals = rt
                    .call("CreateCollisionMesh", &[], &mut host)
                    .unwrap_or_else(|e| panic!("CreateCollisionMesh in {path}: {e}"));
                if vals.first().map_or(0, LuaValue::as_i32) != 0 {
                    collision_yes += 1;
                } else {
                    collision_no += 1;
                }
            }
            if rt.has_function("Load") {
                let _ = rt
                    .call("Load", &[LuaValue::Number(0.0)], &mut host)
                    .unwrap_or_else(|e| panic!("Load() in {path}: {e}"));
            }
            if rt.has_function("Trigger") {
                trigger_scripts += 1;
                let _ = rt
                    .call("Trigger", &[LuaValue::Number(0.0), LuaValue::Number(1.0)], &mut host)
                    .unwrap_or_else(|e| panic!("Trigger() in {path}: {e}"));
            }
            if rt.has_function("Update") {
                let _ = rt
                    .call("Update", &[LuaValue::Number(0.0)], &mut host)
                    .unwrap_or_else(|e| panic!("Update() in {path}: {e}"));
            }
            total += 1;
        }
        // Warthog shipped 12 malformed `.lua` scripts (`11` `*_test_redbull_*.lua` stray `end` +
        // `scripts/load_cow_walk_03.lua` trailing `<`) plus `18` non-Lua placeholder `load_crash_*.lua`
        // files containing literal `"blah blah blah"`. All remaining shipped scripts must parse & run.
        let mut placeholder_crash_errors = 0usize;
        let mut syntax_errors = 0usize;
        for (p, _) in &parse_errors {
            if p.contains("test_redbull_") || p == "scripts/load_cow_walk_03.lua" {
                syntax_errors += 1;
            } else if p.contains("load_crash_") {
                placeholder_crash_errors += 1;
            } else {
                panic!("unexpected Lua parse error in shipped Scripts.rbz: {p}");
            }
        }
        assert_eq!(syntax_errors, 12, "expected 12 Warthog syntax-error scripts");
        assert_eq!(
            placeholder_crash_errors, 18,
            "expected 18 Warthog placeholder load_crash_*.lua scripts"
        );
        assert!(total >= 719, "expected >=719 valid shipped scripts in Scripts.rbz, ran {total}");
        assert_eq!(collision_yes, 146, "expected exactly 146 CreateCollisionMesh()==1 scripts");
        assert_eq!(collision_no, 71, "expected exactly 71 CreateCollisionMesh()==0 scripts");
        assert_eq!(trigger_scripts, 31, "expected 31 shipped Trigger() scripts");

        // 2. Verify `run_birdstrike.lua` invokes `PlaceCharacterAtCar` & `Birdstrike`.
        let bs_src = idx
            .get_script("pirelli", "run_birdstrike.lua")
            .expect("run_birdstrike.lua");
        let mut rt = LuaScriptRuntime::new();
        let mut host = RecordingLuaHost::default();
        rt.load_script_with_host(&startup_src, &mut host).unwrap();
        rt.load_script_with_host(bs_src, &mut host).unwrap();
        let _ = rt.call("Update", &[LuaValue::Number(1.0)], &mut host).unwrap();
        let _ = rt.call("Update", &[LuaValue::Number(2.0)], &mut host).unwrap();
        let _ = rt.call("Update", &[LuaValue::Number(3.0)], &mut host).unwrap();
        assert_eq!(host.birdstrike_count, 1);
        assert_eq!(
            host.place_at_car_calls,
            vec![(false, false, true), (false, false, false)]
        );

        // 3. Verify `load_first_driver.lua` resolves `GetRallyPlace(1)` + `floor(...)` + `..` concat.
        let fd_src = idx
            .get_script("pirelli", "load_first_driver.lua")
            .expect("load_first_driver.lua");
        let mut rt = LuaScriptRuntime::new();
        let mut host = RecordingLuaHost {
            rally_places: [5, 2, 1, 14], // DriverID=5 -> Team=2, SecDriver=1 -> driver_2_1
            ..Default::default()
        };
        rt.load_script_with_host(&startup_src, &mut host).unwrap();
        rt.load_script_with_host(fd_src, &mut host).unwrap();
        let _ = rt.call("Load", &[LuaValue::Number(0.0)], &mut host).unwrap();
        assert!(
            host.characters
                .iter()
                .any(|c| c.sgs.eq_ignore_ascii_case("Sgs/driver_2_1.sgs")),
            "expected normalized Sgs/driver_2_1.sgs (no leading ./) from GetRallyPlace(1)=5, got {:?}",
            host.characters
        );

        // 4. Verify `resolve_character_script` attaches `create_collision_mesh` & `trigger_next_state`.
        let cow = idx
            .resolve_character_script("montblanc", "load_cow_walk_01.lua")
            .expect("load_cow_walk_01.lua");
        assert_eq!(cow.trigger_next_state, Some(4));
        let marshal = idx
            .resolve_character_script("arctic", "load_marshal_walk.lua")
            .expect("load_marshal_walk.lua");
        assert!(marshal.create_collision_mesh);
        let birdstrike = idx
            .resolve_character_script("montblanc", "load_birdstrike.lua")
            .expect("load_birdstrike.lua");
        assert_eq!(birdstrike.trigger_next_state, Some(1));

        // 5. Verify exact `0x0043bdb0` LCG sequence.
        let mut seed = 1u32;
        let r0 = rbr_lua_random_step(&mut seed, 1, 100);
        assert_eq!(seed, 1u32.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3));
        assert!((1..=100).contains(&r0));
    }

    #[test]
    fn residual_lua_random_unique_draw_without_replacement_0x0043bce0_0x0043bd30() {
        // 1. Group 0 matches `rbr_lua_random_step` bit-for-bit.
        let mut plain_seed = 0xCAFE_BABEu32;
        let mut state = LuaRandomState {
            seed: plain_seed,
            ..Default::default()
        };
        for _ in 0..16 {
            assert_eq!(
                state.step(1, 5),
                rbr_lua_random_step(&mut plain_seed, 1, 5)
            );
            assert_eq!(state.seed, plain_seed);
        }

        // 2. Non-zero group records draws up to span, preserves history on same group ID,
        //    clears on group switch, and matches retail `0x0043be40..0x0043be45` re-scan at index 1.
        state.set_unique_draw_group(42);
        let mut seen = Vec::new();
        for _ in 0..5 {
            let v = state.step(1, 5);
            assert!((1..=5).contains(&v));
            seen.push(v);
        }
        assert_eq!(state.drawn_values.len(), 5);
        // Calling `set_unique_draw_group` with the same ID does NOT clear history (`0x0043bce0`).
        state.set_unique_draw_group(42);
        assert_eq!(state.drawn_values.len(), 5);
        // Switching group ID clears history cleanly.
        state.set_unique_draw_group(43);
        assert!(state.drawn_values.is_empty());
        // Direct collision re-scan test (`0x0043be40..0x0043be45`): when `drawn = [2, 1]` and
        // initial roll hits `1`, probing `probe + 1` wraps to `2` (`drawn[0]`) which is skipped by
        // the retail `i = 1` re-scan so `2` is returned.
        let mut d = vec![2, 1];
        // Pick a seed whose next LCG step has `seed % 3 == 0` -> `min(1) + 0 = 1` (collides with drawn[1]).
        let mut s = 0u32;
        while !s
            .wrapping_mul(0x0200_0081)
            .wrapping_sub(0x19dc_0be3)
            .is_multiple_of(3)
        {
            s = s.wrapping_add(1);
        }
        assert_eq!(rbr_lua_random_step_unique(&mut s, 99, &mut d, 1, 3), 2);

        // 3. `clear_unique_draw` (`0x0043bd30`) resets group to 0 and clears history.
        state.clear_unique_draw();
        assert_eq!(state.unique_group_id, 0);
        assert!(state.drawn_values.is_empty());

        // 4. Verify `*seed` advances strictly once per draw even on collision (`RBR!0x0043bddb`/`0x0043be2b`).
        let mut s_unique = 0x1234_5678u32;
        let mut s_plain = 0x1234_5678u32;
        let mut drawn = Vec::new();
        for _ in 0..5 {
            let _ = rbr_lua_random_step_unique(&mut s_unique, 7, &mut drawn, 1, 5);
            let _ = rbr_lua_random_step(&mut s_plain, 1, 5);
            assert_eq!(
                s_unique, s_plain,
                "collision probing must use local register without mutating persistent LCG seed"
            );
        }
    }

    #[test]
    fn a1_o3_2_lua_string_literals_preserve_latin1_without_double_encoding() {
        // Raw Latin-1 byte 0xE5 ('å') decoded by `decode_latin1` into UTF-8 `"\u{e5}"`
        // must remain `"å"` (NOT double-encoded `"Ã¥"`) in both `lex_lua` and `extract_quoted_strings`.
        let raw = b"msg = \"B\xe5t \\\"\\xe5\" -- comment \xe5\n";
        let decoded = crate::reader::decode_latin1(raw);
        let toks = lex_lua(&decoded).expect("lex_lua latin1 string");
        let str_tok = toks
            .iter()
            .find_map(|t| match t {
                LuaTok::Str(s) => Some(s.as_str()),
                _ => None,
            })
            .expect("string token");
        assert!(
            str_tok.starts_with("Båt "),
            "A1-O3-2: lex_lua must preserve single-char Latin-1 'å', got {str_tok:?}"
        );
        let escaped_raw = b"say(\"\\x\xe5\")";
        let escaped_dec = crate::reader::decode_latin1(escaped_raw);
        let qs = extract_quoted_strings(&escaped_dec);
        assert_eq!(qs, vec!["xå".to_string()]);
    }
}
