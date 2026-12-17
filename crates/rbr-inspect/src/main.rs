//! CLI inspector for RSF Richard Burns Rally game directories and individual asset files.

use std::collections::BTreeMap;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use rbr_formats::arp::ArpFile;
use rbr_formats::bnk::FmodBank;
use rbr_formats::btb::{BtbStage, is_btb_stage_dir};
use rbr_formats::catalog::{GameCatalog, StageFormatKind};
use rbr_formats::col::ColFile;
use rbr_formats::dat::DatArchive;
use rbr_formats::dds::DdsImage;
use rbr_formats::dls::DlsFile;
use rbr_formats::eng::EngSound;
use rbr_formats::fmod_studio::{FmodStudioProject, parse_strings_bank_stdt};
use rbr_formats::fnc::FncFile;
use rbr_formats::ini::{
    IniDoc, TextureFilenameMap, parse_cars_ini, parse_stage_texture_info, parse_tracks_ini,
};
use rbr_formats::lbs::LbsFile;
use rbr_formats::locale::LocaleStringTable;
use rbr_formats::lsp::LspDocument;
use rbr_formats::mat::MatFile;
use rbr_formats::profile::DriverProfile;
use rbr_formats::replay::{GhoGhostFile, ReplayRecording, RplReplayFile};
use rbr_formats::season::TrackInfoDat;
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgc::{SgcFile, SgcScene};
use rbr_formats::sgs::SgsCharacter;
use rbr_formats::trk::TrkFile;
use rbr_formats::vfs::{RbrVfs, list_rbz_entries, read_rbz_entry};
use rbr_formats::xfile::{XMesh, parse_xforms};

const USAGE: &str = "\
Usage:
  rbr-inspect [--help | -h]
  rbr-inspect <file | archive.rbz::member | btb-stage-dir | game-root>
  rbr-inspect --sweep <game-root>

Supported formats:
  .rbz, .zip, .ini, .lsp, .mat, .trk, .col, .dls, .fnc, .lbs/.lb2,
  .sgc, .sgs, .sga, .dds, .bank, .dat, .rpl, .gho/.ghc, .rbrrpl, .arp,
  .x, .xform, .pro, .rbr, .eng, bstrings.* (LOCF), and BTB stage directories.";

#[derive(Debug, PartialEq, Eq)]
enum CliAction {
    Help,
    Inspect(String),
    Sweep(PathBuf),
}

fn parse_cli_args<I, S>(args: I) -> Result<CliAction, String>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let items: Vec<String> = args.into_iter().map(Into::into).collect();
    if items.is_empty() {
        return Err("missing target path".to_string());
    }
    if items.len() == 1 && matches!(items[0].as_str(), "-h" | "--help") {
        return Ok(CliAction::Help);
    }
    if items[0] == "--sweep" {
        if items.len() != 2 || items[1].starts_with('-') {
            return Err("--sweep expects exactly one <game-root> directory".to_string());
        }
        return Ok(CliAction::Sweep(PathBuf::from(&items[1])));
    }
    if items[0].starts_with('-') {
        return Err(format!("unknown option '{}'", items[0]));
    }
    if items.len() > 1 {
        return Err(format!("unexpected extra argument '{}'", items[1]));
    }
    Ok(CliAction::Inspect(items[0].clone()))
}

fn main() -> ExitCode {
    let action = match parse_cli_args(env::args().skip(1)) {
        Ok(CliAction::Help) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Ok(act) => act,
        Err(msg) => {
            eprintln!("error: {msg}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    let result = match action {
        CliAction::Help => unreachable!(),
        CliAction::Inspect(spec) => inspect_spec(&spec),
        CliAction::Sweep(root) => sweep_game_root(&root),
    };

    match result {
        Ok(output) => {
            print!("{output}");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn inspect_spec(spec: &str) -> Result<String, Box<dyn std::error::Error>> {
    // Support `archive.rbz::member/path` and `archive.zip::member/path` even when parent dir has `::`.
    if let Some((archive_str, member)) = spec.rsplit_once("::") {
        let archive_path = Path::new(archive_str);
        if !archive_path.is_file() {
            return Err(format!("archive not found: {}", archive_path.display()).into());
        }
        let bytes = read_rbz_entry(archive_path, member)?;
        return inspect_bytes(spec, member, &bytes);
    }

    let target = Path::new(spec);
    if target.is_dir() {
        if is_btb_stage_dir(target) {
            return inspect_btb_dir(target);
        }
        return inspect_game_root(target);
    }
    inspect_file(target)
}

fn inspect_file(path: &Path) -> Result<String, Box<dyn std::error::Error>> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if matches!(ext.as_str(), "rbz" | "zip") {
        let entries = list_rbz_entries(path)?;
        let mut out = format!("{}: RBZ/ZIP ({} entries)\n", path.display(), entries.len());
        for e in entries.iter().take(15) {
            out.push_str(&format!("  {e}\n"));
        }
        return Ok(out);
    }
    if ext == "pro" {
        let prof = DriverProfile::load_pro(path)
            .ok_or_else(|| format!("failed to parse .pro profile {}", path.display()))?;
        return Ok(format!(
            "{}: PRO profile '{}' (mulligatawny={}, voice='{}', style='{}', lead={:.1}s, pts={}, stages={})\n",
            path.display(),
            prof.name,
            prof.mulligatawny_unlocked,
            prof.voice_pack,
            prof.pacenote_style,
            prof.pacenote_lead_s,
            prof.season_points,
            prof.stages_completed
        ));
    }

    let bytes = fs::read(path)?;
    let label = path.display().to_string();
    let filename = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or(&label);
    inspect_bytes(&label, filename, &bytes)
}

fn inspect_bytes(
    label: &str,
    filename: &str,
    bytes: &[u8],
) -> Result<String, Box<dyn std::error::Error>> {
    let base_lower = filename
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or(filename)
        .to_ascii_lowercase();
    let ext = Path::new(&base_lower)
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("");

    // `bstrings.*` binary locale tables start with LE u32 `0x4c4f4346` (`b"FCOL"`) regardless of
    // language extension (`.eng`, `.fre`, `.ger`, etc.).
    if bytes.starts_with(b"FCOL") || base_lower.starts_with("bstrings.") {
        let loc = LocaleStringTable::parse(bytes)?;
        return Ok(format!("{label}: LOCF locale table ({} strings)\n", loc.len()));
    }

    match ext {
        "ini" => {
            let doc = IniDoc::parse_bytes(bytes);
            let mut out = format!("{label}: INI ({} sections)\n", doc.section_count());
            let cars = parse_cars_ini(&doc);
            if !cars.is_empty() {
                out.push_str(&format!("  Cars.ini slots: {}\n", cars.len()));
            }
            let tracks = parse_tracks_ini(&doc);
            if !tracks.is_empty() {
                out.push_str(&format!("  Tracks.ini maps: {}\n", tracks.len()));
            }
            let tinfo = parse_stage_texture_info(&doc);
            if !tinfo.textures.is_empty() {
                out.push_str(&format!(
                    "  TextureInfo: {} textures, {} shadow maps\n",
                    tinfo.textures.len(),
                    tinfo.shadow_textures.len()
                ));
            }
            Ok(out)
        }
        "lsp" => {
            let decoded = rbr_formats::profile::decrypt_lsp_if_encrypted(bytes);
            let doc = LspDocument::parse_bytes(&decoded)?;
            let defs = doc.def_entries();
            Ok(format!(
                "{label}: LSP ({} nodes, {} DefManager entries)\n",
                doc.node_count(),
                defs.len()
            ))
        }
        "mat" => {
            let mat = MatFile::parse(bytes)?;
            let total_tiles: usize = mat.sets.iter().map(|s| s.maps.len()).sum();
            let mut out = format!(
                "{label}: MAT ({} sets, {} tiles)\n",
                mat.sets.len(),
                total_tiles
            );
            for s in &mat.sets {
                out.push_str(&format!("  [{}] {} tiles\n", s.name, s.maps.len()));
            }
            Ok(out)
        }
        "trk" => {
            let trk = TrkFile::parse(bytes)?;
            let total_insts: usize = trk.shape_meshes.iter().map(|m| m.instances.len()).sum();
            Ok(format!(
                "{label}: TRK ({} chunks, {} driveline pts len={:.1}m, {} shape meshes, {} instances)\n",
                trk.chunks.len(),
                trk.driveline.len(),
                trk.total_length(),
                trk.shape_meshes.len(),
                total_insts
            ))
        }
        "col" => {
            let col = ColFile::parse(bytes)?;
            Ok(format!(
                "{label}: COL (root v{} kind={}, {} subchunks, {} verts, {} BVH nodes, {} tris, brake_wall={}, {} perm + {} wet water)\n",
                col.root.version,
                col.root.kind,
                col.subchunks.len(),
                col.total_vertices(),
                col.total_bvh_nodes(),
                col.total_triangles(),
                col.root.has_brake_wall,
                col.root.water_volumes.len(),
                col.root.wet_water_volumes.len()
            ))
        }
        "dls" => {
            let dls = DlsFile::parse(bytes)?;
            let pn_cnt = dls.driveline_set().map_or(0, |s| s.pacenotes.len());
            Ok(format!(
                "{label}: DLS (v{}.{}, {} sets, {} driveline pacenotes, {} TV cams, {} respawn spheres, {} emitters, {} strings)\n",
                dls.major_version,
                dls.minor_version,
                dls.animation_sets.len(),
                pn_cnt,
                dls.camera_descriptors.len(),
                dls.respawn_spheres.len(),
                dls.particle_emitters.len(),
                dls.strings.len()
            ))
        }
        "fnc" => {
            let fnc = FncFile::parse(bytes)?;
            Ok(format!(
                "{label}: FNC (v{}, {} fences, {} posts, {} textures)\n",
                fnc.version,
                fnc.fences.len(),
                fnc.total_posts(),
                fnc.texture_names.len()
            ))
        }
        "lbs" | "lb2" => {
            let lbs = LbsFile::parse(bytes)?;
            Ok(format!(
                "{label}: LBS ({} chunks, {} textures, {} driveline pts, {} anim placements, {} anim groups, start_loc={}, {:.2} MiB geometry, exporter={:?})\n",
                lbs.chunks.len(),
                lbs.textures.len(),
                lbs.driveline.len(),
                lbs.animated_placements.len(),
                lbs.animation_groups.len(),
                lbs.start_location.is_some(),
                lbs.geometry_bytes() as f64 / (1024.0 * 1024.0),
                lbs.exporter_info
            ))
        }
        "sgc" => {
            let sgc = SgcFile::parse(bytes)?;
            let scene = SgcScene::parse(bytes)?;
            let verts: usize = scene.meshes.iter().map(|m| m.positions.len()).sum();
            let tris: usize = scene.meshes.iter().map(|m| m.indices.len() / 3).sum();
            let deform: usize = scene
                .meshes
                .iter()
                .filter(|m| m.deform.is_some())
                .count();
            Ok(format!(
                "{label}: SGC ({} chunks, {} materials, {} meshes [{} deformable], {} nodes, {} verts, {} tris)\n",
                sgc.chunks.len(),
                scene.materials.len(),
                scene.meshes.len(),
                deform,
                scene.transform_nodes.len(),
                verts,
                tris
            ))
        }
        "sgs" => {
            let sgs = SgsCharacter::parse(bytes)?;
            let skinned = sgs.meshes.iter().filter(|m| m.skin.is_some()).count();
            let static_m = sgs.meshes.len() - skinned;
            let verts: usize = sgs.meshes.iter().map(|m| m.positions.len()).sum();
            let tris: usize = sgs.meshes.iter().map(|m| m.indices.len() / 3).sum();
            Ok(format!(
                "{label}: SGS ({} bones, {} meshes [{} skinned, {} static], {} materials, {} verts, {} tris, time=[{:.2}..{:.2}]s)\n",
                sgs.bones.len(),
                sgs.meshes.len(),
                skinned,
                static_m,
                sgs.materials.len(),
                verts,
                tris,
                sgs.start_time,
                sgs.end_time
            ))
        }
        "sga" => {
            let sga = SgaAnimation::parse(bytes)?;
            Ok(format!(
                "{label}: SGA ({} tracks, time=[{:.2}..{:.2}]s, duration={:.2}s)\n",
                sga.tracks.len(),
                sga.start_time,
                sga.end_time,
                sga.duration()
            ))
        }
        "dds" => {
            let dds = DdsImage::parse(bytes)?;
            Ok(format!(
                "{label}: DDS ({}x{}, {:?}, {} mips)\n",
                dds.width,
                dds.height,
                dds.format,
                dds.mips.len()
            ))
        }
        "bank" => {
            let bank = FmodBank::parse(bytes)?;
            let samples: usize = bank.fsb5_sections.iter().map(|s| s.samples.len()).sum();
            if base_lower.ends_with(".strings.bank") {
                let strings = parse_strings_bank_stdt(bytes)?;
                Ok(format!(
                    "{label}: FMOD Strings Bank (v{}, {} STDT paths)\n",
                    bank.format_version,
                    strings.len()
                ))
            } else {
                let events_summary = match FmodStudioProject::parse(bytes, None) {
                    Ok(proj) => format!(
                        ", {} events, {} params, {} bus fx",
                        proj.events.len(),
                        proj.parameters.len(),
                        proj.bus_effects.len()
                    ),
                    Err(_) => String::new(),
                };
                Ok(format!(
                    "{label}: FMOD Bank (v{}, {} FSB5 sections, {} samples{events_summary})\n",
                    bank.format_version,
                    bank.fsb5_sections.len(),
                    samples
                ))
            }
        }
        "dat" => {
            if bytes.starts_with(b"CHELALIC") {
                let dat = DatArchive::parse(bytes)?;
                let mut out = format!(
                    "{label}: CHELALIC DAT ({} entries, data_start=0x{:x})\n",
                    dat.entries.len(),
                    dat.data_start
                );
                for e in dat.entries.iter().take(10) {
                    out.push_str(&format!("  {} ({} B)\n", e.full_path, e.size));
                }
                Ok(out)
            } else if base_lower == "trackinfo.dat" {
                let ti = TrackInfoDat::parse(bytes)?;
                Ok(format!(
                    "{label}: TrackInfoDat (version='{}', flag={}, checksum=0x{:08x})\n",
                    ti.version_string, ti.flag, ti.checksum
                ))
            } else if base_lower == "texturefilenamemap.dat" {
                let tmap = TextureFilenameMap::parse_dat_bytes(bytes);
                Ok(format!(
                    "{label}: TextureFilenameMap DAT ({} mappings)\n",
                    tmap.len()
                ))
            } else if let Ok(ti) = TrackInfoDat::parse(bytes) {
                Ok(format!(
                    "{label}: TrackInfoDat (version='{}', flag={}, checksum=0x{:08x})\n",
                    ti.version_string, ti.flag, ti.checksum
                ))
            } else {
                let tmap = TextureFilenameMap::parse_dat_bytes(bytes);
                if !tmap.is_empty() {
                    Ok(format!(
                        "{label}: TextureFilenameMap DAT ({} mappings)\n",
                        tmap.len()
                    ))
                } else {
                    Err(format!("unrecognized .dat payload for {label}").into())
                }
            }
        }
        "rpl" => {
            let rpl = RplReplayFile::parse(bytes)?;
            let damage_summary = match &rpl.damage_snapshot {
                Some(snap) if snap.is_pristine() => format!(
                    "HGMD(pristine, diff={}, scale={:.2}, tyre={})",
                    snap.damage_difficulty, snap.damage_scale, snap.active_tyre_compound
                ),
                Some(snap) => format!(
                    "HGMD(damaged, engine_alive={}, oil={:.2}, rad={:.2}, turbo={:.2}, clutch={:.2}, max_deform={:.2}, detached_panels={}, diff={})",
                    snap.engine.engine_alive != 0,
                    snap.engine.oil_level,
                    snap.engine.radiator_damage,
                    snap.engine
                        .turbo_boost_damage
                        .max(snap.engine.turbo_oil_damage),
                    snap.drivetrain.clutch_health,
                    snap.max_zone_deform(),
                    snap.detached_panel_count(),
                    snap.damage_difficulty
                ),
                None if rpl.has_damage_block => "HGMD(legacy-stub)".to_string(),
                None => "none".to_string(),
            };
            let mr_summary = match &rpl.mr_replay_trailer {
                Some(mr) => format!(
                    "v{}/items={}/{:.2}s",
                    mr.version, mr.item_count, mr.time_s
                ),
                None => "none".to_string(),
            };
            Ok(format!(
                "{label}: RPL (v{}, name='{}', stage_id={}, car_slot={}, input_hz={}, {} RLE packets, {} total ticks, damage={}, splits=[{:.2},{:.2},{:.2}], mr_trailer={}, embedded_setup={})\n",
                rpl.version,
                rpl.name,
                rpl.stage_id,
                rpl.car_slot,
                rpl.input_hz(),
                rpl.packets.len(),
                rpl.total_frames,
                damage_summary,
                rpl.replay_info[0],
                rpl.replay_info[1],
                rpl.replay_info[2],
                mr_summary,
                rpl.embedded_setup_lsp.is_some()
            ))
        }
        "gho" | "ghc" => {
            let gho = GhoGhostFile::parse(bytes)?;
            Ok(format!(
                "{label}: {} (v{}, stage_id={}, car_slot={}, {} pose samples)\n",
                if gho.is_ghc { "GHC" } else { "GHO" },
                gho.version,
                gho.stage_id,
                gho.car_slot,
                gho.samples.len()
            ))
        }
        "rbrrpl" => {
            let rec = ReplayRecording::parse(bytes)?;
            Ok(format!(
                "{label}: RBRRPL01 (stage='{}', car='{}', pack='{}', {} frames, {:.2}s @ {:.1}Hz)\n",
                rec.header.stage_spec,
                rec.header.car_path,
                rec.header.physics_pack,
                rec.frames.len(),
                rec.header.stage_time_s,
                rec.header.sample_hz
            ))
        }
        "arp" => {
            let arp = ArpFile::parse(bytes)?;
            Ok(format!(
                "{label}: ARP (v{}, {} entities, {} blocks, {} body frames, {:.2}s, {:.2}m, {} events, trailing={})\n",
                arp.version,
                arp.entities.len(),
                arp.total_blocks(),
                arp.body_frames().len(),
                arp.duration_s(),
                arp.path_length_m(),
                arp.events.len(),
                arp.trailing_bytes
            ))
        }
        "x" => {
            let mesh = XMesh::parse(bytes)?;
            Ok(format!(
                "{label}: DirectX .x ({} verts, {} tris, {} normals, {} mats, uv0={}, uv1={}, uv2={}, uv3={}, blend_weights={})\n",
                mesh.positions.len(),
                mesh.triangles.len(),
                mesh.normals.len(),
                mesh.materials.len(),
                mesh.uv0.len(),
                mesh.uv1.len(),
                mesh.uv2.len(),
                mesh.uv3.len(),
                mesh.blend_weights.len()
            ))
        }
        "xform" => {
            let mats = parse_xforms(bytes)?;
            Ok(format!("{label}: XFORM ({} instance matrices)\n", mats.len()))
        }
        "eng" => {
            let eng = EngSound::parse(bytes)?;
            Ok(format!(
                "{label}: ENGI sound bank (v{}, {} parts)\n",
                eng.version,
                eng.parts.len()
            ))
        }
        "rbr" => {
            let parsed = rbr_formats::profile::BinaryRbrProfile::parse(bytes)?;
            let entry_name = parsed
                .active_entry()
                .map_or("<empty>", |e| e.name.as_str());
            let unlocked = parsed.active_entry().map_or(0, |e| {
                e.unlocked_mask.iter().filter(|&&b| b != 0).count()
            });
            let medals = parsed.active_entry().map_or(0, |e| {
                e.school_medals.iter().filter(|&&m| m > 0).count()
            });
            let mull = DriverProfile::from_rbr_bytes(bytes)
                .is_some_and(|p| p.mulligatawny_unlocked);
            Ok(format!(
                "{label}: RBR profile save v{} '{}' ({} bytes, {} slot(s), unlocked={}/100, medals={}/17, season={}, mulligatawny={})\n",
                parsed.version,
                entry_name,
                bytes.len(),
                parsed.entries.len(),
                unlocked,
                medals,
                parsed.has_season,
                mull
            ))
        }
        "pro" => {
            let prof = DriverProfile::parse_pro_bytes(bytes)
                .ok_or_else(|| format!("failed to parse .pro profile {label}"))?;
            Ok(format!(
                "{label}: PRO profile '{}' (mulligatawny={}, voice='{}', style='{}', lead={:.1}s, pts={}, stages={})\n",
                prof.name,
                prof.mulligatawny_unlocked,
                prof.voice_pack,
                prof.pacenote_style,
                prof.pacenote_lead_s,
                prof.season_points,
                prof.stages_completed
            ))
        }
        "" => Err(format!("unsupported file (no extension) for {label}").into()),
        other => Err(format!("unsupported extension '.{other}' for {label}").into()),
    }
}

fn inspect_btb_dir(dir: &Path) -> Result<String, Box<dyn std::error::Error>> {
    let stage = BtbStage::load_metadata(dir)?;
    Ok(format!(
        "{}: BTB Stage '{}' ({} driveline pts, {} materials, {} mat_maps, {} objects, {} callout notes)\n",
        dir.display(),
        stage.info.name,
        stage.driveline.len(),
        stage.materials.len(),
        stage.mat_maps.len(),
        stage.objects.len(),
        stage.callout_notes.len()
    ))
}

fn inspect_game_root(root: &Path) -> Result<String, Box<dyn std::error::Error>> {
    let vfs = RbrVfs::open_game_root(root)?;
    let catalog = GameCatalog::scan(root);
    let btb_stages = catalog
        .stages
        .iter()
        .filter(|s| matches!(s.kind, StageFormatKind::BtbRx))
        .count();
    let classic_stages = catalog.stages.len() - btb_stages;
    let mut out = format!(
        "VFS mounted {}: {} loose files, {} mounted top-level .rbz ({} inner entries)\n",
        root.display(),
        vfs.loose_count(),
        vfs.mounted_archives().len(),
        vfs.rbz_entry_count()
    );
    out.push_str(&format!(
        "  GameCatalog: {} stages ({} classic, {} BTB), {} cars\n",
        catalog.stages.len(),
        classic_stages,
        btb_stages,
        catalog.cars.len()
    ));
    if let Ok(cars_bytes) = vfs.read("Cars/Cars.ini") {
        let slots = parse_cars_ini(&IniDoc::parse_bytes(&cars_bytes));
        out.push_str(&format!("  Cars.ini: {} car slots\n", slots.len()));
    }
    if let Ok(phys_bytes) = vfs.read("Physics/physics.lsp") {
        let doc = LspDocument::parse_bytes(&phys_bytes)?;
        out.push_str(&format!(
            "  Physics/physics.lsp: {} bytes, {} nodes, {} DefManager entries\n",
            phys_bytes.len(),
            doc.node_count(),
            doc.def_entries().len()
        ));
    }
    Ok(out)
}

fn collect_files_recursive(dir: &Path, out: &mut Vec<PathBuf>) {
    let mut ancestors = Vec::new();
    let mut dirs_visited = 0usize;
    collect_files_recursive_depth(dir, 0, &mut ancestors, &mut dirs_visited, out);
}

fn collect_files_recursive_depth(
    dir: &Path,
    depth: usize,
    ancestors: &mut Vec<PathBuf>,
    dirs_visited: &mut usize,
    out: &mut Vec<PathBuf>,
) {
    const MAX_DEPTH: usize = 32;
    const MAX_DIRS: usize = 16_384;
    if depth > MAX_DEPTH || *dirs_visited >= MAX_DIRS {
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
    let Ok(entries) = fs::read_dir(dir) else {
        ancestors.pop();
        return;
    };
    let mut items: Vec<(PathBuf, bool)> = entries
        .flatten()
        .filter_map(|e| {
            let p = e.path();
            let meta = fs::metadata(&p).ok()?;
            if meta.is_dir() {
                Some((p, true))
            } else if meta.is_file() {
                Some((p, false))
            } else {
                None
            }
        })
        .collect();
    items.sort_by(|a, b| a.0.cmp(&b.0));
    for (p, is_dir) in items {
        if is_dir {
            collect_files_recursive_depth(&p, depth + 1, ancestors, dirs_visited, out);
        } else {
            out.push(p);
        }
    }
    ancestors.pop();
}

fn sweep_game_root(root: &Path) -> Result<String, Box<dyn std::error::Error>> {
    if !root.is_dir() {
        return Err(format!("--sweep target is not a directory: {}", root.display()).into());
    }
    let mut out = inspect_game_root(root)?;
    let mut counts: BTreeMap<&'static str, (usize, usize)> = BTreeMap::new();
    let mut failures: Vec<String> = Vec::new();

    let mut record = |cat: &'static str, label: String, res: Result<String, Box<dyn std::error::Error>>| {
        let entry = counts.entry(cat).or_insert((0, 0));
        entry.1 += 1;
        match res {
            Ok(_) => entry.0 += 1,
            Err(e) => failures.push(format!("[{cat}] {label}: {e}")),
        }
    };

    // 1. Sweep loose structured binary assets across core subdirectories.
    let subdirs = [
        ("Maps", &["lbs", "lb2", "col", "dls", "fnc", "mat", "trk", "dat"][..]),
        ("Cars", &["sgc"][..]),
        ("SGS", &["sgs"][..]),
        ("SGA", &["sga"][..]),
        ("AudioFMOD", &["bank"][..]),
        ("Physics", &["lsp"][..]),
        ("SavedGames", &["rbr", "pro"][..]),
        ("sescenes", &["arp"][..]),
    ];
    for (sub, exts) in subdirs {
        let Some(sub_dir) = rbr_formats::vfs::resolve_path_ci(root, sub) else {
            continue;
        };
        let mut files = Vec::new();
        collect_files_recursive(&sub_dir, &mut files);
        for f in files {
            let ext = f
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            if !exts.contains(&ext.as_str()) {
                continue;
            }
            let cat: &'static str = match ext.as_str() {
                "lbs" | "lb2" => "lbs",
                "col" => "col",
                "dls" => "dls",
                "fnc" => "fnc",
                "mat" => "mat",
                "trk" => "trk",
                "dat" => "dat",
                "sgc" => "sgc",
                "sgs" => "sgs",
                "sga" => "sga",
                "bank" => "bank",
                "lsp" => "lsp",
                "rbr" => "rbr",
                "pro" => "pro",
                "arp" => "arp",
                _ => "other",
            };
            record(cat, f.display().to_string(), inspect_file(&f));
        }
    }

    // 2. Top-level DATs (`audio.dat`, `trackinfo.dat`, `season.dat`).
    for top_dat in ["audio.dat", "trackinfo.dat", "season.dat"] {
        if let Some(p) = rbr_formats::vfs::resolve_path_ci(root, top_dat)
            && p.is_file()
        {
            record("dat", p.display().to_string(), inspect_file(&p));
        }
    }

    // 3. BTB stage directories under `RX_CONTENT/Tracks/`.
    let mut seen_btb = std::collections::HashSet::new();
    for tracks_dir in rbr_formats::vfs::find_all_paths_ci(root, "RX_CONTENT/Tracks") {
        if let Ok(entries) = fs::read_dir(tracks_dir) {
            let mut dirs: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
            dirs.sort();
            for d in dirs {
                if is_btb_stage_dir(&d) {
                    let canon = fs::canonicalize(&d).unwrap_or_else(|_| d.clone());
                    if seen_btb.insert(canon) {
                        record("btb", d.display().to_string(), inspect_btb_dir(&d));
                    }
                }
            }
        }
    }

    // 4. Embedded `.rpl`/`.gho`/`.arp` inside `ghosts.rbz`.
    if let Some(ghosts_rbz) =
        rbr_formats::vfs::resolve_path_ci(root, "ghosts.rbz").filter(|p| p.is_file())
        && let Ok(entries) = list_rbz_entries(&ghosts_rbz)
    {
        for member in entries {
            let lower = member.to_ascii_lowercase();
            let cat = if lower.ends_with(".rpl") {
                "rpl"
            } else if lower.ends_with(".gho") || lower.ends_with(".ghc") {
                "gho"
            } else if lower.ends_with(".arp") {
                "arp"
            } else {
                continue;
            };
            let label = format!("{}::{member}", ghosts_rbz.display());
            let res = read_rbz_entry(&ghosts_rbz, &member)
                .map_err(|e| -> Box<dyn std::error::Error> { Box::new(e) })
                .and_then(|bytes| inspect_bytes(&label, &member, &bytes));
            record(cat, label, res);
        }
    }

    let mut total_ok = 0usize;
    let mut total_all = 0usize;
    out.push_str("Corpus sweep summary:\n");
    for (cat, (ok, total)) in &counts {
        total_ok += *ok;
        total_all += *total;
        out.push_str(&format!("  {cat:<6}: {ok}/{total} ok\n"));
    }
    out.push_str(&format!("  TOTAL : {total_ok}/{total_all} ok\n"));

    if !failures.is_empty() {
        let preview = failures.iter().take(10).cloned().collect::<Vec<_>>().join("\n  ");
        return Err(format!(
            "sweep had {} failure(s) out of {total_all}:\n  {preview}",
            failures.len()
        )
        .into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_arg_parser_handles_help_sweep_and_rejects_bad_flags() {
        assert_eq!(parse_cli_args(["--help"]), Ok(CliAction::Help));
        assert_eq!(parse_cli_args(["-h"]), Ok(CliAction::Help));
        assert_eq!(
            parse_cli_args(["--sweep", "out/rbr_game"]),
            Ok(CliAction::Sweep(PathBuf::from("out/rbr_game")))
        );
        assert_eq!(
            parse_cli_args(["foo/bar.lbs"]),
            Ok(CliAction::Inspect("foo/bar.lbs".to_string()))
        );
        assert!(parse_cli_args::<[&str; 0], &str>([]).is_err());
        assert!(parse_cli_args(["--sweep"]).is_err());
        assert!(parse_cli_args(["--sweep", "a", "b"]).is_err());
        assert!(parse_cli_args(["--unknown"]).is_err());
        assert!(parse_cli_args(["a.lbs", "--extra"]).is_err());
    }

    #[test]
    fn inspect_bytes_covers_synthetic_formats_and_4uv_xmesh() {
        // 1. INI + LSP + RBR + extensionless rejection
        let ini_out = inspect_bytes("test.ini", "test.ini", b"[SEC]\nKey=1\n").unwrap();
        assert!(ini_out.contains("INI (1 sections)"));
        let lsp_out = inspect_bytes("test.lsp", "test.lsp", b"((\"Root\" (\"Val\" 1)))").unwrap();
        assert!(lsp_out.contains("LSP"));
        assert!(
            inspect_bytes("pfMULLIGATAWNY.rbr", "pfMULLIGATAWNY.rbr", &[0u8; 64]).is_err(),
            "truncated .rbr must fail real binary parsing (RF-11)"
        );
        let mut rbr_plain = vec![0u8; rbr_formats::profile::BINARY_RBR_PROFILE_SIZE];
        rbr_plain[4..8].copy_from_slice(&rbr_formats::profile::BINARY_RBR_PROFILE_VERSION.to_le_bytes());
        rbr_plain[420..424].copy_from_slice(b"FORP");
        rbr_plain[424..428].copy_from_slice(&1u32.to_le_bytes());
        rbr_plain[432..444].copy_from_slice(b"MULLIGATAWNY");
        rbr_plain[1340..1344].copy_from_slice(&100u32.to_le_bytes());
        rbr_plain[1344..1444].fill(1);
        rbr_plain[1444..1448].copy_from_slice(b"FORP");
        let crc = rbr_formats::profile::rbr_save_checksum(&rbr_plain[4..]);
        rbr_plain[0..4].copy_from_slice(&crc.to_le_bytes());
        rbr_formats::profile::encrypt_rbr_save_bytes(&mut rbr_plain);
        let rbr_out = inspect_bytes("pfMULLIGATAWNY.rbr", "pfMULLIGATAWNY.rbr", &rbr_plain).unwrap();
        assert!(rbr_out.contains("mulligatawny=true") && rbr_out.contains("unlocked=100/100"));
        let err_no_ext = inspect_bytes("README", "README", b"hello").unwrap_err().to_string();
        assert!(err_no_ext.contains("no extension") && !err_no_ext.contains("'.'"));

        // 2. DirectX binary .x with 4 UV channels (`FAST-S6-1`) + .xform
        let mut x = b"xof 0303bin 0032".to_vec();
        let push_name = |b: &mut Vec<u8>, s: &str| {
            b.extend(1u16.to_le_bytes());
            b.extend((s.len() as u32).to_le_bytes());
            b.extend_from_slice(s.as_bytes());
        };
        let push_ints = |b: &mut Vec<u8>, vals: &[u32]| {
            b.extend(6u16.to_le_bytes());
            b.extend((vals.len() as u32).to_le_bytes());
            for &v in vals {
                b.extend(v.to_le_bytes());
            }
        };
        let push_floats = |b: &mut Vec<u8>, vals: &[f32]| {
            b.extend(7u16.to_le_bytes());
            b.extend((vals.len() as u32).to_le_bytes());
            for &v in vals {
                b.extend(v.to_le_bytes());
            }
        };
        push_name(&mut x, "Mesh");
        x.extend(10u16.to_le_bytes());
        push_ints(&mut x, &[3]);
        push_floats(&mut x, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        push_ints(&mut x, &[1, 3, 0, 1, 2]);
        push_name(&mut x, "MeshTextureCoords");
        x.extend(10u16.to_le_bytes());
        push_ints(&mut x, &[3]);
        push_floats(&mut x, &[0.0, 0.0, 1.0, 0.0, 0.0, 1.0]);
        x.extend(11u16.to_le_bytes());
        push_name(&mut x, "FVFData");
        x.extend(10u16.to_le_bytes());
        let mut fvf = vec![0x302u32, 18];
        fvf.extend([0.5f32; 18].into_iter().map(f32::to_bits));
        push_ints(&mut x, &fvf);
        x.extend(11u16.to_le_bytes());
        x.extend(11u16.to_le_bytes());
        let x_out = inspect_bytes("road.x", "road.x", &x).unwrap();
        assert!(x_out.contains("uv0=3, uv1=3, uv2=3, uv3=3"), "got: {x_out}");

        let xf_bytes: Vec<u8> = [0.0f32; 16].into_iter().flat_map(f32::to_le_bytes).collect();
        let xf_out = inspect_bytes("road.xform", "road.xform", &xf_bytes).unwrap();
        assert!(xf_out.contains("XFORM (1 instance matrices)"));

        // 3. Synthetic DDS (1x1 RGBA8), TrackInfoDat, TextureFilenameMap.dat, LOCF, RBRRPL01, RPL
        let mut dds = vec![0u8; 128 + 4];
        dds[0..4].copy_from_slice(b"DDS ");
        dds[4..8].copy_from_slice(&124u32.to_le_bytes());
        dds[12..16].copy_from_slice(&1u32.to_le_bytes()); // h
        dds[16..20].copy_from_slice(&1u32.to_le_bytes()); // w
        dds[76..80].copy_from_slice(&32u32.to_le_bytes()); // pf size
        dds[80..84].copy_from_slice(&0x41u32.to_le_bytes()); // DDPF_RGB | DDPF_ALPHAPIXELS
        dds[88..92].copy_from_slice(&32u32.to_le_bytes()); // bpp
        dds[92..96].copy_from_slice(&0x0000_00ffu32.to_le_bytes());
        dds[96..100].copy_from_slice(&0x0000_ff00u32.to_le_bytes());
        dds[100..104].copy_from_slice(&0x00ff_0000u32.to_le_bytes());
        dds[104..108].copy_from_slice(&0xff00_0000u32.to_le_bytes());
        let dds_out = inspect_bytes("tex.dds", "tex.dds", &dds).unwrap();
        assert!(dds_out.contains("DDS (1x1"));

        let mut tmap = Vec::new();
        tmap.extend(1u32.to_le_bytes());
        tmap.extend(b"a.dds\0b.dds\0");
        let tmap_out = inspect_bytes("TextureFilenameMap.dat", "TextureFilenameMap.dat", &tmap).unwrap();
        assert!(tmap_out.contains("1 mappings"));

        let payload = b"\x011.02";
        let mut ti = Vec::new();
        ti.extend(rbr_formats::replay::rbr_crc32(payload).to_le_bytes());
        ti.extend((payload.len() as u32).to_le_bytes());
        ti.extend(payload);
        let ti_out = inspect_bytes("trackinfo.dat", "trackinfo.dat", &ti).unwrap();
        assert!(ti_out.contains("TrackInfoDat") && ti_out.contains("1.02"));

        let mut locf = Vec::new();
        locf.extend(0x4c4f_4346u32.to_le_bytes()); // "FCOL" / LOCF_MAGIC
        locf.extend(1u32.to_le_bytes()); // count
        locf.extend(16u32.to_le_bytes()); // key_off
        locf.extend(20u32.to_le_bytes()); // val_off
        locf.extend(b"KEY\0");
        for ch in "VAL\0".encode_utf16() {
            locf.extend(ch.to_le_bytes());
        }
        let loc_out = inspect_bytes("bstrings.eng", "bstrings.eng", &locf).unwrap();
        assert!(loc_out.contains("LOCF locale table (1 strings)"));

        let rec = ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "XSARA".to_string(),
                stage_time_s: 1.5,
                penalties_s: 0.0,
                sample_hz: 30.0,
                stage_condition: None,
                stage_wear: None,
            },
            frames: Vec::new(),
        };
        let rbrrpl_out = inspect_bytes("test.rbrrpl", "test.rbrrpl", &rec.encode()).unwrap();
        assert!(rbrrpl_out.contains("RBRRPL01"));

        let mut rpl_rec = rbr_formats::replay::RplInputRecorder::new();
        rpl_rec.push_frame(rbr_formats::replay::RplControlFrame::default(), [0.0; 3]);
        let mut rpl_doc = rpl_rec.finish("Test", 41, 0, 0, 0, 300, None);
        let rpl_bytes = rpl_doc.encode_v8();
        let rpl_out = inspect_bytes("test.rpl", "test.rpl", &rpl_bytes).unwrap();
        assert!(rpl_out.contains("RPL (v8") && rpl_out.contains("HGMD(pristine"));

        let mut damaged_snap = rbr_formats::replay::RplDamageSnapshot::default();
        damaged_snap.zones[4][1] = 0.55;
        damaged_snap.mounted_panels[0] = 2;
        damaged_snap.engine.radiator_damage = 0.40;
        rpl_doc.damage_snapshot = Some(damaged_snap);
        rpl_doc.replay_info[0] = 21.5;
        rpl_doc.replay_info[2] = 63.25;
        let damaged_out = inspect_bytes("damaged.rpl", "damaged.rpl", &rpl_doc.encode_v8()).unwrap();
        assert!(
            damaged_out.contains("HGMD(damaged")
                && damaged_out.contains("detached_panels=1")
                && damaged_out.contains("splits=[21.50,0.00,63.25]"),
            "unexpected rpl inspect output: {damaged_out}"
        );
    }

    #[test]
    fn inspect_arp_handles_loose_and_ghosts_rbz_members() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let fe = root.join("sescenes/frontend.arp");
        let fe_out = inspect_spec(fe.to_str().unwrap()).expect("inspect frontend.arp");
        assert!(
            fe_out.contains("ARP (v3, 1 entities, 4 blocks, 13 body frames")
                && fe_out.contains("trailing=0"),
            "unexpected frontend.arp output: {fe_out}"
        );

        let rse1 = format!("{}::Ghosts/rse1.arp", root.join("ghosts.rbz").display());
        let rse1_out = inspect_spec(&rse1).expect("inspect Ghosts/rse1.arp");
        assert!(
            rse1_out.contains("ARP (v3, 1 entities, 14 blocks, 818 body frames")
                && rse1_out.contains("trailing=0"),
            "unexpected rse1.arp output: {rse1_out}"
        );
    }

    #[test]
    fn outer_r7_a1_6_inspect_bytes_pro_and_sweep_lb2() {
        // A1-O7-6: `inspect_bytes` supports `.pro` (e.g. archive::member.pro), and `sweep_game_root`
        // includes `.lb2` under `Maps/`.
        let pro_bytes = b"[PROFILE]\nName = TEST_PRO\nVoicePack = default\nPacenoteStyle = numeric\nPacenoteLeadSec = 2.0\nSeasonPoints = 10\nStagesCompleted = 3\n";
        let out = inspect_bytes("archive.rbz::test.pro", "test.pro", pro_bytes)
            .expect("A1-O7-6: inspect_bytes must parse .pro");
        assert!(
            out.contains("PRO profile 'TEST_PRO'") && out.contains("pts=10") && out.contains("stages=3"),
            "unexpected .pro output: {out}"
        );
        let tmp = std::env::temp_dir().join(format!("rbr_inspect_lb2_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("Maps")).unwrap();
        std::fs::write(tmp.join("Maps/bad.lb2"), b"NOT_LBS").unwrap();
        let sweep_err = sweep_game_root(&tmp)
            .expect_err("A1-O7-6: sweep_game_root must pick up invalid Maps/bad.lb2 and report failure")
            .to_string();
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(
            sweep_err.contains("bad.lb2") && sweep_err.contains("[lbs]"),
            "A1-O7-6: sweep_game_root must report Maps/*.lb2 under [lbs], got:\n{sweep_err}"
        );
    }
}
