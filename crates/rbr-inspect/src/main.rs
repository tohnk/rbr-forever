//! CLI inspector for RSF Richard Burns Rally game directories and individual asset files.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use rbr_formats::col::ColFile;
use rbr_formats::dls::DlsFile;
use rbr_formats::fnc::FncFile;
use rbr_formats::ini::{IniDoc, parse_cars_ini, parse_stage_texture_info, parse_tracks_ini};
use rbr_formats::lbs::LbsFile;
use rbr_formats::lsp::LspDocument;
use rbr_formats::mat::MatFile;
use rbr_formats::sgc::SgcFile;
use rbr_formats::trk::TrkFile;
use rbr_formats::vfs::{RbrVfs, list_rbz_entries};

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("Usage: rbr-inspect [--sweep] <file-or-game-root>");
        return ExitCode::from(2);
    }

    let (sweep, target) = if args[0] == "--sweep" && args.len() >= 2 {
        (true, PathBuf::from(&args[1]))
    } else {
        (false, PathBuf::from(&args[0]))
    };

    let result = if sweep || target.is_dir() {
        inspect_game_root(&target)
    } else {
        inspect_file(&target)
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn inspect_file(path: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "rbz" => {
            let entries = list_rbz_entries(path)?;
            println!("{}: RBZ ZIP ({} entries)", path.display(), entries.len());
            for e in entries.iter().take(15) {
                println!("  {e}");
            }
        }
        "ini" => {
            let bytes = fs::read(path)?;
            let doc = IniDoc::parse_bytes(&bytes);
            println!("{}: INI ({} sections)", path.display(), doc.section_count());
            let cars = parse_cars_ini(&doc);
            if !cars.is_empty() {
                println!("  Cars.ini slots: {}", cars.len());
            }
            let tracks = parse_tracks_ini(&doc);
            if !tracks.is_empty() {
                println!("  Tracks.ini maps: {}", tracks.len());
            }
            let tinfo = parse_stage_texture_info(&doc);
            if !tinfo.textures.is_empty() {
                println!(
                    "  TextureInfo: {} textures, {} shadow maps",
                    tinfo.textures.len(),
                    tinfo.shadow_textures.len()
                );
            }
        }
        "lsp" => {
            let bytes = fs::read(path)?;
            let doc = LspDocument::parse_bytes(&bytes)?;
            let defs = doc.def_entries();
            println!(
                "{}: LSP ({} nodes, {} DefManager entries)",
                path.display(),
                doc.node_count(),
                defs.len()
            );
        }
        "mat" => {
            let bytes = fs::read(path)?;
            let mat = MatFile::parse(&bytes)?;
            let total_tiles: usize = mat.sets.iter().map(|s| s.maps.len()).sum();
            println!(
                "{}: MAT ({} sets, {} tiles)",
                path.display(),
                mat.sets.len(),
                total_tiles
            );
            for s in &mat.sets {
                println!("  [{}] {} tiles", s.name, s.maps.len());
            }
        }
        "trk" => {
            let bytes = fs::read(path)?;
            let trk = TrkFile::parse(&bytes)?;
            let total_insts: usize = trk.shape_meshes.iter().map(|m| m.instances.len()).sum();
            println!(
                "{}: TRK ({} chunks, {} driveline pts len={:.1}m, {} shape meshes, {} instances)",
                path.display(),
                trk.chunks.len(),
                trk.driveline.len(),
                trk.total_length(),
                trk.shape_meshes.len(),
                total_insts
            );
        }
        "col" => {
            let bytes = fs::read(path)?;
            let col = ColFile::parse(&bytes)?;
            println!(
                "{}: COL (root v{} kind={}, {} subchunks, {} verts, {} BVH nodes, {} tris, brake_wall={}, {} perm + {} wet water)",
                path.display(),
                col.root.version,
                col.root.kind,
                col.subchunks.len(),
                col.total_vertices(),
                col.total_bvh_nodes(),
                col.total_triangles(),
                col.root.has_brake_wall,
                col.root.water_volumes.len(),
                col.root.wet_water_volumes.len()
            );
        }
        "dls" => {
            let bytes = fs::read(path)?;
            let dls = DlsFile::parse(&bytes)?;
            let pn_cnt = dls.driveline_set().map_or(0, |s| s.pacenotes.len());
            println!(
                "{}: DLS (v{}.{}, {} sets, {} driveline pacenotes, {} respawn spheres, {} emitters, {} strings)",
                path.display(),
                dls.major_version,
                dls.minor_version,
                dls.animation_sets.len(),
                pn_cnt,
                dls.respawn_spheres.len(),
                dls.particle_emitters.len(),
                dls.strings.len()
            );
        }
        "fnc" => {
            let bytes = fs::read(path)?;
            let fnc = FncFile::parse(&bytes)?;
            println!(
                "{}: FNC (v{}, {} fences, {} posts, {} textures)",
                path.display(),
                fnc.version,
                fnc.fences.len(),
                fnc.total_posts(),
                fnc.texture_names.len()
            );
        }
        "lbs" | "lb2" => {
            let bytes = fs::read(path)?;
            let lbs = LbsFile::parse(&bytes)?;
            println!(
                "{}: LBS ({} chunks, {} textures, {} driveline pts, {:.2} MiB geometry, exporter={:?})",
                path.display(),
                lbs.chunks.len(),
                lbs.textures.len(),
                lbs.driveline.len(),
                lbs.geometry_bytes() as f64 / (1024.0 * 1024.0),
                lbs.exporter_info
            );
        }
        "sgc" | "sgs" => {
            let bytes = fs::read(path)?;
            let sgc = SgcFile::parse(&bytes)?;
            println!(
                "{}: SGC ({} chunks, {} materials, {} meshes, {} transform nodes)",
                path.display(),
                sgc.chunks.len(),
                sgc.materials.len(),
                sgc.meshes.len(),
                sgc.transform_nodes.len()
            );
        }
        other => {
            return Err(format!("unsupported extension '.{other}' for {}", path.display()).into());
        }
    }
    Ok(())
}

fn inspect_game_root(root: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let vfs = RbrVfs::open_game_root(root)?;
    println!(
        "VFS mounted {}: {} loose files, {} mounted top-level .rbz ({} inner entries)",
        root.display(),
        vfs.loose_count(),
        vfs.mounted_archives().len(),
        vfs.rbz_entry_count()
    );

    if let Ok(cars_bytes) = vfs.read("Cars/Cars.ini") {
        let slots = parse_cars_ini(&IniDoc::parse_bytes(&cars_bytes));
        println!("  Cars.ini: {} car slots", slots.len());
    }
    if let Ok(phys_bytes) = vfs.read("Physics/physics.lsp") {
        let doc = LspDocument::parse_bytes(&phys_bytes)?;
        println!(
            "  Physics/physics.lsp: {} bytes, {} nodes, {} DefManager entries",
            phys_bytes.len(),
            doc.node_count(),
            doc.def_entries().len()
        );
    }
    Ok(())
}
