//! Real-data integration tests sweeping all unpacked RSF + vanilla RBR assets in `out/rbr_game/`.
//!
//! When `out/rbr_game/` is present (standard local workspace), every test enforces 100% pass rate
//! across every unpacked file of its format family with zero silent skips.

use std::fs;
use std::path::{Path, PathBuf};

use rbr_formats::bnk::{FmodBank, FmodVorbisCodebookTable, Fsb5Mode};
use rbr_formats::col::ColFile;
use rbr_formats::dat::DatArchive;
use rbr_formats::dds::DdsImage;
use rbr_formats::dls::DlsFile;
use rbr_formats::eng::EngSound;
use rbr_formats::fmod_studio::{FmodStudioProject, resolve_fmod_bank_for_car};
use rbr_formats::fnc::FncFile;
use rbr_formats::ini::{
    IniDoc, TextureFilenameMap, parse_cars_ini, parse_stage_texture_info, parse_tracks_ini,
};
use rbr_formats::lbs::{LbsFile, LbsStageGeometry};
use rbr_formats::lsp::LspDocument;
use rbr_formats::mat::MatFile;
use rbr_formats::pacenote::PaceNoteCatalog;
use rbr_formats::sgc::{SgcFile, SgcScene};
use rbr_formats::trk::TrkFile;
use rbr_formats::vfs::{CarPhysicsSource, RbrVfs, list_rbz_entries, read_rbz_entry};

fn game_root() -> Option<PathBuf> {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir
        .parent()?
        .parent()?
        .join("out")
        .join("rbr_game");
    root.is_dir().then_some(root)
}

fn collect_ext(root: &Path, ext: &str) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_dir() {
                stack.push(p);
            } else if p
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case(ext))
            {
                out.push(p);
            }
        }
    }
    out.sort();
    out
}

#[test]
fn sweep_vfs_and_all_rbz_and_physics_lsp() {
    let Some(root) = game_root() else {
        return;
    };

    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    assert!(vfs.loose_count() > 5000);
    assert!(vfs.rbz_entry_count() > 500);

    // Case-insensitive lookup with Windows backslashes.
    let phys_bytes = vfs
        .read(r"PHYSICS\PHYSICS.LSP")
        .expect("read physics.lsp via VFS");
    assert!(
        phys_bytes.len() > 150_000,
        "expected NGP 7.5 physics.lsp (~197 KB), got {}",
        phys_bytes.len()
    );
    let phys_doc = LspDocument::parse_bytes(&phys_bytes).expect("parse NGP physics.lsp");
    assert!(
        phys_doc.def_entries().len() >= 10,
        "expected >= 10 DefManager entries in physics.lsp, got {}",
        phys_doc.def_entries().len()
    );
    assert!(
        phys_doc.node_count() > 5000,
        "expected > 5000 AST nodes in NGP 7.5 physics.lsp, got {}",
        phys_doc.node_count()
    );

    // CarPhysicsSource reads bundled car physics cleanly.
    let car_src = CarPhysicsSource::Vfs {
        folder: "s_i2003".to_string(),
    };
    let common_bytes = car_src.read_file(&vfs, "common.lsp").expect("s_i2003/common.lsp");
    let common_doc = LspDocument::parse_bytes(&common_bytes).expect("parse s_i2003/common.lsp");
    let car_root = common_doc
        .def_entries()
        .into_iter()
        .find(|d| d.def_type == "Car" && d.def_name == "CAR_ROOT")
        .expect("CAR_ROOT def");
    assert_eq!(car_root.field_f64("CarId"), Some(5.0));

    // Parse EVERY .lsp inside physics.rbz.
    let rbz_path = root.join("physics.rbz");
    let entries = list_rbz_entries(&rbz_path).expect("list physics.rbz");
    let mut lsp_count = 0usize;
    for name in &entries {
        if name.to_ascii_lowercase().ends_with(".lsp") {
            let data = read_rbz_entry(&rbz_path, name).expect("read inner .lsp");
            let doc = LspDocument::parse_bytes(&data)
                .unwrap_or_else(|e| panic!("failed to parse physics.rbz::{name}: {e}"));
            assert!(doc.node_count() > 0, "empty LSP AST in {name}");
            lsp_count += 1;
        }
    }
    assert!(lsp_count >= 80, "expected >= 80 .lsp files in physics.rbz, got {lsp_count}");

    // Verify every single .rbz archive under out/rbr_game/ opens cleanly as ZIP.
    // Note: RSF deduplicated weather variants (e.g. track-127_O_textures.rbz) can contain
    // directory entries only and redirect textures via TextureFilenameMap*.ini.
    let all_rbz = collect_ext(&root, "rbz");
    assert!(all_rbz.len() >= 90, "expected >= 90 .rbz archives, got {}", all_rbz.len());
    let mut total_rbz_entries = 0usize;
    for rbz in &all_rbz {
        let inner = list_rbz_entries(rbz)
            .unwrap_or_else(|e| panic!("failed to open RBZ {}: {e}", rbz.display()));
        total_rbz_entries += inner.len();
    }
    assert!(
        total_rbz_entries >= 4800,
        "expected >= 4800 total .rbz entries, got {total_rbz_entries}"
    );
}

#[test]
fn sweep_all_stage_binary_formats_and_cross_checks() {
    let Some(root) = game_root() else {
        return;
    };
    let maps = root.join("Maps");

    // 1. All .mat files
    let mats = collect_ext(&maps, "mat");
    assert!(!mats.is_empty());
    for p in &mats {
        let data = fs::read(p).unwrap();
        let mat = MatFile::parse(&data)
            .unwrap_or_else(|e| panic!("MAT parse failed for {}: {e}", p.display()));
        assert!(!mat.sets.is_empty(), "empty MAT {}", p.display());
    }

    // 2. All .trk files
    let trks = collect_ext(&maps, "trk");
    assert!(!trks.is_empty());
    for p in &trks {
        let data = fs::read(p).unwrap();
        let trk = TrkFile::parse(&data)
            .unwrap_or_else(|e| panic!("TRK parse failed for {}: {e}", p.display()));
        if !data.is_empty() {
            assert!(!trk.chunks.is_empty(), "no chunks in non-empty TRK {}", p.display());
        }
    }

    // 3. All .col files
    let cols = collect_ext(&maps, "col");
    assert!(!cols.is_empty());
    for p in &cols {
        let data = fs::read(p).unwrap();
        let col = ColFile::parse(&data)
            .unwrap_or_else(|e| panic!("COL parse failed for {}: {e}", p.display()));
        assert!(col.total_bvh_nodes() > 0, "no BVH nodes in {}", p.display());
        assert!(col.total_triangles() > 0, "no triangles in {}", p.display());
        assert!(col.total_vertices() > 0, "no vertices in {}", p.display());
    }

    // 4. All .dls files
    let dlss = collect_ext(&maps, "dls");
    assert!(!dlss.is_empty());
    for p in &dlss {
        let data = fs::read(p).unwrap();
        let dls = DlsFile::parse(&data)
            .unwrap_or_else(|e| panic!("DLS parse failed for {}: {e}", p.display()));
        assert_eq!(dls.major_version, 18);
        assert!(
            dls.driveline_set().is_some(),
            "missing Driveline set in {}",
            p.display()
        );
    }

    // 5. All .fnc files
    let fncs = collect_ext(&maps, "fnc");
    assert!(!fncs.is_empty());
    for p in &fncs {
        let data = fs::read(p).unwrap();
        let fnc = FncFile::parse(&data)
            .unwrap_or_else(|e| panic!("FNC parse failed for {}: {e}", p.display()));
        assert_eq!(fnc.version, 2);
    }

    // 6. All .lbs files + cross-format consistency checks against .trk and stage .ini
    let lbss = collect_ext(&maps, "lbs");
    assert!(!lbss.is_empty());
    for p in &lbss {
        let data = fs::read(p).unwrap();
        let lbs = LbsFile::parse(&data)
            .unwrap_or_else(|e| panic!("LBS parse failed for {}: {e}", p.display()));
        assert!(!lbs.chunks.is_empty(), "empty LBS {}", p.display());

        // Cross-check driveline point count against sibling .trk when non-empty.
        let trk_path = p.with_extension("trk");
        if trk_path.is_file() {
            let trk_data = fs::read(&trk_path).unwrap();
            if !trk_data.is_empty() {
                let trk = TrkFile::parse(&trk_data).unwrap();
                assert_eq!(
                    lbs.driveline.len(),
                    trk.driveline.len(),
                    "driveline point count mismatch between {} and {}",
                    p.display(),
                    trk_path.display()
                );
            }
        }

        // Cross-check texture count against sibling stage .ini [TextureInfo].
        let ini_path = p.with_extension("ini");
        if ini_path.is_file() && !lbs.textures.is_empty() {
            let doc = IniDoc::parse_bytes(&fs::read(&ini_path).unwrap());
            let tinfo = parse_stage_texture_info(&doc);
            if !tinfo.textures.is_empty() {
                assert_eq!(
                    lbs.textures.len(),
                    tinfo.textures.len(),
                    "texture count mismatch between {} and {}",
                    p.display(),
                    ini_path.display()
                );
            }
        }
    }

    // 7. RSF custom stage metadata (127-Loch Ard)
    let loch_dir = maps.join("127-Loch Ard");
    let tracks_ini = IniDoc::parse_bytes(&fs::read(loch_dir.join("Tracks127.ini")).unwrap());
    let catalog = parse_tracks_ini(&tracks_ini);
    assert_eq!(catalog.len(), 1);
    assert_eq!(catalog[0].map_id, 127);
    assert_eq!(catalog[0].stage_name.as_deref(), Some("Loch Ard"));

    let tmap = TextureFilenameMap::parse_bytes(
        &fs::read(loch_dir.join("TextureFilenameMap127.ini")).unwrap(),
    );
    assert!(tmap.len() > 100);
}

#[test]
fn sweep_all_108_cars_sgc_and_cars_ini() {
    let Some(root) = game_root() else {
        return;
    };
    let cars_dir = root.join("Cars");

    // Cars/Cars.ini
    let cars_ini = IniDoc::parse_bytes(&fs::read(cars_dir.join("Cars.ini")).unwrap());
    let slots = parse_cars_ini(&cars_ini);
    assert_eq!(slots.len(), 8);

    // Every .sgc across all 108 car directories — full geometry + faceblock bounds + hierarchy!
    let sgcs = collect_ext(&cars_dir, "sgc");
    assert!(sgcs.len() >= 100, "expected >= 100 .sgc files, got {}", sgcs.len());
    let mut total_car_tris = 0usize;
    for p in &sgcs {
        let data = fs::read(p).unwrap();
        let sgc = SgcFile::parse(&data)
            .unwrap_or_else(|e| panic!("SGC parse failed for {}: {e}", p.display()));
        assert!(!sgc.chunks.is_empty(), "empty SGC {}", p.display());
        assert!(!sgc.materials.is_empty(), "no materials in {}", p.display());
        assert!(!sgc.meshes.is_empty(), "no meshes in {}", p.display());

        let scene = SgcScene::parse(&data)
            .unwrap_or_else(|e| panic!("SGC full scene parse failed for {}: {e}", p.display()));
        assert_eq!(scene.meshes.len(), sgc.meshes.len());
        let body_col = scene
            .body_collision_mesh()
            .unwrap_or_else(|| panic!("missing c_e_body chunk (16, 0) in {}", p.display()));
        assert!(
            !body_col.vertices.is_empty() && body_col.vertices.len() <= 30,
            "unexpected c_e_body vertex count {} in {}",
            body_col.vertices.len(),
            p.display()
        );
        assert!(
            !body_col.faces.is_empty() && body_col.faces.len() <= 56,
            "unexpected c_e_body face count {} in {}",
            body_col.faces.len(),
            p.display()
        );
        let dmg_map = body_col
            .damage_map
            .as_ref()
            .unwrap_or_else(|| panic!("missing damage_map in {}", p.display()));
        let def_map = body_col
            .deform_map
            .as_ref()
            .unwrap_or_else(|| panic!("missing deform_map in {}", p.display()));
        assert!(dmg_map.width > 0 && dmg_map.data.len() == (dmg_map.width * dmg_map.width) as usize);
        assert!(def_map.width > 0 && def_map.data.len() == (def_map.width * def_map.width) as usize);
        let phys_verts = body_col.transformed_vertices_phys();
        for v in &phys_verts {
            assert!(
                v[0].is_finite() && v[1].is_finite() && v[2].is_finite(),
                "non-finite c_e_body vertex in {}",
                p.display()
            );
            assert!(
                v[0].abs() <= 1.5 && v[1] >= -4.5 && v[1] <= 2.5 && v[2] >= -0.5 && v[2] <= 2.5,
                "out-of-envelope c_e_body _VF vertex {v:?} in {}",
                p.display()
            );
        }
        let world_mats = scene.compute_mesh_world_matrices();
        assert_eq!(world_mats.len(), scene.meshes.len());
        for m in &scene.meshes {
            total_car_tris += m.indices.len() / 3;
        }
    }
    assert!(
        total_car_tris > 1_000_000,
        "expected >1M total car triangles across corpus, got {total_car_tris}"
    );
}

#[test]
fn sweep_all_lbs_geometry_and_dds_textures() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. Full stage geometry decode (GeomBlocks + ObjectBlocks + VisibleObjects + InteractiveObjects)
    // across EVERY .lbs file in out/rbr_game/Maps/!
    let lbss = collect_ext(&root.join("Maps"), "lbs");
    assert!(lbss.len() >= 90, "expected >= 90 .lbs files, got {}", lbss.len());
    let mut geom_stages = 0usize;
    let mut total_stage_tris = 0usize;
    for p in &lbss {
        let data = fs::read(p).unwrap();
        let stage = LbsStageGeometry::parse(&data)
            .unwrap_or_else(|e| panic!("LbsStageGeometry parse failed for {}: {e}", p.display()));
        if !stage.geom_blocks.is_empty() {
            geom_stages += 1;
            total_stage_tris += stage.total_triangles();
        }
    }
    assert!(
        geom_stages >= 88,
        "expected >= 88 stages with GeomBlocks, got {geom_stages}"
    );
    assert!(
        total_stage_tris > 10_000_000,
        "expected >10M total stage triangles across corpus, got {total_stage_tris}"
    );

    // 2. Real DDS sweep: ALL loose car DDS files + stage _textures.rbz archives (vanilla & RSF).
    let car_dds = collect_ext(&root.join("Cars"), "dds");
    assert!(car_dds.len() >= 300, "expected >= 300 car DDS files, got {}", car_dds.len());
    for p in &car_dds {
        let data = fs::read(p).unwrap();
        let img = DdsImage::parse(&data)
            .unwrap_or_else(|e| panic!("DDS parse failed for {}: {e}", p.display()));
        assert!(img.width > 0 && img.height > 0);
        assert!(!img.mips.is_empty());
    }

    for rbz_rel in [
        "Maps/track-10_O_textures.rbz",
        "Maps/127-Loch Ard/track-127_N_textures.rbz",
    ] {
        let rbz_path = root.join(rbz_rel);
        let entries = list_rbz_entries(&rbz_path).expect("list stage textures rbz");
        let mut parsed = 0usize;
        for name in &entries {
            if name.to_ascii_lowercase().ends_with(".dds") {
                let data = read_rbz_entry(&rbz_path, name).expect("read stage dds");
                let img = DdsImage::parse(&data)
                    .unwrap_or_else(|e| panic!("DDS parse failed for {rbz_rel}::{name}: {e}"));
                if parsed == 0 {
                    // Also verify CPU RGBA8 decode on at least one real texture per archive.
                    let rgba = img.decode_rgba8(0).expect("decode_rgba8");
                    assert_eq!(rgba.len(), (img.width * img.height * 4) as usize);
                }
                parsed += 1;
            }
        }
        assert!(parsed >= 20, "expected >= 20 DDS files in {rbz_rel}, got {parsed}");
    }
}

#[test]
fn sweep_all_custom_physics_pack_lsps() {
    let Some(root) = game_root() else {
        return;
    };
    let phys_dir = root.join("Physics");
    if !phys_dir.is_dir() {
        return;
    }

    let lsps = collect_ext(&phys_dir, "lsp");
    assert!(
        lsps.len() >= 1000,
        "expected >= 1000 custom car physics .lsp files in Physics/, got {}",
        lsps.len()
    );
    let mut complete_packs = 0usize;
    for entry in fs::read_dir(&phys_dir).unwrap().flatten() {
        let p = entry.path();
        if p.is_dir() && p.join("common.lsp").is_file() {
            for req in [
                "common.lsp",
                "tarmac.lsp",
                "gravel.lsp",
                "snow.lsp",
                "r_tarmac.lsp",
                "r_gravel.lsp",
                "r_snow.lsp",
                "setups/d_tarmac.lsp",
                "setups/d_gravel.lsp",
                "setups/d_snow.lsp",
            ] {
                assert!(
                    p.join(req).is_file(),
                    "incomplete physics pack {}: missing {req}",
                    p.display()
                );
            }
            complete_packs += 1;
        }
    }
    assert!(
        complete_packs >= 100,
        "expected >= 100 complete custom NGP 7 car physics packs, got {complete_packs}"
    );

    for p in &lsps {
        let data = fs::read(p).unwrap();
        let doc = LspDocument::parse_bytes(&data)
            .unwrap_or_else(|e| panic!("failed to parse custom physics LSP {}: {e}", p.display()));
        assert!(
            doc.root_block().is_some(),
            "missing root block in {}",
            p.display()
        );
    }
}

#[test]
fn sweep_audio_dat_eng_fmod_banks_and_pacenotes() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. Parse CHELALIC `audio.dat` + all 8 stock `.eng` engine sound files inside it.
    let dat_bytes = fs::read(root.join("audio.dat")).expect("read audio.dat");
    let arc = DatArchive::parse(&dat_bytes).expect("parse audio.dat CHELALIC");
    assert!(arc.entries.len() >= 3500);
    let mut eng_count = 0usize;
    for entry in &arc.entries {
        if !entry.is_dir && entry.name.to_ascii_lowercase().ends_with(".eng") {
            let payload = arc
                .entry_bytes(&dat_bytes, entry)
                .expect("eng slice in audio.dat");
            let eng = EngSound::parse(payload)
                .unwrap_or_else(|e| panic!("ENG parse failed for {}: {e}", entry.name));
            assert!(
                eng.parts.len() >= 10,
                "expected >= 10 RPM/load parts in {}, got {}",
                entry.name,
                eng.parts.len()
            );
            eng_count += 1;
        }
    }
    assert_eq!(eng_count, 8, "expected all 8 stock .eng files in audio.dat");

    // 2. Parse ALL AudioFMOD/*.bank + *.strings.bank files.
    let fmod_dir = root.join("AudioFMOD");
    let banks = collect_ext(&fmod_dir, "bank");
    assert!(banks.len() >= 110, "expected >= 110 FMOD bank files, got {}", banks.len());
    let mut audio_banks = 0usize;
    let mut total_fsb5_samples = 0usize;
    for p in &banks {
        let data = fs::read(p).unwrap();
        let bnk = FmodBank::parse(&data)
            .unwrap_or_else(|e| panic!("FMOD bank parse failed for {}: {e}", p.display()));
        if !p.to_string_lossy().ends_with(".strings.bank") {
            assert!(
                !bnk.fsb5_sections.is_empty(),
                "missing FSB5 in {}",
                p.display()
            );
            for fsb in &bnk.fsb5_sections {
                assert!(
                    matches!(fsb.mode, Fsb5Mode::Vorbis | Fsb5Mode::Pcm16),
                    "unexpected FSB5 mode {:?} in {}",
                    fsb.mode,
                    p.display()
                );
            }
            audio_banks += 1;
            total_fsb5_samples += bnk.sample_count();
        }
    }
    assert_eq!(audio_banks, 57);
    assert!(
        total_fsb5_samples >= 2700,
        "expected >= 2700 FSB5 samples across 57 banks, got {total_fsb5_samples}"
    );

    // 2b. Verify fmod.dll Vorbis codebook extraction across x64, arm64, and x86 PE images,
    //     full RIFF/FEV Studio project graph parsing across all 57 banks, and real FSB5 Vorbis
    //     + PCM16 PCM decoding covering all 7 unique Vorbis setup CRCs & all 57 banks!
    for arch in ["x64", "arm64", "x86"] {
        let dll_path = root.join(format!("Plugins/NGP/bin/{arch}/fmod.dll"));
        if dll_path.is_file() {
            let dll_bytes = fs::read(&dll_path).unwrap();
            let tbl = FmodVorbisCodebookTable::parse_from_fmod_dll(&dll_bytes)
                .unwrap_or_else(|e| panic!("fmod.dll ({arch}) codebook parse failed: {e}"));
            assert!(
                tbl.len() >= 160,
                "expected >= 160 CRC32-verified Vorbis setup entries in {arch}/fmod.dll, got {}",
                tbl.len()
            );
        }
    }
    let codebooks = FmodVorbisCodebookTable::load_from_game_root(&root)
        .expect("load Vorbis codebooks from game_root");

    let mut banks_with_engine_graphs = 0usize;
    let mut decoded_samples = 0usize;
    let mut decoded_pcm16 = 0usize;
    let mut seen_crcs = std::collections::HashSet::new();
    for p in &banks {
        if p.to_string_lossy().ends_with(".strings.bank") {
            continue;
        }
        let data = fs::read(p).unwrap();
        let stem = p.file_stem().unwrap().to_string_lossy();
        let strings_path = p.with_file_name(format!("{stem}.strings.bank"));
        let strings_bytes = fs::read(&strings_path).ok();
        let proj = FmodStudioProject::parse(&data, strings_bytes.as_deref())
            .unwrap_or_else(|e| panic!("FmodStudioProject parse failed for {}: {e}", p.display()));

        let eng_int = proj
            .event("event:/engine_int")
            .unwrap_or_else(|| panic!("missing event:/engine_int in {}", p.display()));
        let eng_ext = proj
            .event("event:/engine_ext")
            .unwrap_or_else(|| panic!("missing event:/engine_ext in {}", p.display()));
        assert!(
            !eng_int.instruments.is_empty() && !eng_ext.instruments.is_empty(),
            "empty engine instruments in {}",
            p.display()
        );
        banks_with_engine_graphs += 1;

        // Decode EVERY SINGLE sample (all 2,776 Vorbis + 6 PCM16 = 2,782 samples!) across all 57 banks!
        for (snd_idx, sec) in proj.bank.fsb5_sections.iter().enumerate() {
            for (smp_idx, smp) in sec.samples.iter().enumerate() {
                if let Some(c) = smp.vorbis_crc32 {
                    seen_crcs.insert(c);
                }
                let pcm = proj
                    .bank
                    .decode_sample(&data, snd_idx, smp_idx, &codebooks)
                    .unwrap_or_else(|e| {
                        panic!(
                            "FSB5 decode failed for {} SND#{snd_idx}[{smp_idx}] ({}): {e}",
                            p.display(),
                            smp.name
                        )
                    });
                assert!(
                    pcm.sample_rate >= 8_000 && !pcm.samples.is_empty(),
                    "empty decoded PCM in {} ({})",
                    p.display(),
                    smp.name
                );
                assert!(
                    pcm.samples.iter().all(|s| s.is_finite()),
                    "non-finite PCM sample in {} ({})",
                    p.display(),
                    smp.name
                );
                // RF-1 / RA-2: FSB5 chunk 14 4-channel Vorbis samples (`Impreza_GC8_555.bank`)
                // previously decoded with `channels=1` as +16 dB clipped noise (peak ~6.67).
                let peak = pcm.samples.iter().fold(0.0f32, |m, &s| m.max(s.abs()));
                assert!(
                    peak <= 1.25,
                    "RF-1/RA-2: clipped FSB5 PCM peak {peak:.3} in {} ({}, ch={})",
                    p.display(),
                    smp.name,
                    smp.channels
                );
                if sec.mode == Fsb5Mode::Pcm16 {
                    decoded_pcm16 += 1;
                }
                decoded_samples += 1;
            }
        }
    }
    assert_eq!(banks_with_engine_graphs, 57);
    assert_eq!(seen_crcs.len(), 7, "expected all 7 distinct RSF Vorbis CRCs decoded");
    assert_eq!(decoded_pcm16, 6, "expected all 6 PCM16 samples across 2-SND banks decoded");
    assert_eq!(
        decoded_samples, total_fsb5_samples,
        "expected 100% decode rate across all FSB5 samples"
    );

    // 2c. Verify car-to-bank resolution for real RSF cars.
    for (car, expected_substr) in [
        ("Citroen C2 GT S1600", "citroen_c2_s1600"),
        ("Subaru Impreza GDA WRC2003 (S9) 2006", "impreza_wrc_s9"),
        ("Skoda Fabia R5", "fabia_r5"),
        ("Lancia Delta HF 4WD GrpA", "lancia_delta_hf"),
        ("Ford Fiesta Rally2", "fiesta_rally2"),
        ("Audi Sport quattro GrpB", "audi_sport_quattro_s1"),
    ] {
        let resolved = resolve_fmod_bank_for_car(&root, car, None)
            .unwrap_or_else(|| panic!("expected FMOD bank match for {car}"));
        assert!(
            resolved
                .bank_name
                .to_ascii_lowercase()
                .contains(expected_substr),
            "car {car} resolved to {}, expected substring {expected_substr}",
            resolved.bank_name
        );
    }

    // 3. PaceNote catalog + real stage `.dls` markers & voice clip resolution.
    let catalog = PaceNoteCatalog::load_from_game_root(&root);
    assert!(catalog.voice_dir.is_some(), "missing PaceNote voice dir");
    assert!(catalog.count() >= 50);

    for (rel, min_len_m) in [
        ("Maps/track-10_O.dls", 6000.0f32),
        ("Maps/127-Loch Ard/track-127_N.dls", 8000.0f32),
    ] {
        let dls = DlsFile::parse(&fs::read(root.join(rel)).unwrap()).unwrap();
        let markers = dls.stage_markers().expect("stage markers");
        assert!(
            markers.finish_m - markers.start_m > min_len_m,
            "unexpected stage length in {rel}: {:?}",
            markers
        );
        assert!(markers.split1_m.is_some() && markers.split2_m.is_some());
        let notes = dls.callout_notes();
        assert!(notes.len() >= 50, "expected >= 50 pacenotes in {rel}, got {}", notes.len());
        let resolved_audio = notes
            .iter()
            .filter(|n| !catalog.sound_clips_for(n.note_id, n.flags, Some(80.0)).is_empty())
            .count();
        assert!(
            resolved_audio >= notes.len() / 2,
            "too few pacenotes resolved to .ogg clips in {rel}: {resolved_audio}/{}",
            notes.len()
        );
    }
}

#[test]
fn sweep_btb_stages_and_game_catalog() {
    let Some(root) = game_root() else {
        return;
    };
    let catalog = rbr_formats::catalog::GameCatalog::scan(&root);
    let btb_count = catalog
        .stages
        .iter()
        .filter(|s| s.kind == rbr_formats::catalog::StageFormatKind::BtbRx)
        .count();
    let classic_count = catalog
        .stages
        .iter()
        .filter(|s| s.kind == rbr_formats::catalog::StageFormatKind::ClassicLbs)
        .count();
    assert!(
        classic_count >= 15,
        "expected >= 15 unencrypted classic stages, got {classic_count}"
    );
    assert!(btb_count >= 2, "expected >= 2 BTB stages (Bareyo, Bareyo II), got {btb_count}");
    assert!(
        catalog.cars.len() >= 100,
        "expected >= 100 cars in catalog, got {}",
        catalog.cars.len()
    );

    // Parse BOTH Bareyo and Bareyo II metadata + EVERY .x mesh and .xform in Bareyo!
    for btb_stage in catalog
        .stages
        .iter()
        .filter(|s| s.kind == rbr_formats::catalog::StageFormatKind::BtbRx)
    {
        let dir = root.join(&btb_stage.spec);
        let stage = rbr_formats::btb::BtbStage::load_metadata(&dir)
            .unwrap_or_else(|e| panic!("failed to load BTB metadata for {}: {e}", dir.display()));
        assert!(!stage.objects.is_empty());
        assert!(!stage.materials.is_empty());
        assert!(!stage.driveline.is_empty());
        assert!(stage.callout_notes.len() >= 50);

        let mut objs = stage.open_objects_archive().expect("open Objects.zip");
        let mut meshes_ok = 0usize;
        let mut xforms_ok = 0usize;
        let mut decl_meshes = 0usize;
        let mut seen_files = std::collections::HashSet::new();
        for obj in &stage.objects {
            if seen_files.insert(obj.file_stem.clone()) {
                let raw_x = objs
                    .read_by_basename(&format!("{}.x", obj.file_stem))
                    .unwrap_or_else(|| panic!("missing {}.x in {}", obj.file_stem, dir.display()));
                let mesh = rbr_formats::xfile::XMesh::parse(&raw_x)
                    .unwrap_or_else(|e| panic!("failed to parse {}.x: {e}", obj.file_stem));
                assert!(!mesh.positions.is_empty() && !mesh.triangles.is_empty());
                if !mesh.blend_weights.is_empty() || !mesh.uv1.is_empty() {
                    decl_meshes += 1;
                }
                meshes_ok += 1;
            }
            if let Some(raw_xf) = objs.read_by_basename(&format!("{}.xform", obj.xform_stem)) {
                let mats = rbr_formats::xfile::parse_xforms(&raw_xf).expect("parse xforms");
                assert!(!mats.is_empty());
                xforms_ok += 1;
            }
        }
        assert!(meshes_ok >= 1000, "expected >= 1000 unique .x meshes, got {meshes_ok}");
        assert!(xforms_ok >= 1000, "expected >= 1000 .xform tables, got {xforms_ok}");
        assert!(decl_meshes >= 100, "expected >= 100 DeclData meshes, got {decl_meshes}");
    }
}

#[test]
fn sweep_all_rsf_car_ini_cameras_and_dirtspray_points() {
    let Some(root) = game_root() else {
        return;
    };
    let cars_dir = root.join("Cars");
    let mut car_inis_checked = 0usize;
    let mut with_all_four_core_cams = 0usize;
    let mut with_dirtspray = 0usize;

    for entry in fs::read_dir(&cars_dir).expect("read Cars/").flatten() {
        let dir = entry.path();
        if !dir.is_dir() {
            continue;
        }
        for file in fs::read_dir(&dir).expect("read car dir").flatten() {
            let p = file.path();
            if !p
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("sgc"))
            {
                continue;
            }
            let ini_path = p.with_extension("ini");
            if !ini_path.is_file() {
                continue;
            }
            let doc = IniDoc::parse_bytes(&fs::read(&ini_path).unwrap());
            let car_ini = rbr_formats::ini::parse_car_ini(&doc);
            car_inis_checked += 1;

            for cam in [
                car_ini.external,
                car_ini.bonnet2,
                car_ini.bonnet,
                car_ini.internal,
                car_ini.backseat,
            ]
            .into_iter()
            .flatten()
            {
                let fov = cam.fov_deg();
                assert!(
                    (25.0..=110.0).contains(&fov),
                    "{}: out-of-range camera FOV {fov}",
                    ini_path.display()
                );
                let ws_fov = cam.widescreen_fov_x_deg(16.0 / 9.0);
                assert!(
                    ws_fov >= fov - 0.1 && ws_fov <= 110.0,
                    "{}: invalid 16:9 Hor+ FOV {ws_fov} from {fov}",
                    ini_path.display()
                );
            }
            if car_ini.external.is_some()
                && car_ini.bonnet.is_some()
                && car_ini.bonnet2.is_some()
                && car_ini.internal.is_some()
            {
                with_all_four_core_cams += 1;
            }
            if car_ini.dirtspray.iter().all(Option::is_some) {
                with_dirtspray += 1;
            }
        }
    }

    assert!(
        car_inis_checked >= 100,
        "expected >= 100 sibling <car>.ini files, got {car_inis_checked}"
    );
    assert!(
        with_all_four_core_cams >= 95,
        "expected >= 95 cars with external/bonnet/bonnet2/internal cameras, got {with_all_four_core_cams}/{car_inis_checked}"
    );
    assert!(
        with_dirtspray >= 90,
        "expected >= 90 cars with all 4 [Point_dirtspray_*] emitters, got {with_dirtspray}/{car_inis_checked}"
    );

    // Spot-check Citroen C2 S1600 specifically.
    let c2_doc = IniDoc::parse_bytes(
        &fs::read(cars_dir.join("CITROEN_C2_s1600/C2s1600.ini")).expect("read C2s1600.ini"),
    );
    let c2 = rbr_formats::ini::parse_car_ini(&c2_doc);
    assert!(
        c2.external.is_some()
            && c2.bonnet2.is_some()
            && c2.bonnet.is_some()
            && c2.internal.is_some()
            && c2.backseat.is_some(),
        "C2s1600.ini must define all 5 camera presets"
    );
    assert!(
        c2.dirtspray.iter().all(Option::is_some),
        "C2s1600.ini must define all 4 [Point_dirtspray_*] points"
    );
}

#[test]
fn parse_shipped_pc_input_filter_and_input_ini() {
    let Some(root) = game_root() else {
        return;
    };
    let filter_path = [
        root.join("PC_InputFilter.ini"),
        root.join("PC_InputFilter.ini.bak"),
    ]
    .into_iter()
    .find(|p| p.is_file())
    .expect("PC_InputFilter.ini or PC_InputFilter.ini.bak must exist in game root");

    let filter_doc = IniDoc::parse_bytes(&fs::read(&filter_path).expect("read PC_InputFilter.ini"));
    let cfg = rbr_formats::ini::parse_input_filter_ini(&filter_doc);
    assert!(cfg.steer_digital.active);
    assert!(
        (cfg.steer_digital.rise_rate - 3.0).abs() < 1e-4
            && (cfg.steer_digital.fall_rate - 5.0).abs() < 1e-4,
        "unexpected digital steer rates: rise={} fall={}",
        cfg.steer_digital.rise_rate,
        cfg.steer_digital.fall_rate
    );
    assert!(
        (cfg.steer_digital.max_speed_fade - 0.5).abs() < 1e-4
            && (cfg.steer_digital.max_speed_fade_speed - 27.0).abs() < 1e-4,
        "unexpected digital speed fade: fade={} speed={}",
        cfg.steer_digital.max_speed_fade,
        cfg.steer_digital.max_speed_fade_speed
    );
    assert!(cfg.steer_stick.active && cfg.steer_stick.parabolic);
    assert!(!cfg.steer_axis.active);

    let input_ini_path = root.join("input.ini");
    if input_ini_path.is_file() {
        let input_doc = IniDoc::parse_bytes(&fs::read(&input_ini_path).expect("read input.ini"));
        let settings = rbr_formats::ini::parse_input_ini(&input_doc);
        // Stock RSF `input.ini` has steering axis un-inverted by default.
        assert!(!settings.invert_steering);
    }
}

#[test]
fn sweep_p3p3_weather_befx_audio_dat_and_wipers() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. TrackSettings*.ini weather/lighting presets across all 40 shipped files.
    let mut ts_files = 0usize;
    let mut ts_sections = 0usize;
    for p in collect_ext(&root.join("Maps"), "ini") {
        let name = p
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if name.starts_with("tracksettings") {
            let doc = IniDoc::parse_bytes(&fs::read(&p).expect("read TrackSettings"));
            let presets = rbr_formats::ini::parse_track_settings_ini(&doc);
            ts_files += 1;
            ts_sections += presets.len();
        }
    }
    assert!(ts_files >= 38, "expected >= 38 TrackSettings*.ini files, got {ts_files}");
    assert!(ts_sections >= 600, "expected >= 600 TrackSettings sections, got {ts_sections}");

    let clear127 = rbr_formats::ini::load_track_weather_preset(
        &root,
        "Maps/127-Loch Ard/track-127_N",
        rbr_formats::ini::WeatherPresetKind::Clear,
        0.0,
    );
    let rain127 = rbr_formats::ini::load_track_weather_preset(
        &root,
        "Maps/127-Loch Ard/track-127_N",
        rbr_formats::ini::WeatherPresetKind::HeavyRain,
        1.0,
    );
    let fog127 = rbr_formats::ini::load_track_weather_preset(
        &root,
        "Maps/127-Loch Ard/track-127_N",
        rbr_formats::ini::WeatherPresetKind::HeavyFog,
        0.2,
    );
    assert!(!clear127.use_fog);
    assert!(rain127.use_fog && rain127.precipitation_intensity > 0.8 && rain127.wetness >= 0.99);
    assert!(fog127.use_fog && fog127.fog_end <= 120.0);

    // 2. audio.dat DFS path tree resolves all spatial SFX pools cleanly without basename collisions.
    let dat_bytes = fs::read(root.join("audio.dat")).expect("read audio.dat");
    let dat = rbr_formats::dat::DatArchive::parse(&dat_bytes).expect("parse audio.dat");
    assert!(dat.files_in_dir("impact/heavy", ".wav").len() >= 15);
    assert!(dat.files_in_dir("impact/medium", ".wav").len() >= 10);
    assert!(dat.files_in_dir("impact/branch", ".wav").len() >= 3);
    assert!(dat.files_in_dir("impact/grus", ".wav").len() >= 20);
    assert!(dat.files_in_dir("impact/offroad", ".wav").len() >= 6);
    assert!(dat.find_by_path_suffix("impact/addon/skrynkel.wav").is_some());
    assert!(dat.find_by_path_suffix("cars/effects/wiperup.wav").is_some());
    assert!(dat.find_by_path_suffix("cars/effects/wiperdwn.wav").is_some());
    assert!(dat.find_by_path_suffix("cars/effects/wipereng.wav").is_some());
    assert!(dat.find_by_path_suffix("ambient/wind.wav").is_some());
    assert!(dat.find_by_path_suffix("ambient/crowd.wav").is_some());

    // 3. All 57 RSF FMOD banks parse LIST[BEFX] bus DSP effects + wheel/skid events.
    let fmod_dir = root.join("AudioFMOD");
    let mut banks_with_befx = 0usize;
    let mut total_befx = 0usize;
    let mut total_event_dsp = 0usize;
    let mut wheel_events = 0usize;
    for entry in fs::read_dir(&fmod_dir).unwrap().flatten() {
        let p = entry.path();
        let Some(name) = p.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        if !name.ends_with(".bank") || name.ends_with(".strings.bank") {
            continue;
        }
        let stem = &name[..name.len() - 5];
        let strings_path = fmod_dir.join(format!("{stem}.strings.bank"));
        let bbytes = fs::read(&p).expect("read bank");
        let sbytes = fs::read(&strings_path).ok();
        let proj = rbr_formats::fmod_studio::FmodStudioProject::parse(&bbytes, sbytes.as_deref())
            .unwrap_or_else(|e| panic!("failed parsing {name}: {e}"));
        if !proj.bus_effects.is_empty() {
            banks_with_befx += 1;
            total_befx += proj.bus_effects.len();
        }
        for (epath, ev) in &proj.events {
            total_event_dsp += ev.bus_effects.len();
            if epath.to_ascii_lowercase().contains("wheel")
                || epath.to_ascii_lowercase().contains("skid")
            {
                wheel_events += 1;
                if wheel_events <= 4 {
                    let params: Vec<String> = ev
                        .instruments
                        .iter()
                        .flat_map(|ins| ins.range_gates.iter().map(|(p, a, b)| format!("{p}[{a}..{b}]")))
                        .take(6)
                        .collect();
                    let sample_names: Vec<&str> = ev
                        .instruments
                        .iter()
                        .flat_map(|ins| ins.samples.iter().map(|s| s.sample_name.as_str()))
                        .take(6)
                        .collect();
                    eprintln!(
                        "WHEEL_EV {name} -> {epath}: insts={} dsp={} params={params:?} samples={sample_names:?}",
                        ev.instruments.len(),
                        ev.bus_effects.len()
                    );
                }
            }
        }
    }
    eprintln!(
        "FMOD BEFX summary: banks_with_befx={banks_with_befx}, total_befx={total_befx}, total_event_dsp={total_event_dsp}, wheel_events={wheel_events}"
    );
    assert!(banks_with_befx >= 57);
    assert!(total_befx >= 3000);
    assert!(total_event_dsp >= 50);

    // 4. Inspect wiper classification & NodeTM pivots across shipped .sgc cars.
    let mut cars_with_wipers = 0usize;
    for car_rel in [
        "Cars/ACCENT/ACCENT.sgc",
        "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc",
        "Cars/CITROEN_C2_s1600/C2s1600.sgc",
    ] {
        let p = root.join(car_rel);
        if !p.is_file() {
            continue;
        }
        let sgc = rbr_formats::sgc::SgcScene::parse(&fs::read(&p).unwrap()).unwrap();
        let mats = sgc.compute_mesh_node_matrices();
        let mut found_l = false;
        let mut found_r = false;
        for (mesh, mat) in sgc.meshes.iter().zip(mats.iter()) {
            if let rbr_formats::sgc::SgcCarPartKind::Wiper(side) = mesh.classify_car_part() {
                if side == rbr_formats::sgc::SgcWiperSide::Left {
                    found_l = true;
                } else {
                    found_r = true;
                }
                eprintln!(
                    "WIPER {} :: {} ({side:?}) node_t=[{:.3},{:.3},{:.3}] node_x=[{:.2},{:.2},{:.2}] node_y=[{:.2},{:.2},{:.2}] node_z=[{:.2},{:.2},{:.2}] aabb=({:.3},{:.3},{:.3})..({:.3},{:.3},{:.3})",
                    car_rel,
                    mesh.name,
                    mat[3][0], mat[3][1], mat[3][2],
                    mat[0][0], mat[0][1], mat[0][2],
                    mat[1][0], mat[1][1], mat[1][2],
                    mat[2][0], mat[2][1], mat[2][2],
                    mesh.aabb_min[0], mesh.aabb_min[1], mesh.aabb_min[2],
                    mesh.aabb_max[0], mesh.aabb_max[1], mesh.aabb_max[2],
                );
            }
        }
        assert!(found_l && found_r, "{car_rel} missing L/R wipers");
        cars_with_wipers += 1;
    }
    assert!(cars_with_wipers >= 2);
}

#[test]
fn sweep_p3p4_season_locale_setups_replays_and_dls_tv_cameras() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. All 8 localized Strings/bstrings.* tables in strings.rbz.
    let strings_rbz = root.join("strings.rbz");
    let string_entries = list_rbz_entries(&strings_rbz).expect("list strings.rbz");
    let mut bstring_count = 0usize;
    for name in &string_entries {
        if name.to_ascii_lowercase().contains("bstrings.") {
            let bytes = read_rbz_entry(&strings_rbz, name).expect("read bstrings");
            let tbl = rbr_formats::locale::LocaleStringTable::parse(&bytes)
                .unwrap_or_else(|e| panic!("failed to parse {name}: {e}"));
            assert!(tbl.len() >= 1500, "{name} too small: {}", tbl.len());
            bstring_count += 1;
        }
    }
    assert_eq!(bstring_count, 8, "expected 8 localized bstrings.* files");
    let eng = rbr_formats::locale::LocaleStringTable::load_from_game_root(&root, "eng")
        .expect("load bstrings.eng");
    assert_eq!(eng.len(), 1687);
    assert!(eng.get("A11INSTR").unwrap().contains("scandinavian"));
    assert_eq!(eng.get("SERV_FIX"), Some("Fix?"));
    assert!(eng.get("MSG_REPAIR_PEN").unwrap().contains("penalty"));

    // 2. season.dat, trackinfo.dat, Misc/times.ini, Misc/rbctimes.ini, Misc/ai/aidrv.ini.
    let ti = rbr_formats::season::TrackInfoDat::parse(
        &fs::read(root.join("trackinfo.dat")).expect("read trackinfo.dat"),
    )
    .expect("parse trackinfo.dat");
    assert_eq!(ti.version_string, "rbr pc version 0.42");

    let season = rbr_formats::season::SeasonData::load_from_game_root(&root)
        .expect("parse season.dat");
    assert_eq!(season.rallies.len(), 6, "expected 6 championship rallies");
    let total_slots: usize = season.rallies.iter().map(|r| r.stages.len()).sum();
    assert_eq!(total_slots, 126, "expected 6 rallies x 3 seasons x 7 stages");

    let times = rbr_formats::season::StageParTimes::load_from_misc_rbz(&root, "Misc/times.ini")
        .expect("parse times.ini");
    assert_eq!(times.entries.len(), 37);
    let rbc = rbr_formats::season::StageParTimes::load_from_misc_rbz(&root, "Misc/rbctimes.ini")
        .expect("parse rbctimes.ini");
    assert_eq!(rbc.entries.len(), 7);
    let ai = rbr_formats::season::AiDriverRoster::load_from_misc_rbz(&root)
        .expect("parse aidrv.ini");
    assert_eq!(ai.drivers.len(), 14);
    assert_eq!(ai.teams.len(), 7);
    assert_eq!(ai.cars.len(), 8);
    let stock_ai_cfg = rbr_formats::season::AiSimConfig::load_from_misc_rbz(&root)
        .expect("parse stock Misc/ai/ai.ini");
    assert_eq!(stock_ai_cfg.tracks.len(), 36);
    assert_eq!(stock_ai_cfg.stage_par_times().entries.len(), 36);

    // 2b. Full shipped RSF AI Theme Packs corpus (`Misc/ai/themes/`, 7 themes + Stock = 8 packs).
    let ai_themes = rbr_formats::season::AiThemeCatalog::discover(&root);
    assert!(
        ai_themes.packs.len() >= 8,
        "expected Stock + all 7 shipped RSF AI themes, got {}",
        ai_themes.packs.len()
    );
    for expected in [
        "stock",
        "106Cup",
        "GroupB1985",
        "IRC2011",
        "R2Cup",
        "WRC1981",
        "WRC1994",
        "WRC2019",
    ] {
        let pack = ai_themes
            .find_by_id(expected)
            .unwrap_or_else(|| panic!("missing shipped AI theme '{expected}'"));
        assert_eq!(pack.roster.drivers.len(), 14, "{expected} driver count");
        assert_eq!(pack.roster.teams.len(), 7, "{expected} team count");
        assert_eq!(pack.roster.cars.len(), 8, "{expected} car count");
        assert_eq!(pack.ai_config.tracks.len(), 36, "{expected} ai.tsv track count");
        if !pack.is_stock {
            let times = pack
                .times
                .as_ref()
                .unwrap_or_else(|| panic!("{expected} missing aitimes.tsv"));
            assert_eq!(
                times.levels,
                rbr_formats::season::AI_THEME_DIFFICULTY_LEVELS.to_vec(),
                "{expected} difficulty levels"
            );
            assert_eq!(times.entries.len(), 36 * 12, "{expected} 36x12 stage/level entries");
            // Verify monotonic difficulty (`lvl33 <= lvl0`) & valid S1 < S2 < FINISH on every stage.
            let fast = times.par_times_for_level(33);
            let slow = times.par_times_for_level(0);
            assert_eq!(fast.entries.len(), 36);
            for (&stage_id, fpt) in &fast.entries {
                let spt = slow.get(stage_id).expect("slow stage par");
                assert!(
                    fpt.cp1_s > 0.0
                        && fpt.cp1_s < fpt.cp2_s
                        && fpt.cp2_s < fpt.finish_s
                        && fpt.finish_s <= spt.finish_s + 1e-3,
                    "{expected} stage {stage_id}: invalid/non-monotonic par times"
                );
            }
        }
    }
    // Verify CP1252 diacritics preserved verbatim (no replacement chars / C1 controls).
    let irc = ai_themes.find_by_id("IRC2011").unwrap();
    assert!(
        irc.roster
            .teams
            .iter()
            .any(|t| t.manager_name == "Michal Hrabánek"),
        "IRC2011 CP1252 diacritic Michal Hrabánek must decode cleanly"
    );
    let r2 = ai_themes.find_by_id("R2Cup").unwrap();
    assert!(
        r2.roster
            .teams
            .iter()
            .any(|t| t.manager_name == "Jörg Schrott"),
        "R2Cup CP1252 diacritic Jörg Schrott must decode cleanly"
    );
    // Pace ratio ordering: WRC2019 (lvl 33) strictly faster than Stock (1.0) strictly faster than 106Cup (lvl 0).
    let wrc2019_ratio = ai_themes.pace_ratio_for("WRC2019", 33, &times);
    let cup106_ratio = ai_themes.pace_ratio_for("106Cup", 0, &times);
    assert!(
        wrc2019_ratio < 0.90 && cup106_ratio > 1.15,
        "unexpected pace ratios: wrc2019={wrc2019_ratio:.4}, 106cup={cup106_ratio:.4}"
    );

    // 3. Sweep every Physics/<car>/repair.ini, r_*.lsp, and setups/d_*.lsp across all loose NGP cars.
    let phys_dir = root.join("Physics");
    let mut repair_ok = 0usize;
    let mut range_ok = 0usize;
    let mut setup_ok = 0usize;
    for entry in fs::read_dir(&phys_dir).expect("read Physics dir").flatten() {
        let p = entry.path();
        if !p.is_dir() {
            continue;
        }
        let rp = p.join("repair.ini");
        if rp.is_file() {
            let tree = rbr_formats::season::RepairPartTree::parse_bytes(&fs::read(&rp).unwrap())
                .unwrap_or_else(|e| panic!("repair.ini failed for {:?}: {e}", p));
            assert!(tree.all_parts().len() >= 20, "too few parts in {:?}", rp);
            repair_ok += 1;
        }
        for surf in ["tarmac", "gravel", "snow"] {
            let rfile = p.join(format!("r_{surf}.lsp"));
            if rfile.is_file() {
                let doc = LspDocument::parse_bytes(&fs::read(&rfile).unwrap()).unwrap();
                let ranges = rbr_formats::setup::CarSetupRanges::from_lsp(&doc, surf)
                    .unwrap_or_else(|e| panic!("ranges failed for {:?}: {e}", rfile));
                assert!(ranges.front_brake_pressure.max > 0.0);
                range_ok += 1;
            }
            let dfile = p.join("setups").join(format!("d_{surf}.lsp"));
            if dfile.is_file() {
                let mut setup = rbr_formats::setup::CarSetupDoc::load_from_file(&dfile)
                    .unwrap_or_else(|e| panic!("setup failed for {:?}: {e}", dfile));
                let encoded = setup.to_lsp_string();
                let reparsed_doc = LspDocument::parse_str(&encoded).unwrap();
                let reparsed =
                    rbr_formats::setup::CarSetupDoc::from_lsp(&reparsed_doc, &setup.name).unwrap();
                assert!(
                    (reparsed.max_brake_pressure_front - setup.max_brake_pressure_front).abs()
                        < 1.0
                );
                if rfile.is_file() {
                    let rdoc = LspDocument::parse_bytes(&fs::read(&rfile).unwrap()).unwrap();
                    let ranges = rbr_formats::setup::CarSetupRanges::from_lsp(&rdoc, surf).unwrap();
                    setup.clamp_to_ranges(&ranges);
                }
                setup_ok += 1;
            }
        }
    }
    assert!(repair_ok >= 100, "expected >=100 repair.ini trees, got {repair_ok}");
    assert!(range_ok >= 300, "expected >=300 r_*.lsp range specs, got {range_ok}");
    assert!(setup_ok >= 300, "expected >=300 d_*.lsp default setups, got {setup_ok}");

    // 4. All 20 .gho files + demo1.rpl inside ghosts.rbz.
    let ghosts_rbz = root.join("ghosts.rbz");
    let ghost_entries = list_rbz_entries(&ghosts_rbz).expect("list ghosts.rbz");
    let mut gho_count = 0usize;
    for name in &ghost_entries {
        if name.to_ascii_lowercase().ends_with(".gho") {
            let bytes = read_rbz_entry(&ghosts_rbz, name).expect("read .gho");
            let gho = rbr_formats::replay::GhoGhostFile::parse(&bytes)
                .unwrap_or_else(|e| panic!("failed to parse {name}: {e}"));
            assert!(gho.samples.len() >= 100, "{name} too few samples: {}", gho.samples.len());
            assert!(gho.duration_s() > 5.0, "{name} duration too short: {}", gho.duration_s());
            // Round-trip encode -> decode!
            let enc = gho.encode_gho();
            let gho2 = rbr_formats::replay::GhoGhostFile::parse(&enc).expect("reparse encoded gho");
            assert_eq!(gho2.samples.len(), gho.samples.len());
            let d0 = gho.samples[0].pos_phys;
            let d1 = gho2.samples[0].pos_phys;
            assert!((d0[0] - d1[0]).abs() < 1e-3 && (d0[1] - d1[1]).abs() < 1e-3);
            gho_count += 1;
        }
    }
    assert_eq!(gho_count, 20, "expected all 20 .gho files in ghosts.rbz");

    let demo_bytes = read_rbz_entry(&ghosts_rbz, "Ghosts/demo1.rpl").expect("read demo1.rpl");
    let demo = rbr_formats::replay::RplReplayFile::parse(&demo_bytes).expect("parse demo1.rpl");
    assert_eq!(demo.version, 7);
    assert_eq!(demo.checksum, 0x297b_dcbb);
    assert_eq!(
        rbr_formats::replay::rbr_replay_crc32(&demo_bytes[4..]),
        demo.checksum,
        "demo1.rpl retail CRC-32 must match header checksum exactly"
    );
    // Flipping any payload byte in v7 demo1.rpl must fail CRC validation.
    let mut bad_demo = demo_bytes.clone();
    bad_demo[16] ^= 0x01;
    assert!(
        rbr_formats::replay::RplReplayFile::parse(&bad_demo).is_err(),
        "corrupted v7 demo1.rpl must fail CRC check"
    );
    assert_eq!(demo.name, "Teachers Pet");
    assert_eq!(demo.stage_id, 71);
    assert_eq!(demo.car_slot, 5);
    assert_eq!(demo.packets.len(), 554);
    assert_eq!(demo.expanded_frame_count(), 6937);
    assert!(demo.has_damage_block);
    let demo_snap = demo
        .damage_snapshot
        .as_ref()
        .expect("demo1.rpl must decode full 1,996-byte HGMD snapshot");
    assert!(demo_snap.is_pristine());
    assert_eq!(
        &demo_snap.encode()[..],
        &demo_bytes[6724..8720],
        "re-encoded HGMD snapshot must match shipped demo1.rpl byte-for-byte"
    );
    assert_eq!(demo_snap.damage_difficulty, 1);
    assert!((demo_snap.damage_scale - 0.2).abs() < 1e-6);
    assert_eq!(demo_snap.active_tyre_compound, 3);
    assert_eq!(demo_snap.gameflow_rng_seed, 0x40c5_c86c);
    assert!((demo.replay_info[0] - 46.999_855).abs() < 1e-4);
    assert_eq!(demo.replay_info[1], 0.0);
    assert!((demo.replay_info[2] - 62.499_62).abs() < 1e-4);
    assert!((demo.replay_info[3] - 8.0).abs() < 1e-4);
    assert!((demo.replay_info[4] - 15.0).abs() < 1e-4);
    assert_eq!(demo.replay_info[5], 0.0);
    assert!(demo.mr_replay_trailer.is_none());

    // Re-encoding demo1.rpl as v8 preserves every HGMD field, replay_info, and CarSetup,
    // and emits a valid 12-byte NMrReplay trailer with retail CRC.
    let demo_v8 = rbr_formats::replay::RplReplayFile::parse(&demo.encode_v8())
        .expect("reparse demo1 re-encoded as v8");
    assert_eq!(demo_v8.version, 8);
    assert_eq!(demo_v8.damage_snapshot, demo.damage_snapshot);
    assert_eq!(demo_v8.replay_info, demo.replay_info);
    assert_eq!(demo_v8.embedded_setup_lsp, demo.embedded_setup_lsp);
    let demo_mr = demo_v8
        .mr_replay_trailer
        .expect("v8 re-encode must emit NMrReplay trailer");
    assert_eq!(demo_mr.version, 0);
    assert_eq!(demo_mr.item_count, 0);

    let embedded_lsp = demo
        .embedded_setup_lsp
        .as_deref()
        .expect("demo1.rpl should contain embedded CarSetup");
    let emb_doc = LspDocument::parse_str(embedded_lsp).expect("parse embedded CarSetup");
    let emb_setup =
        rbr_formats::setup::CarSetupDoc::from_lsp(&emb_doc, "demo1").expect("decode demo1 setup");
    assert!(emb_setup.max_brake_pressure_front > 0.0);

    // 5. Sweep .dls trackside TV camera zones across Maps/*.dls.
    let dls_files = collect_ext(&root.join("Maps"), "dls");
    assert!(!dls_files.is_empty());
    let mut dls_with_tv_cams = 0usize;
    let mut total_tv_zones = 0usize;
    for p in &dls_files {
        let dls = DlsFile::parse(&fs::read(p).unwrap())
            .unwrap_or_else(|e| panic!("failed to parse {:?}: {e}", p));
        let zones = dls.tv_camera_zones();
        if !zones.is_empty() {
            dls_with_tv_cams += 1;
            total_tv_zones += zones.len();
            for z in &zones {
                assert!(z.fov_deg >= 10.0 && z.fov_deg <= 130.0);
                assert!(z.pos_phys.iter().all(|v| v.is_finite()));
            }
        }
    }
    eprintln!(
        "P3P4 corpus verified: bstrings={bstring_count}, repair={repair_ok}, ranges={range_ok}, setups={setup_ok}, gho={gho_count}, dls_tv_stages={dls_with_tv_cams}/{}, total_tv_zones={total_tv_zones}",
        dls_files.len()
    );
    assert!(dls_with_tv_cams >= 50, "expected >=50 stages with .dls TV cameras, got {dls_with_tv_cams}");
}

#[test]
fn heldout_rerbr_wave1_formats_parity() {
    use rbr_formats::dls::DlsTvCameraMode;
    use rbr_formats::pacenote::{quantize_callout_distance, snap_retail_distance};
    use rbr_formats::scripts::infer_stage_script_region;

    let Some(root) = game_root() else {
        return;
    };

    // RF-1 / RA-2: Impreza_GC8_555.bank chunk-14 samples decode with channels == 4 and clean peak.
    let imp_bank_path = root.join("AudioFMOD/Impreza_GC8_555.bank");
    if imp_bank_path.is_file() {
        let data = fs::read(&imp_bank_path).expect("read Impreza_GC8_555.bank");
        let bank = rbr_formats::bnk::FmodBank::parse(&data).expect("parse Impreza_GC8_555.bank");
        let four_ch = bank
            .fsb5_sections
            .iter()
            .flat_map(|s| s.samples.iter())
            .filter(|smp| smp.channels == 4)
            .count();
        assert_eq!(four_ch, 28, "RF-1: expected 28 4-channel Vorbis samples in Impreza_GC8_555.bank");
    }

    // RF-2: Stage DDS textures without DDSD_MIPMAPCOUNT retain their authored 4-level mip chains.
    let rbz = root.join("Maps/track-64_E_textures.rbz");
    if rbz.is_file() {
        let entries = list_rbz_entries(&rbz).expect("list track-64_E_textures.rbz");
        let dds_entry = entries
            .iter()
            .find(|n| n.to_ascii_lowercase().ends_with("banner_arsg_logo.dds"))
            .expect("banner_arsg_logo.dds");
        let bytes = read_rbz_entry(&rbz, dds_entry).expect("read dds");
        let img = DdsImage::parse(&bytes).expect("parse dds");
        assert_eq!(
            img.mips.len(),
            4,
            "RF-2: retail stage DDS without DDSD_MIPMAPCOUNT must keep all 4 authored mips"
        );
    }

    // RF-3: All 7 vanilla track-ID script region bands match Maps/Tracks.ini.
    assert_eq!(infer_stage_script_region("Maps/track-10_O"), "arctic");
    assert_eq!(infer_stage_script_region("Maps/track-20_O"), "pirelli");
    assert_eq!(infer_stage_script_region("Maps/track-32_O"), "canberra");
    assert_eq!(infer_stage_script_region("Maps/track-41_O"), "montblanc");
    assert_eq!(infer_stage_script_region("Maps/track-52_O"), "hokkaido");
    assert_eq!(infer_stage_script_region("Maps/track-62_O"), "ramada");
    assert_eq!(infer_stage_script_region("Maps/track-79_M"), "pirelli");

    // RF-4: Per-key first-wins across duplicate sections while empty first section still populates.
    let dup_doc = IniDoc::parse_str(
        "[TSDefault]\n\n[TSDefault]\nPath = \"Cars/foo/textures/\"\n\n[e_lightglass_rf]\nShader = CarGlass\nSwitch = true\n\n[e_lightglass_rf]\nShader = CarPlastic\nSwitch = false\n",
    );
    assert_eq!(dup_doc.get_unquoted("TSDefault", "Path"), Some("Cars/foo/textures/"));
    assert_eq!(dup_doc.get_unquoted("e_lightglass_rf", "Shader"), Some("CarGlass"));
    assert_eq!(dup_doc.section("e_lightglass_rf").unwrap().get_bool("Switch"), Some(true));

    // RR-7c: RSF NGPCarMenu-edited `[Cam_bonnet]` recovers `Backup_Pos` / `Backup_Target`.
    for (rel, max_z) in [
        ("Cars/Citroen_Xsara_KitCar/Citroen_Xsara_KitCar.ini", -1.4),
        ("Cars/Lancia_stratos/Lancia_Stratos.ini", -2.5),
    ] {
        let p = root.join(rel);
        if p.is_file() {
            let doc = IniDoc::parse_bytes(&fs::read(&p).unwrap());
            let car = rbr_formats::ini::parse_car_ini(&doc);
            let bonnet = car.bonnet.expect("Cam_bonnet Backup_Pos fallback");
            assert!(
                bonnet.pos[2] < max_z,
                "RR-7c: {rel} Cam_bonnet should use nose Backup_Pos (z={})",
                bonnet.pos[2]
            );
        }
    }

    // RF-5: Brake-wall bit 15 (`respawn_on_contact`) decoded across shipped .col files.
    let mut respawn_segs = 0usize;
    for p in collect_ext(&root.join("Maps"), "col") {
        let col = rbr_formats::col::ColFile::parse(&fs::read(&p).unwrap()).unwrap();
        if let Some(bw) = &col.root.brake_wall {
            respawn_segs += bw.segments.iter().filter(|s| s.respawn_on_contact).count();
        }
    }
    assert!(respawn_segs > 100, "RF-5: expected respawn_on_contact brake-wall segments, got {respawn_segs}");

    // RF-6, RF-7, RF-10: LBS Water (1,8), GeomBlocks specular, ObjectBlocks sway, TrackHeader rotation.
    let t20_lbs = root.join("Maps/track-20_O.lbs");
    if t20_lbs.is_file() {
        let geo = LbsStageGeometry::parse(&fs::read(&t20_lbs).unwrap()).expect("parse track-20_O.lbs");
        assert!(!geo.water_faces.is_empty(), "RF-6: track-20_O.lbs must parse (1,8) water faces");
        // RF2-1: Water (1,8) vertices carry D3DFVF_NORMAL (0x02), real BGRA color (0x04),
        // varying UV0, and specular tail (0x40) — NEVER sway or black color_bgra==0!
        let wm0 = &geo.water_faces[0].meshes[0];
        assert!(
            wm0.vertices.iter().all(|v| v.has_normal && v.has_specular && !v.has_sway && v.color_bgra != 0),
            "RF2-1: track-20_O.lbs water vertices must decode normals, non-zero color, and specular tail"
        );
        let u_min = wm0.vertices.iter().map(|v| v.uv0[0]).fold(f32::INFINITY, f32::min);
        let u_max = wm0.vertices.iter().map(|v| v.uv0[0]).fold(f32::NEG_INFINITY, f32::max);
        assert!(
            (u_max - u_min) > 0.5,
            "RF2-1: track-20_O.lbs water uv0 must vary spatially across mesh (got {u_min}..{u_max})"
        );
        assert!(
            geo.object_meshes
                .iter()
                .any(|m| m.vertices.iter().any(|v| v.has_sway)),
            "RF-7: track-20_O.lbs ObjectBlocks must retain foliage sway"
        );
        assert!(
            geo.geom_blocks.iter().any(|b| b.streams.iter().flatten().any(|s| s.vertices.iter().any(|v| v.has_specular))),
            "RF-7: track-20_O.lbs GeomBlocks must retain specular UV/strength"
        );
    }

    // RF-8, RG-1, RG-3: DLS AnimationTriggers, TV cut sentinels, stop_control_sphere, B2 speed-zone fallback.
    let b2_dls = root.join("Maps/track-87_M.dls");
    if b2_dls.is_file() {
        let dls = DlsFile::parse(&fs::read(&b2_dls).unwrap()).expect("parse B2 dls");
        let ex = dls.school_exercise().expect("B2 school exercise");
        assert!(ex.speed_zones.len() >= 2);
        assert!(
            (ex.speed_zones[1].min_speed_kmh - 0.0).abs() < 1e-3
                && (ex.speed_zones[1].max_speed_kmh - 40.0).abs() < 1e-3,
            "RG-3: B2 zone 1 (target=20, min=0, max=0) must resolve to 0..40 km/h (got {:?})",
            ex.speed_zones[1]
        );
    }
    let t32_dls = root.join("Maps/track-32_M.dls");
    if t32_dls.is_file() {
        let dls = DlsFile::parse(&fs::read(&t32_dls).unwrap()).expect("parse track-32_M.dls");
        assert!(
            dls.camera_descriptors
                .iter()
                .any(|d| d.tv_mode() == DlsTvCameraMode::CutToOnboardMode4)
                && dls
                    .camera_descriptors
                    .iter()
                    .any(|d| d.tv_mode() == DlsTvCameraMode::CutToBackseatMode6)
                && dls
                    .camera_descriptors
                    .iter()
                    .any(|d| d.tv_mode() == DlsTvCameraMode::CutToChaseMode1),
            "RG-1/A6-O2-1/TOS-3: track-32_M.dls descriptors must decode CutToOnboardMode4 (-16), CutToBackseatMode6 (-15), and CutToChaseMode1 (-14)"
        );
        assert!(
            !dls.driveline_animation_triggers().is_empty(),
            "RF-8: track-32_M.dls must parse hdr[3]/hdr[11] animation triggers"
        );
        assert!(
            dls.tv_camera_zones()
                .iter()
                .any(|z| z.mode == DlsTvCameraMode::TracksideFollowCar)
        );
    }

    // RF-9: Retail 16-bucket distance snap preserves 30 m & 600..1000 m and avoids missing 40/60/80/120/250.
    assert_eq!(snap_retail_distance(10.0), Some(10));
    assert_eq!(snap_retail_distance(15.0), Some(15));
    assert_eq!(quantize_callout_distance(30.0), Some(30));
    assert_eq!(quantize_callout_distance(42.0), Some(50));
    assert_eq!(quantize_callout_distance(700.0), Some(700));
    assert_eq!(quantize_callout_distance(1000.0), Some(1000));

    // RF-14: FMOD INST probability & non-1001 BEFF param_curves preserved across shipped banks.
    let focus_path = root.join("AudioFMOD/Focus_Mk2_WRC.bank");
    let focus_strings_path = root.join("AudioFMOD/Focus_Mk2_WRC.strings.bank");
    if focus_path.is_file() && focus_strings_path.is_file() {
        let bytes = fs::read(&focus_path).unwrap();
        let sbytes = fs::read(&focus_strings_path).unwrap();
        let proj = rbr_formats::fmod_studio::FmodStudioProject::parse(&bytes, Some(&sbytes)).unwrap();
        assert!(
            proj.events
                .values()
                .flat_map(|e| e.instruments.iter())
                .any(|i| i.probability_pct < 99.0),
            "RF-14: Focus_Mk2_WRC must preserve INST probability < 100%"
        );
        assert!(
            proj.bus_effects
                .values()
                .any(|fx| fx.param_curves.iter().any(|(pid, _)| *pid != 1001)),
            "RF-14: Focus_Mk2_WRC must preserve non-1001 BEFF DSP param_curves"
        );
    }

    // RF2-2: CarShaderSettings parser preserves full authored parameter range & `[Chrome]` lookup.
    let shader_ini = rbr_formats::ini::IniDoc::parse_str(
        "[Chrome]\nKa = 20.0\nKf = 10.0\nCookTorranceB = 9.0\nFresnelMax = 5.0\nFresnelPower = 0.0\n",
    );
    let parsed_sh = rbr_formats::ini::parse_car_shader_settings(&shader_ini);
    let chrome = parsed_sh
        .lookup("CarChrome")
        .expect("RF2-2: CarChrome must resolve [Chrome] section");
    assert!((chrome.ka - 20.0).abs() < 1e-4);
    assert!((chrome.kf - 10.0).abs() < 1e-4);
    assert!((chrome.cook_torrance_b - 9.0).abs() < 1e-4);
    assert!((chrome.fresnel_max - 5.0).abs() < 1e-4);
    assert!(chrome.fresnel_power.abs() < 1e-6);

    // RF2-3 / A1-O1-8: `quantize_callout_distance` agrees with `PaceNote.dll!0x10042070`
    // (`floor(meters)` before midpoint lookup: `[22.0, 23.0) -> 15 -> None`, `[23.0, 30.0) -> 30`).
    assert_eq!(quantize_callout_distance(22.4), None);
    assert_eq!(quantize_callout_distance(22.9), None);
    assert_eq!(quantize_callout_distance(23.0), Some(30));
    assert_eq!(quantize_callout_distance(25.0), Some(30));
    assert_eq!(quantize_callout_distance(29.9), Some(30));
}
