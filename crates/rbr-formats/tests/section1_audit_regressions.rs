//! Discriminating regression tests for Section 1 (`rbr-formats`) audit findings.
//!
//! Each test targets a concrete robustness defect or binary-fidelity mismatch verified during
//! Phase 5 Section 1 and would fail on `main@b79a5f4` prior to the fix.

use std::path::PathBuf;

use rbr_formats::bnk::FmodBank;
use rbr_formats::col::ColFile;
use rbr_formats::dat::DatArchive;
use rbr_formats::dls::DlsFile;
use rbr_formats::eng::EngSound;
use rbr_formats::fmod_studio::{FmodStudioProject, parse_strings_bank_stdt};
use rbr_formats::fnc::FncFile;
use rbr_formats::ini::{
    IniDoc, InputFilterConfig, parse_input_filter_ini, parse_stage_texture_info,
};
use rbr_formats::lbs::LbsStageGeometry;
use rbr_formats::locale::LocaleStringTable;
use rbr_formats::lsp::LspDocument;
use rbr_formats::profile::DriverProfile;
use rbr_formats::replay::{
    GhoGhostFile, ReplayFrame, ReplayHeader, ReplayRecording, RplControlFrame, RplInputPacket,
    RplInputRecorder, RplReplayFile, StageRecord, StageRecordBook, rbr_crc32, rbr_replay_crc32,
};
use rbr_formats::season::{AiDriverRoster, RepairPartTree, TrackInfoDat};
use rbr_formats::setup::{CarSetupDoc, CarSetupRanges, RangeSpec};
use rbr_formats::sga::{SgaAnimation, SgaTrackData};
use rbr_formats::sgc::SgcScene;
use rbr_formats::sgs::SgsCharacter;
use rbr_formats::xfile::XMesh;

fn game_root() -> Option<PathBuf> {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    p.is_dir().then_some(p)
}

fn push_framed_chunk(out: &mut Vec<u8>, ct: u32, cid: u32, payload: &[u8]) {
    out.extend_from_slice(&12u32.to_le_bytes());
    out.extend_from_slice(&ct.to_le_bytes());
    out.extend_from_slice(&cid.to_le_bytes());
    out.extend_from_slice(&1u32.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
}

#[test]
fn col_rejects_oversized_verts_cycles_duplicate_subchunks_and_zero_vert_leaves() {
    // 1. Oversized vertex count before bounds check (baseline fuzz_col OOM).
    let mut bad_verts = Vec::new();
    bad_verts.extend_from_slice(b"OC7R");
    bad_verts.extend_from_slice(&16u32.to_le_bytes()); // root_offset
    bad_verts.extend_from_slice(&0u32.to_le_bytes()); // sub_count
    bad_verts.extend_from_slice(&0u32.to_le_bytes()); // sub_table_offset
    bad_verts.extend_from_slice(&[4, 3, 0, 0]); // v4, kind=3
    bad_verts.extend_from_slice(&0u32.to_le_bytes()); // tree_path
    bad_verts.extend_from_slice(&0x9a00_0000u32.to_le_bytes()); // huge vert_count
    bad_verts.extend_from_slice(&0x30u32.to_le_bytes()); // vert_offset
    bad_verts.extend_from_slice(&0x30u32.to_le_bytes()); // tree_offset
    bad_verts.extend_from_slice(&[0u8; 20]); // v4 extra header
    assert!(ColFile::parse(&bad_verts).is_err());

    // 2. Duplicate subchunk offset aliasing root.
    let mut dup_sub = Vec::new();
    dup_sub.extend_from_slice(b"OC7R");
    dup_sub.extend_from_slice(&24u32.to_le_bytes()); // root_offset
    dup_sub.extend_from_slice(&2u32.to_le_bytes()); // sub_count
    dup_sub.extend_from_slice(&16u32.to_le_bytes()); // sub_table_offset
    dup_sub.extend_from_slice(&24u32.to_le_bytes()); // aliases root!
    dup_sub.extend_from_slice(&24u32.to_le_bytes());
    dup_sub.extend_from_slice(&[4, 3, 0, 0]);
    dup_sub.extend_from_slice(&[0u8; 40]);
    assert!(ColFile::parse(&dup_sub).is_err());

    // 3. Cyclic BVH node (`left_off = 0` points back to root).
    let mut cyc = Vec::new();
    cyc.extend_from_slice(b"OC7R");
    cyc.extend_from_slice(&16u32.to_le_bytes());
    cyc.extend_from_slice(&0u32.to_le_bytes());
    cyc.extend_from_slice(&0u32.to_le_bytes());
    // Root chunk (kind=1 so stop_mask=0, header=20 bytes)
    cyc.extend_from_slice(&[4, 1, 0, 0]);
    cyc.extend_from_slice(&0u32.to_le_bytes()); // tree_path
    cyc.extend_from_slice(&0u32.to_le_bytes()); // vert_count
    cyc.extend_from_slice(&20u32.to_le_bytes()); // vert_offset
    cyc.extend_from_slice(&20u32.to_le_bytes()); // tree_offset
    // Node 0: internal -> child_off = 32 (nodes 1 & 2)
    cyc.extend_from_slice(&[0u8; 24]);
    cyc.extend_from_slice(&0u32.to_le_bytes()); // tri_count=0
    cyc.extend_from_slice(&32u32.to_le_bytes()); // child_off=32
    // Node 1 (at off 32): internal -> child_off = 32 (self cycle!)
    cyc.extend_from_slice(&[0u8; 24]);
    cyc.extend_from_slice(&0u32.to_le_bytes());
    cyc.extend_from_slice(&32u32.to_le_bytes());
    // Node 2 (at off 64): empty internal
    cyc.extend_from_slice(&[0u8; 32]);
    assert!(ColFile::parse(&cyc).is_err());

    // 4. Leaf referencing vertex indices when `vert_count == 0` must be rejected.
    let mut zero_vert_leaf = Vec::new();
    zero_vert_leaf.extend_from_slice(b"OC7R");
    zero_vert_leaf.extend_from_slice(&16u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&0u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&0u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&[4, 1, 0, 0]);
    zero_vert_leaf.extend_from_slice(&0u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&0u32.to_le_bytes()); // vert_count = 0!
    zero_vert_leaf.extend_from_slice(&20u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&20u32.to_le_bytes());
    // Root leaf node with 1 triangle at rel_off = 32
    zero_vert_leaf.extend_from_slice(&[0u8; 24]);
    zero_vert_leaf.extend_from_slice(&1u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&32u32.to_le_bytes());
    zero_vert_leaf.extend_from_slice(&[0u8; 18]); // 1 triangle (indices 0,0,0)
    assert!(ColFile::parse(&zero_vert_leaf).is_err());
}

#[test]
fn col_v4_separates_wet_only_and_permanent_water_volumes() {
    let mut buf = Vec::new();
    buf.extend_from_slice(b"OC7R");
    buf.extend_from_slice(&16u32.to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    // Root v4 kind=3 chunk header (40 bytes)
    let wet_off: u32 = 40;
    let perm_off: u32 = 40 + 64;
    buf.extend_from_slice(&[4, 3, 0, 0]);
    buf.extend_from_slice(&0u32.to_le_bytes()); // tree_path
    buf.extend_from_slice(&0u32.to_le_bytes()); // vert_count
    buf.extend_from_slice(&(perm_off + 64).to_le_bytes()); // vert_offset
    buf.extend_from_slice(&(perm_off + 64).to_le_bytes()); // tree_offset
    buf.extend_from_slice(&0u32.to_le_bytes()); // wall_off
    buf.extend_from_slice(&1u32.to_le_bytes()); // wet_water_cnt
    buf.extend_from_slice(&wet_off.to_le_bytes());
    buf.extend_from_slice(&1u32.to_le_bytes()); // perm_water_cnt
    buf.extend_from_slice(&perm_off.to_le_bytes());
    // 1 wet quad (z = 10.0)
    for pt in [[0.0f32, 0.0, 10.0, 0.0], [1.0, 0.0, 10.0, 0.0], [1.0, 1.0, 10.0, 0.0], [0.0, 1.0, 10.0, 0.0]] {
        for f in pt {
            buf.extend_from_slice(&f.to_le_bytes());
        }
    }
    // 1 permanent quad (z = 20.0)
    for pt in [[5.0f32, 5.0, 20.0, 0.0], [6.0, 5.0, 20.0, 0.0], [6.0, 6.0, 20.0, 0.0], [5.0, 6.0, 20.0, 0.0]] {
        for f in pt {
            buf.extend_from_slice(&f.to_le_bytes());
        }
    }
    let col = ColFile::parse(&buf).expect("valid v4 col");
    assert_eq!(col.root.wet_water_volumes.len(), 1);
    assert_eq!(col.root.water_volumes.len(), 1);
    assert!((col.root.wet_water_volumes[0].vertices[0][2] - 10.0).abs() < 1e-5);
    assert!((col.root.water_volumes[0].vertices[0][2] - 20.0).abs() < 1e-5);

    if let Some(root) = game_root() {
        let p = root.join("Maps/track-20_O.col");
        if p.is_file() {
            let real = ColFile::parse(&std::fs::read(p).unwrap()).unwrap();
            assert_eq!(real.root.wet_water_volumes.len(), 16);
            assert_eq!(real.root.water_volumes.len(), 9);
        }
    }
}

#[test]
fn dls_spline_reads_xyz_at_offset_plus_4_and_matches_track_10_o() {
    // Synthetic minimal v18 DLS with 1 spline containing 1 44-byte key:
    // dword 0 = knot time (99.0), dwords 1..=3 = XYZ (12.5, -34.25, 56.75).
    let mut buf = Vec::new();
    buf.extend_from_slice(b"MINAATAD");
    buf.extend_from_slice(&18u32.to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    let str_off = 56i32;
    let spline_off = 64i32;
    let sec_offs = [-1i32, spline_off, -1, -1, -1, -1, -1, str_off, -1, -1];
    for o in sec_offs {
        buf.extend_from_slice(&o.to_le_bytes());
    }
    assert_eq!(buf.len(), str_off as usize);
    buf.extend_from_slice(&4u32.to_le_bytes()); // str_pool_len
    buf.extend_from_slice(b"ok\0\0");
    assert_eq!(buf.len(), spline_off as usize);
    buf.extend_from_slice(&1u32.to_le_bytes()); // spline count
    buf.extend_from_slice(&7u32.to_le_bytes()); // group_id
    buf.extend_from_slice(&3u32.to_le_bytes()); // spline_id
    buf.extend_from_slice(&1u32.to_le_bytes()); // key_count
    buf.extend_from_slice(&99.0f32.to_le_bytes()); // dword 0: knot time
    buf.extend_from_slice(&12.5f32.to_le_bytes()); // dword 1: X
    buf.extend_from_slice(&(-34.25f32).to_le_bytes()); // dword 2: Y
    buf.extend_from_slice(&56.75f32.to_le_bytes()); // dword 3: Z
    buf.extend_from_slice(&[0u8; 28]); // tangents + flags

    let dls = DlsFile::parse(&buf).expect("synthetic dls");
    assert_eq!(dls.camera_splines[0].points_phys[0], [12.5, -34.25, 56.75]);

    if let Some(root) = game_root() {
        let p = root.join("Maps/track-10_O.dls");
        if p.is_file() {
            let real = DlsFile::parse(&std::fs::read(p).unwrap()).unwrap();
            let zone = real
                .tv_camera_zones()
                .into_iter()
                .find(|z| z.cam_id == 29823)
                .expect("camera 29823 zone in track-10_O.dls");
            let pt0 = zone.path_points_phys[0];
            assert!(
                (pt0[0] - (-340.93356)).abs() < 1e-3
                    && (pt0[1] - (-205.10805)).abs() < 1e-3
                    && (pt0[2] - (-14.98345)).abs() < 1e-3,
                "expected native +4 spline key (-340.934, -205.108, -14.983), got {pt0:?}"
            );
        }
    }
}

#[test]
fn sga_decodes_framed_xyz_float_and_scale_controllers_and_matches_shipped_clip() {
    // Synthetic SGA with (8, 31) XYZ Linear (0x2e), (11, 24) TCB (0x2a), and (10, 0) Linear Scale (0x2d).
    let mut buf = Vec::new();
    buf.extend_from_slice(rbr_formats::sgc::SGC_MAGIC);

    let build_float_ctrl = |kid: u32, packed: &[u8]| -> Vec<u8> {
        let mut inner = Vec::new();
        inner.extend_from_slice(&0u32.to_le_bytes()); // pre_ort
        inner.extend_from_slice(&0u32.to_le_bytes()); // post_ort
        let klen = match kid {
            0x26 => 24,
            0x2a => 28,
            0x2e => 8,
            _ => 8,
        };
        inner.extend_from_slice(&((packed.len() / klen) as u32).to_le_bytes());
        inner.extend_from_slice(packed);
        let mut out = Vec::new();
        push_framed_chunk(&mut out, 0x0d, kid, &inner);
        out
    };

    // XYZ track: x=10, y=20, z=-30 at t=0.5 (Linear 0x2e)
    let mut xyz_payload = Vec::new();
    for val in [10.0f32, 20.0, -30.0] {
        let mut key = Vec::new();
        key.extend_from_slice(&0.5f32.to_le_bytes());
        key.extend_from_slice(&val.to_le_bytes());
        let child = build_float_ctrl(0x2e, &key);
        push_framed_chunk(&mut xyz_payload, 11, 24, &child);
    }
    let mut xyz_track = Vec::new();
    xyz_track.extend_from_slice(b"Cam::Position\0");
    push_framed_chunk(&mut xyz_track, 8, 31, &xyz_payload);
    push_framed_chunk(&mut buf, 6, 21, &xyz_track);

    // Scale track: (1.5, 2.5, 3.5) at t=0.0 (Linear 0x2d, 32 B/key)
    let mut sc_inner = Vec::new();
    sc_inner.extend_from_slice(&0u32.to_le_bytes());
    sc_inner.extend_from_slice(&0u32.to_le_bytes());
    sc_inner.extend_from_slice(&1u32.to_le_bytes());
    for f in [0.0f32, 1.5, 2.5, 3.5, 0.0, 1.0, 0.0, 0.0] {
        sc_inner.extend_from_slice(&f.to_le_bytes());
    }
    let mut sc_payload = Vec::new();
    push_framed_chunk(&mut sc_payload, 0x0d, 0x2d, &sc_inner);
    let mut sc_track = Vec::new();
    sc_track.extend_from_slice(b"Cam::Scale\0");
    push_framed_chunk(&mut sc_track, 10, 0, &sc_payload);
    push_framed_chunk(&mut buf, 6, 21, &sc_track);

    let anim = SgaAnimation::parse(&buf).expect("synthetic sga");
    match &anim.tracks[0].data {
        SgaTrackData::XyzFloat { x, y, z } => {
            assert_eq!(x.key_kind, 0x2e);
            assert!((x.sample(0.5) - 10.0).abs() < 1e-5);
            assert!((y.sample(0.5) - 20.0).abs() < 1e-5);
            assert!((z.sample(0.5) - (-30.0)).abs() < 1e-5);
        }
        other => panic!("expected XyzFloat, got {other:?}"),
    }
    match &anim.tracks[1].data {
        SgaTrackData::Scale(sc) => {
            assert_eq!(sc.key_kind, 0x2d);
            assert_eq!(sc.keys[0].value, [1.5, 2.5, 3.5]);
        }
        other => panic!("expected Scale, got {other:?}"),
    }

    if let Some(root) = game_root() {
        let p = root.join("SGA/anim2_Ps2_REDBULL_can1a_01.sga");
        if p.is_file() {
            let real = SgaAnimation::parse(&std::fs::read(p).unwrap()).unwrap();
            let pos = real
                .tracks
                .iter()
                .find(|t| t.name == "Camera ROTO::Position")
                .expect("Camera ROTO::Position");
            let SgaTrackData::XyzFloat { x, y, z } = &pos.data else {
                panic!("expected XyzFloat");
            };
            assert!(!x.keys.is_empty() && !y.keys.is_empty() && !z.keys.is_empty());
            assert!((x.keys[0].value - 22.439926).abs() < 1e-3);
            assert!((y.keys[0].value - 111.72249).abs() < 1e-3);
            assert!((z.keys[0].value - (-413.25705)).abs() < 1e-3);

            let scale = real
                .tracks
                .iter()
                .find(|t| t.name == "Camera ROTO::Scale")
                .expect("Camera ROTO::Scale");
            let SgaTrackData::Scale(sc) = &scale.data else {
                panic!("expected Scale");
            };
            assert!(!sc.keys.is_empty());
            assert!((sc.keys[0].value[0] - 1.0).abs() < 1e-4);

            let roll = real
                .tracks
                .iter()
                .find(|t| t.name == "Camera ROTO::Roll")
                .expect("Camera ROTO::Roll");
            let SgaTrackData::Float(fl) = &roll.data else {
                panic!("expected Float");
            };
            assert!(!fl.keys.is_empty());
            assert!(fl.keys[0].value.abs() < 1e-5);
        }
    }
}

#[test]
fn setup_ranges_parse_ngp_bumpstop_bounds_and_guard_non_finite_narrowing() {
    let lsp = r#"
    (("Range"
      DriveOptions ("DriveOptions"
        BumpStopStiffnessMin_NGP 50000
        BumpStopStiffnessMax_NGP 750000
        BumpStopStiffnessStep_NGP 2500
        BumpStopDampingMin_NGP 2000
        BumpStopDampingMax_NGP 75000
        BumpStopDampingStep_NGP 250
        FrontBrakePressureStep 1e308
      )
    ))
    "#;
    let doc = LspDocument::parse_str(lsp).unwrap();
    let ranges = CarSetupRanges::from_lsp(&doc, "tarmac").unwrap();
    assert!((ranges.bumpstop_stiffness_front.max - 750_000.0).abs() < 1e-3);
    assert!((ranges.bumpstop_stiffness_rear.step - 2_500.0).abs() < 1e-3);
    assert!((ranges.bumpstop_damping_bump_front.max - 75_000.0).abs() < 1e-3);
    assert!((ranges.bumpstop_damping_rebound_rear.step - 250.0).abs() < 1e-3);
    // Overflowing `1e308` -> `f32::INFINITY` must fall back to finite default step.
    assert!(ranges.front_brake_pressure.step.is_finite());

    let mut setup = CarSetupDoc {
        bumpstop_stiffness_front_ngp: Some(650_000.0),
        ..Default::default()
    };
    setup.clamp_to_ranges(&ranges);
    assert_eq!(setup.bumpstop_stiffness_front_ngp, Some(650_000.0));

    // Infinite step or NaN input must never yield NaN.
    let bad = RangeSpec::new(0.0, 100.0, f32::INFINITY);
    assert!(bad.clamp_and_snap(0.0).is_finite());
    assert!(bad.clamp_and_snap(f32::NAN).is_finite());
    assert!(bad.nudge(f32::NAN, 1).is_finite());

    if let Some(root) = game_root() {
        let p = root.join("Physics/Abarth Grande Punto S2000/r_tarmac.lsp");
        if p.is_file() {
            let real_doc = LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
            let real_ranges = CarSetupRanges::from_lsp(&real_doc, "tarmac").unwrap();
            assert!((real_ranges.bumpstop_stiffness_front.max - 750_000.0).abs() < 1e-3);
            assert!((real_ranges.bumpstop_stiffness_front.step - 2_500.0).abs() < 1e-3);
            assert!((real_ranges.bumpstop_damping_bump_front.max - 75_000.0).abs() < 1e-3);
            assert!((real_ranges.bumpstop_damping_bump_front.step - 250.0).abs() < 1e-3);
            let mut s = CarSetupDoc {
                bumpstop_stiffness_front_ngp: Some(650_000.0),
                ..Default::default()
            };
            s.clamp_to_ranges(&real_ranges);
            assert_eq!(s.bumpstop_stiffness_front_ngp, Some(650_000.0));
        }
    }
}

#[test]
fn ini_rejects_nan_caps_stage_textures_and_matches_native_input_filter_defaults() {
    let doc = IniDoc::parse_str(
        r#"
[TextureInfo]
NumTextures = 3
Texture0 = road.dds
Texture00 = alias.dds
Texture2 = grass.dds
NumShadowTextures = 999999999
ShadowTexture0 = shadow.dds
ShadowTexture00 = bad_shadow.dds

[STEER::BUTTON_DIGITAL]
MaxSpeedFade = NaN
"#,
    );
    let tex = parse_stage_texture_info(&doc);
    assert_eq!(tex.textures, vec!["road.dds", "grass.dds"]);
    assert_eq!(tex.shadow_textures, vec!["shadow.dds"]);

    let huge_doc = IniDoc::parse_str(
        "[TextureInfo]\nNumTextures = 1000000000\nTexture0 = road.dds\nTexture2 = grass.dds\n",
    );
    assert_eq!(
        parse_stage_texture_info(&huge_doc).textures,
        vec!["road.dds", "grass.dds"]
    );

    assert!(doc.section("STEER::BUTTON_DIGITAL").unwrap().get_f32("MaxSpeedFade").is_none());

    // Absent `[STEER::AXIS]` keys default Active=true, Parabolic=true (`RBR!0x0048b310`).
    let empty_cfg = parse_input_filter_ini(&IniDoc::parse_str(""));
    assert!(empty_cfg.steer_axis.active);
    assert!(empty_cfg.steer_axis.parabolic);
    assert!(InputFilterConfig::default().steer_axis.active);

    // Non-finite `MaxSpeedFade` ignored -> falls back cleanly, step output is always finite.
    let nan_cfg = parse_input_filter_ini(&doc);
    assert!(nan_cfg.steer_digital.max_speed_fade.is_finite());
    assert!(nan_cfg.steer_digital.step(f32::NAN, 0.0, 30.0, 0.016).is_finite());

    // Equal nonzero `raw == prev` with explicitly active channel + speed fade must short-circuit
    // BEFORE curvature and speed fade (`RBR!0x0048af90`).
    let mut active_fade = empty_cfg.steer_digital;
    active_fade.active = true;
    active_fade.rise_rate = 5.0;
    active_fade.fall_rate = 5.0;
    active_fade.max_speed_fade = 0.5;
    active_fade.max_speed_fade_speed = 27.0;
    let held = active_fade.step(1.0, 1.0, 27.0, 0.1);
    assert!(
        (held - 1.0).abs() < 1e-6,
        "equal raw==prev on active channel should return 1.0 before speed-fade, got {held}"
    );
}

#[test]
fn lsp_handles_form_feed_block_comment_utf8_and_depth_limit() {
    // Form-feed (0x0C) and vertical tab (0x0B) previously caused an infinite loop -> OOM.
    let ff = LspDocument::parse_str("(a\x0cb\x0bc) /* unterminated comment").unwrap();
    assert_eq!(ff.node_count(), 4);

    // UTF-8 string in `parse_str` and Latin-1 string in `parse_bytes` must not double-encode.
    let u = LspDocument::parse_str(r#"("Café")"#).unwrap();
    assert_eq!(u.roots[0].as_list().unwrap()[0].as_str(), Some("Café"));
    let l = LspDocument::parse_bytes(b"(\"Caf\xe9\")").unwrap();
    assert_eq!(l.roots[0].as_list().unwrap()[0].as_str(), Some("Café"));

    // Deep nesting beyond MAX_LSP_DEPTH must return Syntax error cleanly.
    let deep = format!("{}{}", "(".repeat(300), ")".repeat(300));
    assert!(LspDocument::parse_str(&deep).is_err());

    // Iterative `def_entries()` must preserve exact recursive pre-order DFS (nested child before
    // later sibling `DefManager`).
    let order_doc = LspDocument::parse_str(
        "( (DefManager ((Car (Common InverseMass 0.001)))) DefManager ((Car (Common InverseMass 0.002))) )",
    )
    .unwrap();
    let masses: Vec<f64> = order_doc
        .def_entries()
        .iter()
        .filter_map(|d| d.field_f64("InverseMass"))
        .collect();
    assert_eq!(masses, vec![0.001, 0.002]);
}

#[test]
fn fmod_stdt_cyclic_and_diamond_dag_terminate_cleanly() {
    // Build minimal RIFF/FEV -> LIST/PROJ -> STDT with a cyclic node 0 -> child 0
    // and verify it returns quickly without stack overflow.
    let mut stdt = Vec::new();
    stdt.extend_from_slice(&1u32.to_le_bytes()); // ver = 1
    // Packed fixed array: 3 nodes, stride 8
    stdt.extend_from_slice(&((3u16 << 1) | 1).to_le_bytes());
    stdt.extend_from_slice(&8u16.to_le_bytes());
    // Node 0: str_off=0, child=0 (self-cycle + children 0,1,2), num_children=3
    stdt.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, 3]);
    // Node 1: diamond child pointing to node 2 twice
    stdt.extend_from_slice(&[0, 0, 0, 0, 2, 0, 0, 1]);
    // Node 2: leaf guid 0
    stdt.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, 0]);
    // GUID array: 1 guid, stride 16
    stdt.extend_from_slice(&((1u16 << 1) | 1).to_le_bytes());
    stdt.extend_from_slice(&16u16.to_le_bytes());
    stdt.extend_from_slice(&[1u8; 16]);
    // String pool header + string
    stdt.extend_from_slice(&[0, 0]);
    stdt.extend_from_slice(b"event:/test\0");

    let mut proj = Vec::new();
    proj.extend_from_slice(b"PROJ");
    proj.extend_from_slice(b"STDT");
    proj.extend_from_slice(&(stdt.len() as u32).to_le_bytes());
    proj.extend_from_slice(&stdt);

    let mut riff = Vec::new();
    riff.extend_from_slice(b"RIFF");
    riff.extend_from_slice(&((4 + 8 + proj.len()) as u32).to_le_bytes());
    riff.extend_from_slice(b"FEV ");
    riff.extend_from_slice(b"LIST");
    riff.extend_from_slice(&(proj.len() as u32).to_le_bytes());
    riff.extend_from_slice(&proj);

    let parsed = parse_strings_bank_stdt(&riff).expect("cyclic STDT terminates safely");
    assert_eq!(parsed.len(), 1);

    // Declared RIFF size == 4 (empty RIFF) must NOT read LIST[PROJ]/STDT past the RIFF boundary.
    let mut fenced_riff = riff.clone();
    fenced_riff[4..8].copy_from_slice(&4u32.to_le_bytes());
    assert!(parse_strings_bank_stdt(&fenced_riff).unwrap().is_empty());

    // Corpus check: preserve `loop_count == 2` on `i20_WRC_2021.bank` (`event:/engine_ext`)
    // and confirm RIFF framing hides PROJ when RIFF extent is truncated to 4 bytes.
    if let Some(root) = game_root() {
        let bank_p = root.join("AudioFMOD/i20_WRC_2021.bank");
        let str_p = root.join("AudioFMOD/i20_WRC_2021.strings.bank");
        if bank_p.is_file() && str_p.is_file() {
            let bank_bytes = std::fs::read(bank_p).unwrap();
            let str_bytes = std::fs::read(str_p).unwrap();
            let proj = FmodStudioProject::parse(&bank_bytes, Some(&str_bytes)).unwrap();
            let has_loop_2 = proj
                .events
                .values()
                .flat_map(|ev| ev.instruments.iter())
                .any(|inst| inst.loop_count == 2);
            assert!(has_loop_2, "i20_WRC_2021.bank should preserve loop_count == 2");

            let mut empty_bank = bank_bytes;
            empty_bank[4..8].copy_from_slice(&4u32.to_le_bytes());
            assert!(FmodStudioProject::parse(&empty_bank, Some(&str_bytes)).is_err());
        }
    }
}

#[test]
fn bnk_fences_riff_snd_and_shdr_sections() {
    // 1. Valid 1-sample PCM16 FSB5 inside `SND `, whose `data_size` spills past the `SND ` chunk
    //    into a following `JUNK` chunk. Unfenced parsing would read into `JUNK` and return `Ok`.
    let mut spill_fsb = Vec::new();
    spill_fsb.extend_from_slice(b"FSB5");
    spill_fsb.extend_from_slice(&1u32.to_le_bytes()); // version 1
    spill_fsb.extend_from_slice(&1u32.to_le_bytes()); // num_samples = 1
    spill_fsb.extend_from_slice(&8u32.to_le_bytes()); // shdr_size = 8
    spill_fsb.extend_from_slice(&0u32.to_le_bytes()); // name_size = 0
    spill_fsb.extend_from_slice(&64u32.to_le_bytes()); // data_size = 64 (exceeds SND payload!)
    spill_fsb.extend_from_slice(&2u32.to_le_bytes()); // mode = PCM16
    spill_fsb.resize(60, 0);
    // 1 sample header (8 bytes): freq_idx=8 (44.1 kHz, bits 1..=4), samples=32 (bits 34..64)
    let hdr_word: u64 = (8u64 << 1) | (32u64 << 34);
    spill_fsb.extend_from_slice(&hdr_word.to_le_bytes());
    // Only 8 bytes of data inside SND (56 bytes short — spilled into following JUNK chunk!).
    spill_fsb.extend_from_slice(&[0u8; 8]);

    let mut spill_bank = Vec::new();
    let junk_len = 128u32;
    let riff_body = 4 + (8 + spill_fsb.len() as u32) + (8 + junk_len);
    spill_bank.extend_from_slice(b"RIFF");
    spill_bank.extend_from_slice(&riff_body.to_le_bytes());
    spill_bank.extend_from_slice(b"FEV ");
    spill_bank.extend_from_slice(b"SND ");
    spill_bank.extend_from_slice(&(spill_fsb.len() as u32).to_le_bytes());
    spill_bank.extend_from_slice(&spill_fsb);
    spill_bank.extend_from_slice(b"JUNK");
    spill_bank.extend_from_slice(&junk_len.to_le_bytes());
    spill_bank.extend_from_slice(&vec![0u8; junk_len as usize]);
    assert!(FmodBank::parse(&spill_bank).is_err());

    // 2. Valid 0-sample FSB5 inside SND, but RIFF header declares extent past EOF.
    let mut ok_fsb = Vec::new();
    ok_fsb.extend_from_slice(b"FSB5");
    ok_fsb.extend_from_slice(&1u32.to_le_bytes());
    ok_fsb.resize(60, 0);
    let mut bad_riff = Vec::new();
    bad_riff.extend_from_slice(b"RIFF");
    bad_riff.extend_from_slice(&999_999u32.to_le_bytes()); // exceeds file length!
    bad_riff.extend_from_slice(b"FEV ");
    bad_riff.extend_from_slice(b"SND ");
    bad_riff.extend_from_slice(&(ok_fsb.len() as u32).to_le_bytes());
    bad_riff.extend_from_slice(&ok_fsb);
    assert!(FmodBank::parse(&bad_riff).is_err());
}

#[test]
fn replay_rpl_gho_ghc_rbrrpl_and_records_enforce_consistency_and_utf8() {
    // 1. RPL v8 round-trip, PTSC framing, 6 trailer DWORDs, checksum validation, frame reconciliation.
    let mut rec = RplInputRecorder::new();
    rec.push_frame(RplControlFrame { throttle: 1.0, ..Default::default() }, [0.0; 3]);
    rec.push_frame(RplControlFrame { throttle: 1.0, ..Default::default() }, [1.0, 0.0, 0.0]);
    let mut rpl = rec.finish(
        "Test",
        41,
        0,
        0,
        0,
        100,
        Some("((\"CarSetup\" Car (\"Car\" MaxSteeringLock 0.75)))".to_string()),
    );
    // Dry road materials (native `+0x38` = 0) with wet-only `.col` water active must round-trip
    // via tagged `RBRX` trailer without clobbering native `+0x40` (`metadata_words[5]`, e.g. 15.0).
    rpl.metadata_words[5] = 15.0f32.to_bits();
    rpl.set_wet_water_override(true);
    let mut bytes = rpl.encode_v8();
    assert!(bytes.windows(4).any(|w| w == b"PTSC"));
    assert!(bytes.ends_with(&[b'R', b'B', b'R', b'X', 1, 0, 0, 0, 3, 0, 0, 0]));
    let parsed = RplReplayFile::parse(&bytes).expect("valid v8 rpl");
    assert_eq!(parsed.total_frames, 2);
    assert_eq!(parsed.condition_name(), "dry");
    assert!(parsed.wet_water_active());
    assert_eq!(parsed.metadata_words[5], 15.0f32.to_bits());
    assert!(parsed.embedded_setup_lsp.is_some());

    // Native stock presets (`RBR!0x00499bae -> 0x0049975a`):
    // - stage 22 preset: `+0x24 = 3`, `+0x38 = 2` (Wet), `+0x40 = 20.0f32` -> wet & wet-water on.
    // - stage 33 preset: `+0x24 = 1`, `+0x38 = 0` (Dry), `+0x40 = 20.0f32` -> dry & wet-water off.
    let mut stage22 = rec.finish("Stage22Wet", 22, 0, 3, 0, 100, None);
    stage22.set_wetness_mode(2);
    stage22.metadata_words[5] = 20.0f32.to_bits();
    let p22 = RplReplayFile::parse(&stage22.encode_v8()).expect("stage 22 native preset");
    assert_eq!(p22.condition_name(), "wet");
    assert!(p22.wet_water_active());
    assert_eq!(p22.metadata_words[5], 20.0f32.to_bits());

    let mut stage33 = rec.finish("Stage33Dry", 33, 0, 1, 0, 100, None);
    stage33.set_wetness_mode(0);
    stage33.metadata_words[5] = 20.0f32.to_bits();
    let p33 = RplReplayFile::parse(&stage33.encode_v8()).expect("stage 33 native preset");
    assert_eq!(p33.condition_name(), "dry");
    assert!(!p33.wet_water_active());
    assert_eq!(p33.metadata_words[5], 20.0f32.to_bits());

    // Damp road materials (`+0x38 = 1`) with wet-only water inactive.
    let mut damp_rpl = rec.finish("DampTest", 20, 0, 0, 0, 100, None);
    damp_rpl.set_wetness_mode(1);
    let parsed_damp = RplReplayFile::parse(&damp_rpl.encode_v8()).expect("valid damp v8 rpl");
    assert_eq!(parsed_damp.condition_name(), "damp");
    assert!(!parsed_damp.wet_water_active());

    // Flip a payload byte -> v8 CRC mismatch must fail.
    let mut bad_crc = bytes.clone();
    bad_crc[12] ^= 0x55;
    assert!(RplReplayFile::parse(&bad_crc).is_err());

    // Mismatched total_frames vs packet sum (even with valid retail CRC) must fail on total_frames.
    bytes[72..76].copy_from_slice(&999u32.to_le_bytes());
    let new_crc = rbr_replay_crc32(&bytes[4..]);
    bytes[0..4].copy_from_slice(&new_crc.to_le_bytes());
    let frame_err = RplReplayFile::parse(&bytes).expect_err("mismatched total_frames must fail");
    assert!(
        frame_err.to_string().contains("total_frames"),
        "expected total_frames error, got: {frame_err}"
    );

    // Saturating expanded_frame_count never panics on overflow.
    let huge = RplReplayFile {
        packets: vec![
            RplInputPacket {
                repeat_count: u16::MAX,
                state_crc8: 0,
                inputs: [0; 9],
            };
            70_000
        ],
        ..parsed
    };
    assert_eq!(huge.expanded_frame_count(), u32::MAX);

    // 2. GHO truncated record rejected; GHC bad CRC rejected; valid GHC accepted.
    let mut trunc_gho = Vec::new();
    trunc_gho.extend_from_slice(b"SOHGRACT");
    trunc_gho.extend_from_slice(&10u32.to_le_bytes()); // stage
    trunc_gho.extend_from_slice(&0u16.to_le_bytes()); // car
    trunc_gho.extend_from_slice(&2u16.to_le_bytes()); // ver
    trunc_gho.extend_from_slice(&10u32.to_le_bytes()); // payload_len = 10
    trunc_gho.extend_from_slice(&[0xFFu8; 12]);
    // Record header: rec_type = 2 (20 B each), count = 1, but only 6 bytes remain!
    trunc_gho.extend_from_slice(&((1u32 << 16) | 2u32).to_le_bytes());
    trunc_gho.extend_from_slice(&[0u8; 6]);
    assert!(GhoGhostFile::parse(&trunc_gho).is_err());

    let mut ghc = vec![0u8; 56];
    let body_len = 48u32;
    ghc[4..8].copy_from_slice(&body_len.to_le_bytes());
    ghc[8..12].copy_from_slice(&0x4748_5354u32.to_le_bytes());
    let crc = rbr_crc32(&ghc[8..]);
    ghc[0..4].copy_from_slice(&crc.to_le_bytes());
    assert!(GhoGhostFile::parse(&ghc).is_ok());
    ghc[0] ^= 0xFF;
    assert!(GhoGhostFile::parse(&ghc).is_err());

    // 3. `.rbrrpl` and `records.ini` preserve UTF-8 paths and reject non-monotonic/NaN timestamps.
    let rec_utf8 = ReplayRecording {
        header: ReplayHeader {
            stage_spec: "RX_CONTENT/Tracks/Côte_d_Azur_Épreuve".to_string(),
            car_path: "Cars/Škoda_Fabia/fabia.sgc".to_string(),
            physics_pack: "Škoda".to_string(),
            stage_time_s: 10.0,
            penalties_s: 0.0,
            sample_hz: 30.0,
            stage_condition: None,
            stage_wear: None,
        },
        frames: vec![
            ReplayFrame {
                time_s: 0.0,
                car_origin_phys: [0.0; 3],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 0.0,
                engine_rpm: 1000.0,
                gear_idx: 1,
                surface_id: 0,
                flags: 0,
                throttle: 0.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            },
            ReplayFrame {
                time_s: 1.0,
                car_origin_phys: [1.0, 0.0, 0.0],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 20.0,
                engine_rpm: 2000.0,
                gear_idx: 2,
                surface_id: 0,
                flags: 0,
                throttle: 1.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [1.0; 4],
                wheel_jounce: [0.0; 4],
            },
        ],
    };
    let parsed_utf8 = ReplayRecording::parse(&rec_utf8.encode()).unwrap();
    assert_eq!(parsed_utf8.header.stage_spec, rec_utf8.header.stage_spec);
    assert_eq!(parsed_utf8.header.car_path, rec_utf8.header.car_path);

    let mut bad_order = rec_utf8.clone();
    bad_order.frames[0].time_s = 2.0;
    bad_order.frames[1].time_s = 1.0;
    assert!(ReplayRecording::parse(&bad_order.encode()).is_err());

    let tmp_dir = std::env::temp_dir().join(format!("rbr_s1_test_{}", std::process::id()));
    let rec_path = tmp_dir.join("records.ini");
    let mut book = StageRecordBook::default();
    book.submit(StageRecord {
        stage_spec: "RX_CONTENT/Tracks/Côte_d_Azur".to_string(),
        best_time_s: 91.5,
        split1_s: Some(30.0),
        split2_s: None,
        car_name: "Škoda Fabia".to_string(),
        replay_path: Some("saves/Côte.rbrrpl".to_string()),
    });
    book.submit(StageRecord {
        stage_spec: "Tracks/Stage] Sprint".to_string(),
        best_time_s: 64.25,
        split1_s: None,
        split2_s: None,
        car_name: "Car; \"Special\"".to_string(),
        replay_path: Some("  saves/a;b\".rbrrpl  ".to_string()),
    });
    book.submit(StageRecord {
        stage_spec: "  Tracks/Padded;Spec  ".to_string(),
        best_time_s: 55.0,
        split1_s: None,
        split2_s: None,
        car_name: "Impreza".to_string(),
        replay_path: None,
    });
    // Escaped-header collision & ASCII case-folding collision must never merge or lose a PB.
    book.submit(StageRecord {
        stage_spec: "RX_CONTENT/Tracks/Ridge;Sprint".to_string(),
        best_time_s: 59.0,
        split1_s: None,
        split2_s: None,
        car_name: "Car A".to_string(),
        replay_path: None,
    });
    book.submit(StageRecord {
        stage_spec: "RX_CONTENT/Tracks/Ridge_Sprint#80ce9635".to_string(),
        best_time_s: 71.0,
        split1_s: None,
        split2_s: None,
        car_name: "Car B".to_string(),
        replay_path: None,
    });
    book.submit(StageRecord {
        stage_spec: "Maps/CaseStage".to_string(),
        best_time_s: 42.0,
        split1_s: None,
        split2_s: None,
        car_name: "Upper".to_string(),
        replay_path: None,
    });
    book.submit(StageRecord {
        stage_spec: "maps/casestage".to_string(),
        best_time_s: 43.0,
        split1_s: None,
        split2_s: None,
        car_name: "Lower".to_string(),
        replay_path: None,
    });
    book.save(&rec_path).unwrap();
    let loaded_book = StageRecordBook::load(&rec_path);
    let loaded = loaded_book
        .get("RX_CONTENT/Tracks/Côte_d_Azur")
        .expect("UTF-8 stage_spec must round-trip in records.ini");
    assert_eq!(loaded.car_name, "Škoda Fabia");
    let bracket_rec = loaded_book
        .get("Tracks/Stage] Sprint")
        .expect("stage_spec containing ']' must round-trip in records.ini");
    assert!((bracket_rec.best_time_s - 64.25).abs() < 1e-3);
    assert_eq!(bracket_rec.car_name, "Car; \"Special\"");
    assert_eq!(
        bracket_rec.replay_path.as_deref(),
        Some("  saves/a;b\".rbrrpl  ")
    );
    assert!(loaded_book.get("  Tracks/Padded;Spec  ").is_some());
    let ridge_semi = loaded_book
        .get("RX_CONTENT/Tracks/Ridge;Sprint")
        .expect("Ridge;Sprint preserved");
    let ridge_hash = loaded_book
        .get("RX_CONTENT/Tracks/Ridge_Sprint#80ce9635")
        .expect("Ridge_Sprint#80ce9635 preserved");
    assert_eq!(ridge_semi.car_name, "Car A");
    assert!((ridge_semi.best_time_s - 59.0).abs() < 1e-3);
    assert_eq!(ridge_hash.car_name, "Car B");
    assert!((ridge_hash.best_time_s - 71.0).abs() < 1e-3);
    assert_eq!(loaded_book.get("Maps/CaseStage").unwrap().car_name, "Upper");
    assert_eq!(loaded_book.get("maps/casestage").unwrap().car_name, "Lower");
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn xfile_rejects_truncated_and_oob_and_rebases_multi_mesh() {
    let push_name = |b: &mut Vec<u8>, s: &str| {
        b.extend_from_slice(&1u16.to_le_bytes());
        b.extend_from_slice(&(s.len() as u32).to_le_bytes());
        b.extend_from_slice(s.as_bytes());
    };
    let push_int_list = |b: &mut Vec<u8>, vals: &[u32]| {
        b.extend_from_slice(&6u16.to_le_bytes());
        b.extend_from_slice(&(vals.len() as u32).to_le_bytes());
        for &v in vals {
            b.extend_from_slice(&v.to_le_bytes());
        }
    };
    let push_float_list = |b: &mut Vec<u8>, vals: &[f32]| {
        b.extend_from_slice(&7u16.to_le_bytes());
        b.extend_from_slice(&(vals.len() as u32).to_le_bytes());
        for &v in vals {
            b.extend_from_slice(&v.to_le_bytes());
        }
    };

    // 1. Oversized n_verts on tiny stream must error cleanly (no OOM, no zero-fill).
    let mut bad = b"xof 0303bin 0032".to_vec();
    push_name(&mut bad, "Mesh");
    bad.extend_from_slice(&10u16.to_le_bytes()); // {
    push_int_list(&mut bad, &[300_000_000]);
    bad.extend_from_slice(&11u16.to_le_bytes()); // }
    assert!(XMesh::parse(&bad).is_err());

    // 2. Two-mesh .x file must rebase second mesh's vertex/material indices & keep first mesh's tri_materials.
    let mut two = b"xof 0303bin 0032".to_vec();
    for m_off in [0.0f32, 10.0f32] {
        push_name(&mut two, "Mesh");
        two.extend_from_slice(&10u16.to_le_bytes()); // {
        push_int_list(&mut two, &[3]);
        push_float_list(
            &mut two,
            &[m_off, 0.0, 0.0, m_off + 1.0, 0.0, 0.0, m_off, 1.0, 0.0],
        );
        push_int_list(&mut two, &[1, 3, 0, 1, 2]);
        push_name(&mut two, "MeshMaterialList");
        two.extend_from_slice(&10u16.to_le_bytes());
        push_int_list(&mut two, &[1, 1, 0]);
        push_name(&mut two, "Material");
        two.extend_from_slice(&10u16.to_le_bytes());
        push_float_list(&mut two, &[1.0; 11]);
        two.extend_from_slice(&11u16.to_le_bytes()); // } Material
        two.extend_from_slice(&11u16.to_le_bytes()); // } MeshMaterialList
        two.extend_from_slice(&11u16.to_le_bytes()); // } Mesh
    }
    let mesh = XMesh::parse(&two).expect("two-mesh xfile parses cleanly");
    assert_eq!(mesh.positions.len(), 6);
    assert_eq!(mesh.triangles, vec![[0, 1, 2], [3, 4, 5]]);
    assert_eq!(mesh.tri_materials, vec![0, 1]);

    // 3. Single mesh with two TEXCOORD>=1 declarations in DeclData must preserve each UV channel
    //    separately (`uv1` = TEXCOORD1, `uv2` = TEXCOORD2; 3 entries each, never concatenated to 6).
    let mut dual_uv1 = b"xof 0303bin 0032".to_vec();
    push_name(&mut dual_uv1, "Mesh");
    dual_uv1.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut dual_uv1, &[3]);
    push_float_list(&mut dual_uv1, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    push_int_list(&mut dual_uv1, &[1, 3, 0, 1, 2]);
    push_name(&mut dual_uv1, "DeclData");
    dual_uv1.extend_from_slice(&10u16.to_le_bytes());
    // 2 FLOAT2 TEXCOORD elements: index 1 (0.25, 0.5) and index 2 (0.75, 1.0)
    push_int_list(&mut dual_uv1, &[2, 1, 0, 5, 1, 1, 0, 5, 2, 12]);
    let dwords: Vec<u32> = [0.25f32, 0.5, 0.75, 1.0]
        .iter()
        .cycle()
        .take(12)
        .map(|f| f.to_bits())
        .collect();
    push_int_list(&mut dual_uv1, &dwords);
    dual_uv1.extend_from_slice(&11u16.to_le_bytes()); // } DeclData
    dual_uv1.extend_from_slice(&11u16.to_le_bytes()); // } Mesh
    let parsed_uv1 = XMesh::parse(&dual_uv1).expect("dual TEXCOORD DeclData");
    assert_eq!(parsed_uv1.uv1, vec![[0.25, 0.5]; 3]);
    assert_eq!(parsed_uv1.uv2, vec![[0.75, 1.0]; 3]);

    // 4. Multi-mesh where only mesh 2 has MeshTextureCoords and MeshNormals must pad mesh 1's
    //    vertex/triangle slots so mesh 2's attributes align with mesh 2's indices.
    let mut partial = b"xof 0303bin 0032".to_vec();
    // Mesh 1 (no UVs, no normals)
    push_name(&mut partial, "Mesh");
    partial.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut partial, &[3]);
    push_float_list(&mut partial, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    push_int_list(&mut partial, &[1, 3, 0, 1, 2]);
    partial.extend_from_slice(&11u16.to_le_bytes());
    // Mesh 2 (has UVs and normals)
    push_name(&mut partial, "Mesh");
    partial.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut partial, &[3]);
    push_float_list(&mut partial, &[10.0, 0.0, 0.0, 11.0, 0.0, 0.0, 10.0, 1.0, 0.0]);
    push_int_list(&mut partial, &[1, 3, 0, 1, 2]);
    push_name(&mut partial, "MeshTextureCoords");
    partial.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut partial, &[3]);
    push_float_list(&mut partial, &[0.25, 0.5, 0.25, 0.5, 0.25, 0.5]);
    partial.extend_from_slice(&11u16.to_le_bytes());
    push_name(&mut partial, "MeshNormals");
    partial.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut partial, &[1]);
    push_float_list(&mut partial, &[0.0, 0.0, 1.0]);
    push_int_list(&mut partial, &[1, 3, 0, 0, 0]);
    partial.extend_from_slice(&11u16.to_le_bytes());
    partial.extend_from_slice(&11u16.to_le_bytes());
    let parsed_partial = XMesh::parse(&partial).expect("partial attribute multi-mesh");
    assert_eq!(parsed_partial.uv0.len(), 6);
    assert_eq!(parsed_partial.uv0[0], [0.0, 0.0]);
    assert_eq!(parsed_partial.uv0[3], [0.25, 0.5]);
    assert_eq!(parsed_partial.tri_normal_indices.len(), 2);
    assert_eq!(parsed_partial.tri_normal_indices[1], [1, 1, 1]);

    // 5. Multi-mesh where mesh 1 has uv0+normals and mesh 2 has FVFData uv1 + no normals:
    //    mesh 1's uv1 padding must copy mesh 1's uv0 (not [0,0]), and mesh 2's triangle must get
    //    a dedicated up-normal index rather than falling through to mesh 1's normals.
    let mut mixed = b"xof 0303bin 0032".to_vec();
    push_name(&mut mixed, "Mesh");
    mixed.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut mixed, &[3]);
    push_float_list(&mut mixed, &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    push_int_list(&mut mixed, &[1, 3, 0, 1, 2]);
    push_name(&mut mixed, "MeshTextureCoords");
    mixed.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut mixed, &[3]);
    push_float_list(&mut mixed, &[0.4, 0.6, 0.4, 0.6, 0.4, 0.6]);
    mixed.extend_from_slice(&11u16.to_le_bytes());
    push_name(&mut mixed, "MeshNormals");
    mixed.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut mixed, &[1]);
    push_float_list(&mut mixed, &[1.0, 0.0, 0.0]);
    push_int_list(&mut mixed, &[1, 3, 0, 0, 0]);
    mixed.extend_from_slice(&11u16.to_le_bytes());
    mixed.extend_from_slice(&11u16.to_le_bytes()); // } Mesh 1
    push_name(&mut mixed, "Mesh");
    mixed.extend_from_slice(&10u16.to_le_bytes());
    push_int_list(&mut mixed, &[3]);
    push_float_list(&mut mixed, &[5.0, 0.0, 0.0, 6.0, 0.0, 0.0, 5.0, 1.0, 0.0]);
    push_int_list(&mut mixed, &[1, 3, 0, 1, 2]);
    push_name(&mut mixed, "FVFData");
    mixed.extend_from_slice(&10u16.to_le_bytes());
    let fvf_dwords: Vec<u32> = [0.8f32, 0.9]
        .iter()
        .cycle()
        .take(6)
        .map(|f| f.to_bits())
        .collect();
    push_int_list(&mut mixed, &[0x102, 6]);
    push_int_list(&mut mixed, &fvf_dwords);
    mixed.extend_from_slice(&11u16.to_le_bytes()); // } FVFData
    mixed.extend_from_slice(&11u16.to_le_bytes()); // } Mesh 2
    let parsed_mixed = XMesh::parse(&mixed).expect("mixed default attributes");
    assert_eq!(parsed_mixed.uv1.len(), 6);
    assert_eq!(parsed_mixed.uv1[0], [0.4, 0.6]);
    assert_eq!(parsed_mixed.uv1[3], [0.8, 0.9]);
    assert_eq!(parsed_mixed.tri_normal_indices.len(), 2);
    let m2_norm_idx = parsed_mixed.tri_normal_indices[1][0] as usize;
    assert_eq!(parsed_mixed.normals[m2_norm_idx], [0.0, 1.0, 0.0]);
}

#[test]
fn dat_lbs_sgs_sgc_fnc_eng_locale_season_and_profile_regressions() {
    // DAT: unsatisfied child_count at EOF must fail.
    let mut bad_dat = Vec::new();
    bad_dat.extend_from_slice(b"CHELALIC");
    bad_dat.extend_from_slice(&1u32.to_le_bytes()); // node_count = 1
    bad_dat.extend_from_slice(&(16 + 24u32).to_le_bytes()); // data_start
    bad_dat.extend_from_slice(&0u32.to_le_bytes()); // rel_off
    bad_dat.extend_from_slice(&0u32.to_le_bytes()); // size = 0
    bad_dat.extend_from_slice(&0u32.to_le_bytes()); // parent
    bad_dat.extend_from_slice(&5u32.to_le_bytes()); // child_count = 5 (unsatisfied!)
    bad_dat.extend_from_slice(&4u32.to_le_bytes()); // name_len
    bad_dat.extend_from_slice(b"dir\0");
    assert!(DatArchive::parse(&bad_dat).is_err());

    // FNC: zero texture name_stride with tex_count > 0 must fail.
    let mut bad_fnc = Vec::new();
    bad_fnc.extend_from_slice(&2u32.to_le_bytes());
    bad_fnc.extend_from_slice(&1u32.to_le_bytes()); // 1 fence
    bad_fnc.extend_from_slice(&0u32.to_le_bytes()); // 0 posts
    bad_fnc.extend_from_slice(&[0u8; 40]); // attrs + bbox
    bad_fnc.extend_from_slice(&100u32.to_le_bytes()); // tex_count = 100
    bad_fnc.extend_from_slice(&0u32.to_le_bytes()); // stride = 0!
    assert!(FncFile::parse(&bad_fnc).is_err());

    // ENG: huge band part total on tiny buffer must fail before reserving.
    let mut bad_eng = Vec::new();
    bad_eng.extend_from_slice(b"ENGI");
    bad_eng.extend_from_slice(&0x101u32.to_le_bytes());
    bad_eng.extend_from_slice(&1u32.to_le_bytes());
    bad_eng.extend_from_slice(&0x1000_0000u32.to_le_bytes());
    assert!(EngSound::parse(&bad_eng).is_err());

    // LOCALE: oversized count before remaining check must fail.
    let mut bad_loc = Vec::new();
    bad_loc.extend_from_slice(&0x4c4f_4346u32.to_le_bytes());
    bad_loc.extend_from_slice(&100_000u32.to_le_bytes());
    assert!(LocaleStringTable::parse(&bad_loc).is_err());

    // TrackInfoDat: bad CRC must fail.
    let mut bad_ti = Vec::new();
    bad_ti.extend_from_slice(&0xDEAD_BEEFu32.to_le_bytes());
    bad_ti.extend_from_slice(&5u32.to_le_bytes());
    bad_ti.extend_from_slice(b"\x01abc\0");
    assert!(TrackInfoDat::parse(&bad_ti).is_err());

    // RepairPartTree: unclosed brace and excessive nesting must fail.
    assert!(RepairPartTree::parse_bytes(b"1\n{\n1\n1\nPart\n1\n0\n0\n1\n0\n0\n").is_err());
    let mut deep_rep = String::from("100\n");
    for _ in 0..80 {
        deep_rep.push_str("{\n1\n1\nP\n1\n0\n0\n1\n0\n0\n");
    }
    for _ in 0..80 {
        deep_rep.push_str("}\n");
    }
    assert!(RepairPartTree::parse_bytes(deep_rep.as_bytes()).is_err());

    // AiDriverRoster: giant declared count must not OOM.
    let roster = AiDriverRoster::parse_bytes(b"999999999\n").unwrap();
    assert!(roster.drivers.is_empty());

    // LBS: simple vertex stride < 12 rejected before allocation, and OOB vertex index rejected.
    let mut bad_lbs = Vec::new();
    let mut vis_pl = Vec::new();
    vis_pl.extend_from_slice(b"obj\0");
    vis_pl.extend_from_slice(&1u32.to_le_bytes()); // 1 mesh
    vis_pl.extend_from_slice(&[0u8; 12]); // center
    vis_pl.extend_from_slice(&0u32.to_le_bytes()); // flags
    vis_pl.extend_from_slice(&0u32.to_le_bytes()); // flags2
    vis_pl.extend_from_slice(&4u32.to_le_bytes()); // stride = 4 (< 12!)
    vis_pl.extend_from_slice(&0u32.to_le_bytes()); // fvf
    vis_pl.extend_from_slice(&0u32.to_le_bytes()); // idx_count
    vis_pl.extend_from_slice(&10u32.to_le_bytes()); // vert_count = 10
    vis_pl.extend_from_slice(&[0u8; 40]);
    bad_lbs.extend_from_slice(&8u32.to_le_bytes());
    bad_lbs.extend_from_slice(&1u32.to_le_bytes());
    bad_lbs.extend_from_slice(&0x03u32.to_le_bytes()); // VisibleObjects (1, 0x03)
    bad_lbs.extend_from_slice(&(vis_pl.len() as u32).to_le_bytes());
    bad_lbs.extend_from_slice(&vis_pl);
    assert!(LbsStageGeometry::parse(&bad_lbs).is_err());

    let mut bad_lbs_idx = Vec::new();
    let mut vis_oob = Vec::new();
    vis_oob.extend_from_slice(b"obj\0");
    vis_oob.extend_from_slice(&1u32.to_le_bytes()); // 1 mesh
    vis_oob.extend_from_slice(&[0u8; 12]); // center
    vis_oob.extend_from_slice(&0u32.to_le_bytes()); // flags
    vis_oob.extend_from_slice(&0u32.to_le_bytes()); // flags2
    vis_oob.extend_from_slice(&12u32.to_le_bytes()); // stride = 12
    vis_oob.extend_from_slice(&0u32.to_le_bytes()); // fvf
    vis_oob.extend_from_slice(&3u32.to_le_bytes()); // idx_count = 3
    for idx in [0u16, 1, 99] {
        vis_oob.extend_from_slice(&idx.to_le_bytes());
    }
    vis_oob.extend_from_slice(&1u32.to_le_bytes()); // vert_count = 1 (idx 1 & 99 OOB!)
    vis_oob.extend_from_slice(&[0u8; 12]);
    bad_lbs_idx.extend_from_slice(&8u32.to_le_bytes());
    bad_lbs_idx.extend_from_slice(&1u32.to_le_bytes());
    bad_lbs_idx.extend_from_slice(&0x03u32.to_le_bytes()); // VisibleObjects (1, 0x03)
    bad_lbs_idx.extend_from_slice(&(vis_oob.len() as u32).to_le_bytes());
    bad_lbs_idx.extend_from_slice(&vis_oob);
    assert!(LbsStageGeometry::parse(&bad_lbs_idx).is_err());

    // SGC: empty vertex pool with non-zero triangle index must fail (no `!positions.is_empty()` bypass).
    let mut bad_sgc = Vec::new();
    bad_sgc.extend_from_slice(rbr_formats::sgc::SGC_MAGIC);
    let mut mesh_pl = Vec::new();
    mesh_pl.extend_from_slice(b"empty_mesh\0");
    mesh_pl.extend_from_slice(&0u32.to_le_bytes()); // node_id
    mesh_pl.extend_from_slice(&(-1i32).to_le_bytes()); // parent_id
    mesh_pl.extend_from_slice(&[0u8; 56 + 48 + 24]); // 56B PRS + 48B mat + 24B aabb
    mesh_pl.extend_from_slice(&0u32.to_le_bytes()); // vertex_count = 0
    mesh_pl.extend_from_slice(&0u32.to_le_bytes()); // stream_flags = 0 (0 positions!)
    mesh_pl.extend_from_slice(&1u32.to_le_bytes()); // tri_count = 1
    mesh_pl.extend_from_slice(&[0u8; 6]); // indices (0,0,0) -> OOB for 0 verts!
    mesh_pl.extend_from_slice(&0u32.to_le_bytes()); // fb_count
    push_framed_chunk(&mut bad_sgc, 0, 1, &mesh_pl);
    assert!(SgcScene::parse(&bad_sgc).is_err());

    // SGS: truncated skinned mesh (subtype=2) must fail instead of silently downgrading to static.
    let mut bad_sgs = Vec::new();
    bad_sgs.extend_from_slice(rbr_formats::sgc::SGC_MAGIC);
    let mut sgs_pl = Vec::new();
    sgs_pl.extend_from_slice(b"skinned\0");
    sgs_pl.extend_from_slice(&0u32.to_le_bytes());
    sgs_pl.extend_from_slice(&(-1i32).to_le_bytes());
    sgs_pl.extend_from_slice(&[0u8; 56 + 48 + 24]); // 56B PRS + 48B mat + 24B aabb
    sgs_pl.extend_from_slice(&1u32.to_le_bytes()); // vertex_count = 1
    sgs_pl.extend_from_slice(&0x01u32.to_le_bytes()); // positions+normals
    sgs_pl.extend_from_slice(&[0u8; 24]);
    sgs_pl.extend_from_slice(&0u32.to_le_bytes()); // 0 tris
    sgs_pl.extend_from_slice(&0u32.to_le_bytes()); // 0 fbs
    sgs_pl.extend_from_slice(&[0u8; 16]); // truncated skin header (< 48+4 B)
    push_framed_chunk(&mut bad_sgs, 0, 2, &sgs_pl);
    assert!(SgsCharacter::parse(&bad_sgs).is_err());

    // SGS: positive bone offset `65536 * 64` that wraps to `0i16` must be rejected, not alias bone 0.
    let mut bad_sgs_bone = Vec::new();
    bad_sgs_bone.extend_from_slice(rbr_formats::sgc::SGC_MAGIC);
    let mut sb_pl = Vec::new();
    sb_pl.extend_from_slice(b"bone_alias\0");
    sb_pl.extend_from_slice(&0u32.to_le_bytes());
    sb_pl.extend_from_slice(&(-1i32).to_le_bytes());
    sb_pl.extend_from_slice(&[0u8; 56 + 48 + 24]);
    sb_pl.extend_from_slice(&1u32.to_le_bytes()); // vertex_count = 1
    sb_pl.extend_from_slice(&0x01u32.to_le_bytes());
    sb_pl.extend_from_slice(&[0u8; 24]);
    sb_pl.extend_from_slice(&0u32.to_le_bytes()); // 0 tris
    sb_pl.extend_from_slice(&0u32.to_le_bytes()); // 0 fbs
    sb_pl.extend_from_slice(&[0u8; 48]); // skin_init_matrix
    sb_pl.extend_from_slice(&1u32.to_le_bytes()); // bone_count = 1
    sb_pl.extend_from_slice(b"b0\0");
    sb_pl.extend_from_slice(&[0u8; 48]); // bone 0 init_matrix
    sb_pl.extend_from_slice(&1u32.to_le_bytes()); // skin vert_count = 1
    for w in [1.0f32, 0.0, 0.0, 0.0] {
        sb_pl.extend_from_slice(&w.to_le_bytes());
    }
    for off in [65_536i32 * 64, -64, -64, -64] {
        sb_pl.extend_from_slice(&off.to_le_bytes());
    }
    push_framed_chunk(&mut bad_sgs_bone, 0, 2, &sb_pl);
    assert!(SgsCharacter::parse(&bad_sgs_bone).is_err());

    // Profile: distinct punctuation names must NOT collide with plain names or each other,
    // and canonical `.pro` files take precedence over legacy unhashed filenames during discovery.
    let p_plain = DriverProfile::new("MULLIGATAWNY");
    assert_eq!(p_plain.canonical_rbr_filename(0), "MULLIGATAWNY.pro");
    let p_ab = DriverProfile::new("AB");
    let p_dash = DriverProfile::new("A-B");
    let p_space = DriverProfile::new("A B");
    let p_under = DriverProfile::new("AB_35c2229e");
    assert_ne!(
        p_ab.canonical_rbr_filename(0),
        p_dash.canonical_rbr_filename(0)
    );
    assert_ne!(
        p_dash.canonical_rbr_filename(0),
        p_space.canonical_rbr_filename(0)
    );
    assert_ne!(
        p_dash.canonical_rbr_filename(0),
        p_under.canonical_rbr_filename(0)
    );
    assert!(p_dash.canonical_rbr_filename(0).contains('-'));

    let tmp_prof = std::env::temp_dir().join(format!("rbr_s1_prof_{}", std::process::id()));
    let pro_dir = tmp_prof.join("profiles");
    std::fs::create_dir_all(&pro_dir).unwrap();
    let mut legacy = DriverProfile::new("A-B");
    legacy.stages_completed = 10;
    legacy.save_pro(&pro_dir.join("AB.pro")).unwrap();
    let mut updated = DriverProfile::new("A-B");
    updated.stages_completed = 11;
    updated
        .save_pro(&pro_dir.join(updated.canonical_rbr_filename(0)))
        .unwrap();
    let discovered = DriverProfile::discover_profiles(&tmp_prof, &tmp_prof);
    let found = discovered
        .into_iter()
        .find(|p| p.name == "A-B")
        .expect("A-B profile discovered");
    assert_eq!(found.stages_completed, 11);
    let _ = std::fs::remove_dir_all(&tmp_prof);
}

#[test]
fn heldout_rerbr_wave6_low_formats_rf11_rf13_rf15() {
    use rbr_formats::arp::ArpFile;
    use rbr_formats::fnc::FncFile;
    use rbr_formats::lsp::{LspDocument, LspValue};
    use rbr_formats::profile::{
        BinaryRbrProfile, DriverProfile, decrypt_lsp_if_encrypted, encrypt_rbr_save_bytes,
    };
    use rbr_formats::vfs::OpenRbzArchive;
    use rbr_formats::sgc::{SgcChunkKind, SgcPrs};
    use std::path::Path;

    let root = Path::new("../../out/rbr_game");

    // 1. RF-11: Decrypt & parse real shipped `SavedGames/pfMULLIGATAWNY.rbr` + encrypted `.lsp` setup roundtrip.
    let mull_path = root.join("SavedGames/pfMULLIGATAWNY.rbr");
    if mull_path.is_file() {
        let bytes = std::fs::read(&mull_path).expect("read pfMULLIGATAWNY.rbr");
        let parsed = BinaryRbrProfile::parse(&bytes).expect("parse binary pfMULLIGATAWNY.rbr");
        assert_eq!(parsed.version, 5);
        let entry = parsed.active_entry().expect("active entry");
        assert_eq!(entry.name, "MULLIGATAWNY");
        assert!(entry.school_medals.iter().all(|&m| m == 4));
        assert!(entry.unlocked_mask.iter().all(|&u| u == 1));
        let prof = DriverProfile::from_rbr_bytes(&bytes).expect("DriverProfile::from_rbr_bytes");
        assert!(prof.mulligatawny_unlocked);
        assert_eq!(prof.name, "MULLIGATAWNY");
    }
    let plain_lsp = b"((\"CarSetup\" MaxSteeringLock 540.0))\r\n";
    let mut enc_lsp = plain_lsp.to_vec();
    encrypt_rbr_save_bytes(&mut enc_lsp);
    assert!(!enc_lsp.starts_with(b"(("));
    let dec = decrypt_lsp_if_encrypted(&enc_lsp);
    let doc = LspDocument::parse_bytes(&dec).expect("parse decrypted .lsp");
    let rb = doc.root_block().expect("CarSetup root");
    assert_eq!(rb.field_f64("MaxSteeringLock"), Some(540.0));

    // 2. RF-13: `SgcPrs::to_col_major_mat4` applies `R2 * S * R2^T` when `scale_angle != 0`
    //    and `SgcChunkKind` maps `(2,11) => Camera`, `(16,0) => CollisionMesh`, `(17,0) => ShadowVolume`.
    assert_eq!(SgcChunkKind::from_pair(2, 11), SgcChunkKind::Camera);
    assert_eq!(SgcChunkKind::from_pair(16, 0), SgcChunkKind::CollisionMesh);
    assert_eq!(SgcChunkKind::from_pair(17, 0), SgcChunkKind::ShadowVolume);
    let prs = SgcPrs {
        position: [0.0; 3],
        rot_angle: 0.0,
        rot_axis: [0.0, 0.0, 1.0],
        scale: [2.0, 1.0, 1.0],
        scale_angle: std::f32::consts::FRAC_PI_2,
        scale_axis: [0.0, 0.0, 1.0],
    };
    let m = prs.to_col_major_mat4();
    // Scale [2,1,1] rotated by +90 deg around Z -> stretches Y by 2.0 and leaves X at 1.0.
    assert!((m[0][0] - 1.0).abs() < 1e-5, "col0.x expected 1.0, got {}", m[0][0]);
    assert!((m[1][1] - 2.0).abs() < 1e-5, "col1.y expected 2.0, got {}", m[1][1]);
    assert!((m[2][2] - 1.0).abs() < 1e-5, "col2.z expected 1.0, got {}", m[2][2]);

    // 3. RF-15: `lsp.rs` skips trailing NUL (`0x00`), `fnc.rs` exposes semantic fields,
    //    and `arp.rs` decodes channel-2 steer bytes via `head.base_param_f32`.
    let nul_doc = LspDocument::parse_bytes(b"((\"State\" Active 1))\r\n\0").expect("nul-tailed lsp");
    assert_eq!(nul_doc.roots.len(), 1);
    assert!(!matches!(nul_doc.roots.last(), Some(LspValue::Atom(s)) if s == "\0"));

    let fnc_path = root.join("Maps/track-10_O.fnc");
    if fnc_path.is_file() {
        let fnc_bytes = std::fs::read(&fnc_path).expect("read track-10_O.fnc");
        let fnc = FncFile::parse(&fnc_bytes).expect("parse track-10_O.fnc");
        let first_post = fnc.fences[0].posts[0];
        assert!(first_post.segment_half_extent.iter().all(|v| v.is_finite()));
        assert_ne!(first_post.color_bgra, 0);
    }

    let ghosts_rbz = root.join("ghosts.rbz");
    if ghosts_rbz.is_file() {
        let mut rbz = OpenRbzArchive::open(&ghosts_rbz).expect("open ghosts.rbz");
        if let Ok(arp_bytes) = rbz.read_entry("Ghosts/rse1.arp") {
            let arp = ArpFile::parse(&arp_bytes).expect("parse Ghosts/rse1.arp");
            let car = arp.primary_car().expect("primary car");
            assert!(!car.steer_samples().is_empty());
            let mut saw_nonzero = false;
            for step in 0..40 {
                if let Some((norm, scaled)) = car.sample_steer_at(step as f32 * 0.5)
                    && norm.abs() > 0.05
                    && scaled.abs() > 1e-4
                {
                    saw_nonzero = true;
                    break;
                }
            }
            assert!(saw_nonzero, "RF-15: Ghosts/rse1.arp channel-2 steer must decode non-zero samples");
        }
    }
}

#[test]
fn full_game_outer_r1_a1_formats_parity_regressions() {
    use rbr_formats::btb::BtbStage;
    use rbr_formats::directorscut::DcConfig;
    use rbr_formats::gauger::GaugerConfig;
    use rbr_formats::generic_bnk::RetailMenuColors;
    use rbr_formats::ini::{parse_particle_system_ini, parse_retail_carinfo_ini};
    use rbr_formats::openrbrvr::OpenRbrVrConfig;
    use rbr_formats::scripts::LuaScriptRuntime;
    use rbr_formats::sim_rig::RbrControlsCarInfo;
    use rbr_formats::triples::TriplesConfig;

    // A1-O1-1: `openRBRVR.toml` root f32/f64 `toml++` range guards (exact 24-bit int & f32::MAX, 53-bit f64 int).
    let vr_default = OpenRbrVrConfig::default();
    let vr = OpenRbrVrConfig::parse_toml(
        "menuSize = 1e40\n\
         overlaySize = 20000000\n\
         overlayTranslateX = 16777216\n\
         horizonLockMultiplier = 9007199254740993\n",
    )
    .expect("openRBRVR parse");
    assert!((vr.menu_size - vr_default.menu_size).abs() < 1e-6);
    assert!((vr.overlay_size - vr_default.overlay_size).abs() < 1e-6);
    assert!((vr.overlay_translate_x - 16_777_216.0).abs() < 1e-3);
    assert!((vr.horizon_lock_multiplier - vr_default.horizon_lock_multiplier).abs() < 1e-9);

    // A1-O1-2: `[gfx.<profile>].antiAliasing` presence sets `Some(0)` before integer check, blocking fallback.
    let vr_aa = OpenRbrVrConfig::parse_toml(
        "[gfx.default]\nantiAliasing = 4\n[gfx.stage]\nantiAliasing = \"invalid\"\n",
    )
    .expect("openRBRVR aa parse");
    assert_eq!(vr_aa.gfx["stage"].anti_aliasing, Some(0));

    // A1-O1-3: `openRBRTriples.toml` bool Int64 coercion, `cropx/cropy` exact i32 + Bool->1, `x/y/w/h` vcvttsd2si overflow.
    let tri = TriplesConfig::parse_toml(
        "side_monitors_half_hz = 0\n\
         anti_alias_center_screen_only = 2\n\
         [screen.center]\n\
         x = 100\n\
         y = 0\n\
         w = 1e12\n\
         h = 1080\n\
         cropx = 10.5\n\
         cropy = true\n\
         angle = 9007199254740993\n",
    )
    .expect("openRBRTriples parse");
    assert!(!tri.side_monitors_half_hz);
    assert!(tri.anti_alias_center_screen_only);
    assert_eq!(tri.center.w, i32::MIN);
    assert_eq!(tri.center.cropx, 0);
    assert_eq!(tri.center.cropy, 1);
    assert_eq!(tri.center.angle, 0.0);

    // A1-O1-4: `DirectorsCut.ini` C `atoi`/`atof` semantics on present keys (`"abc"` -> `0`/`0.0`, `"0.25px"` -> `0.25`).
    let (dc, migrated) = DcConfig::parse_ini(
        "[General]\nconfigVersion = 1.0.4\n\
         [Style]\nmenuBackgroundOpacity = abc\n\
         [FreecamXBOX]\ndeadzoneThumbs = 0.25px\n",
    );
    assert!(!migrated);
    assert_eq!(dc.menu_background_opacity, 0);
    assert!((dc.xbox_deadzone_thumbs - 0.25).abs() < 1e-5);
    let (dc2, _) = DcConfig::parse_ini(
        "[General]\nconfigVersion = 1.0.4\n[FreecamXBOX]\ndeadzoneThumbs = abc\n",
    );
    assert!((dc2.xbox_deadzone_thumbs - 0.0).abs() < 1e-6);
    // REG-A1-3: UCRT `atof("inf"/"-inf"/"infinity"/"nan")` -> non-finite -> restores default `0.15`.
    for tok in ["inf", "-inf", "INFINITY", "+Inf", "nan"] {
        let (dc_inf, _) = DcConfig::parse_ini(&format!(
            "[General]\nconfigVersion = 1.0.4\n[FreecamXBOX]\ndeadzoneThumbs = {tok}\n"
        ));
        assert!(
            (dc_inf.xbox_deadzone_thumbs - 0.15).abs() < 1e-6,
            "REG-A1-3: deadzoneThumbs={tok} must restore default 0.15, got {}",
            dc_inf.xbox_deadzone_thumbs
        );
    }
    // REG-A1-R2-1: Non-ASCII UTF-8 values whose byte offset 3 splits a multi-byte char must
    // parse cleanly as `0.0` (matching C `atof`) instead of panicking on `&str` byte slicing.
    for tok in ["😀", "-😀", "é中", "ab中", "äö"] {
        let (dc_utf8, _) = DcConfig::parse_ini(&format!(
            "[General]\nconfigVersion = 1.0.4\n[FreecamXBOX]\ndeadzoneThumbs = {tok}\n"
        ));
        assert!(
            dc_utf8.xbox_deadzone_thumbs.abs() < 1e-6,
            "REG-A1-R2-1: non-ASCII deadzoneThumbs={tok} must return 0.0 without panicking, got {}",
            dc_utf8.xbox_deadzone_thumbs
        );
    }

    // A1-O1-5: BTB `objectlist.ini` requires CollisionModel/Visible/DrawInstanced/ShadowCaster & parses ShadowCaster.
    let tmp = std::env::temp_dir().join(format!("rbr_a1_o1_5_btb_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();
    std::fs::write(tmp.join("materials.ini"), "[MATERIALS]\ncount=0\n").unwrap();
    std::fs::write(
        tmp.join("objectlist.ini"),
        "[OBJECTS]\ncount=2\n\
         [Object_0]\nfile=a\nxform=a\nCollisionModel=0\nVisible=1\nDrawInstanced=0\n\
         [Object_1]\nfile=b\nxform=b\nCollisionModel=0\nVisible=1\nDrawInstanced=1\nShadowCaster=1\n",
    )
    .unwrap();
    let stage = BtbStage::load_metadata(&tmp).expect("load synthetic BTB stage");
    let _ = std::fs::remove_dir_all(&tmp);
    assert_eq!(stage.objects.len(), 1);
    assert_eq!(stage.objects[0].file_stem, "b");
    assert!(stage.objects[0].shadow_caster);
    assert!(stage.objects[0].draw_instanced);

    // A1-O1-6 + REG-A1-1/2: `GaugerPlugin.cfg` rejects subnormal/exact-endpoint floats (`|v| >= FLT_MAX`,
    // `|v| <= FLT_MIN`), `i32::MAX`/`i32::MIN`, and empty `FontName`; preserves quotes on non-empty `FontName`.
    assert!(GaugerConfig::parse_str("[Dimension]\nGaugerScale = 1e-40\n").is_err());
    assert!(
        GaugerConfig::parse_str(&format!("[Dimension]\nGaugerScale = {:e}\n", f64::from(f32::MAX)))
            .is_err(),
        "REG-A1-1: exact FLT_MAX must fail strict |v| < FLT_MAX"
    );
    assert!(
        GaugerConfig::parse_str(&format!(
            "[Dimension]\nGaugerScale = {:e}\n",
            f64::from(f32::MIN_POSITIVE)
        ))
        .is_err(),
        "REG-A1-1: exact FLT_MIN must fail strict |v| > FLT_MIN"
    );
    assert!(GaugerConfig::parse_str("[Misc]\nFontHeight = 2147483647\n").is_err());
    assert!(GaugerConfig::parse_str("[Misc]\nFontHeight = -2147483648\n").is_err());
    assert!(
        GaugerConfig::parse_str("[Misc]\nFontName = \n").is_err(),
        "REG-A1-2: empty FontName must return Err"
    );
    assert!(
        GaugerConfig::parse_str("[Misc]\nFontName =    ; comment\n").is_err(),
        "REG-A1-2: whitespace/comment-only FontName must return Err"
    );
    let g = GaugerConfig::parse_str("[Misc]\nFontName = \"Arial\"\n").expect("gauger font");
    assert_eq!(g.font_name, "\"Arial\"");

    // A1-O1-7: `Colors.ini` `sscanf("%f %f %f %f")` accepts attached suffix on 4th float.
    let mut colors = RetailMenuColors::retail_default();
    colors.apply_ini_bytes(b"[Color]\nMenuText = 0.1 0.2 0.3 0.4;comment\n");
    assert!((colors.menu_text[0] - 0.1).abs() < 1e-5);
    assert!((colors.menu_text[3] - 0.4).abs() < 1e-5);

    // A1-O1-8: `RBRControls/CarInfo.ini` uses base-10 `stoi` (`"true"` -> default, `"2"` -> dogleg true).
    let car_info = RbrControlsCarInfo::from_ini(&rbr_formats::ini::IniDoc::parse_str(
        "[Car0]\ncar_name = TestCar\nh_pattern = true\ndogleg = 2\n",
    ));
    let entry = car_info
        .lookup_slot_or_name(Some(0), "TestCar")
        .expect("car entry");
    assert_eq!(entry.h_pattern, None);
    assert!(entry.dogleg);

    // A1-O1-9: Unguarded `Vec::with_capacity` in `carinfo.ini` and particle `.ini` never OOM-panics.
    assert!(parse_retail_carinfo_ini("9999999999999\n").is_err());
    let ps = parse_particle_system_ini(
        b"; Emittor Classes\n1\nmy_em\n0\n0\n0\n0\n9999999999999\ncls0\n",
    );
    assert_eq!(ps.emitter_classes.len(), 1);
    assert_eq!(ps.emitter_classes[0].particle_class_names, vec!["cls0"]);

    // A1-O1-10: Deeply nested Lua and TOML return `Err` instead of stack-overflowing.
    let deep_lua = format!("local x = {}1{}", "(".repeat(300), ")".repeat(300));
    let mut rt = LuaScriptRuntime::default();
    assert!(rt.load_script(&deep_lua).is_err());
    let deep_toml = format!("k = {}1{}", "[".repeat(300), "]".repeat(300));
    assert!(OpenRbrVrConfig::parse_toml(&deep_toml).is_err());
}

#[test]
fn full_game_outer_r2_a1_formats_parity_regressions() {
    use rbr_formats::directorscut::{DcCarCameraData, DcConfig};
    use rbr_formats::ini::{
        IniDoc, PcFlaresConfig, PsEmitterShape, parse_particle_system_ini,
        parse_particle_textures_ini,
    };
    use rbr_formats::lsp::LspDocument;
    use rbr_formats::openrbrvr::{read_car_vr_seat_pos, write_car_vr_seat_pos};
    use rbr_formats::pacenote::StagePaceNoteOverrides;
    use rbr_formats::scripts::LuaScriptRuntime;
    use rbr_formats::sga::{
        SgaAnimation, SgaFloatKey, SgaFloatTrack, SgaTrack, SgaTrackData, eval_bezier_float_2d,
    };
    use rbr_formats::triples::{read_car_horizon_adjustment, write_car_horizon_adjustment};

    // A1-O2-1 & A1-O2-2: `PsEmitterShape::Strip` reads `speed`/`deviation` BEFORE `custom_points`
    // (`RBR!0x005e07a2..0x005e08f0`), and truncates safely on oversized `n_pts` without hanging.
    let ps_valid = parse_particle_system_ini(
        b"; Emittor Classes\n1\nstrip_em\n3\n2\n1.5 0.25\n1.0 2.0 3.0\n4.0 5.0 6.0\n0\n0\n0\n0\n",
    );
    assert_eq!(ps_valid.emitter_classes.len(), 1);
    match &ps_valid.emitter_classes[0].shape {
        PsEmitterShape::Strip {
            token,
            speed,
            deviation,
            custom_points,
        } => {
            assert_eq!(token, "2");
            assert!((*speed - 1.5).abs() < 1e-5, "A1-O2-2: speed={speed}");
            assert!((*deviation - 0.25).abs() < 1e-5, "A1-O2-2: deviation={deviation}");
            assert_eq!(custom_points.len(), 2);
            assert_eq!(custom_points[0], [1.0, 2.0, 3.0]);
            assert_eq!(custom_points[1], [4.0, 5.0, 6.0]);
        }
        other => panic!("expected Strip shape, got {other:?}"),
    }
    let ps_trunc = parse_particle_system_ini(
        b"; Emittor Classes\n1\nhang_em\n3\n18446744073709551615\n1.0 0.1\n7.0 8.0 9.0\n",
    );
    assert_eq!(ps_trunc.emitter_classes.len(), 0); // truncated tail exits cleanly without spinning

    // A1-O2-3: `parse_particle_textures_ini` bounds `Vec::with_capacity` to remaining lines.
    let ptex = parse_particle_textures_ini(b"99999999999999\nsmoke.tga\n");
    assert_eq!(ptex.dds_names, vec!["smoke.dds"]);

    // A1-O2-4 + R1-A1-1: `PcFlaresConfig::from_ini` handles huge `Max Flares = 1e30` in O(sections)
    // without DoS AND rejects non-canonical `[Flare+2]` sections matching `Flare%d` (`<= 1024` path).
    let flare_doc = IniDoc::parse_str(
        "[Settings]\nMax Flares = 1e30\n[Flare+2]\nSize = 99\nTexture = bogus.dds\n[Flare2]\nSize = 32\nTexture = flare2.dds\n[Flare0]\nSize = 16\nTexture = flare0.dds\n",
    );
    let flares = PcFlaresConfig::from_ini(&flare_doc);
    assert_eq!(flares.flares.len(), 2);
    assert_eq!(flares.flares[0].texture, "flare0.dds");
    assert_eq!(flares.flares[1].texture, "flare2.dds");

    // A1-O2-5: `DcCarCameraData::load_for_car_path` never panics on non-ASCII strings when checking `.sgc`.
    let cam = DcCarCameraData::load_for_car_path(std::path::Path::new("."), "éabc");
    assert!(cam.cam_external_fov_deg.is_finite());

    // A1-O2-6: UTF-8 BOM `\u{feff}` stripped cleanly in `IniDoc::parse_str`, `LspDocument::parse_str`,
    // `DcConfig::parse_ini`, `StagePaceNoteOverrides::parse_ini_str`, `triples`, and `openrbrvr`.
    let bom_dc = "\u{feff}[General]\nconfigVersion = 1.0.4\n[FreecamXBOX]\ndeadzoneThumbs = 0.42\n";
    let (dc_parsed, _) = DcConfig::parse_ini(bom_dc);
    assert!((dc_parsed.xbox_deadzone_thumbs - 0.42).abs() < 1e-5);
    let bom_lsp = LspDocument::parse_str("\u{feff}((\"root\" Key 123))").expect("BOM lsp");
    assert_eq!(bom_lsp.root_block().unwrap().field_i64("Key"), Some(123));
    let bom_pn = "\u{feff}[META]\nstage_spec = 41\n[PACENOTES]\ncount = 0\n";
    let pn = StagePaceNoteOverrides::parse_ini_str(bom_pn, "fallback").expect("BOM pacenotes");
    assert_eq!(pn.stage_spec, "41");
    let bom_trip = "\u{feff}[Cam_internal]\nopenRBRTriples_horizonAdjustment = 0.125\n";
    assert_eq!(read_car_horizon_adjustment(bom_trip, 5), Some(0.125));
    let updated_trip = write_car_horizon_adjustment(bom_trip, 5, 0.25);
    assert_eq!(read_car_horizon_adjustment(&updated_trip, 5), Some(0.25));
    assert!(
        !updated_trip.contains("0.125"),
        "A1-O2-6: write_car_horizon_adjustment must update BOM line 0 in place, not append a duplicate"
    );
    let bom_vr = "\u{feff}[openRBRVR]\nseatPosition = 0.1 0.2 0.3\n";
    assert_eq!(read_car_vr_seat_pos(bom_vr), Some([0.1, 0.2, 0.3]));
    let updated_vr = write_car_vr_seat_pos(bom_vr, [0.4, 0.5, 0.6]);
    assert_eq!(read_car_vr_seat_pos(&updated_vr), Some([0.4, 0.5, 0.6]));
    assert!(
        !updated_vr.contains("0.1 0.2 0.3"),
        "A1-O2-6: write_car_vr_seat_pos must update BOM line 0 in place, not append a duplicate"
    );
    // R1-A1-2: Sibling BOM-prefixed parsers in `openrbrvr.rs`, `ini.rs`, and `pacenote.rs`.
    let dxvk = rbr_formats::openrbrvr::DxvkConfOverrides::parse(
        "\u{feff}d3d9.forceSwapchainMSAA = 4\nd3d9.samplerAnisotropy = 16\n",
    );
    assert_eq!(dxvk.force_swapchain_msaa, Some(4));
    assert_eq!(dxvk.sampler_anisotropy, Some(16));
    let tfm_str = rbr_formats::ini::TextureFilenameMap::parse_str("\u{feff}a.dds\tb.dds\n");
    assert_eq!(tfm_str.resolve("a.dds"), Some("b.dds"));
    let tfm_bytes = rbr_formats::ini::TextureFilenameMap::parse_bytes(b"\xef\xbb\xbfa.dds\tb.dds\n");
    assert_eq!(tfm_bytes.resolve("a.dds"), Some("b.dds"));
    let carinfo = rbr_formats::ini::parse_retail_carinfo_ini(
        "\u{feff}1\n1998\n300\n4\n4\n4\n6\n1230\n550\n4000\n5500\n0\nSTRUT\n",
    );
    assert_eq!(carinfo.expect("BOM carinfo").len(), 1);
    let wpool = rbr_formats::ini::parse_weather_pool_ini(b"\xef\xbb\xbf1 2 123456\n");
    assert_eq!(wpool.indices, vec![1, 2]);
    let ptex_bom = parse_particle_textures_ini(b"\xef\xbb\xbf1\nsmoke.tga\n");
    assert_eq!(ptex_bom.dds_names, vec!["smoke.dds"]);
    let ps_bom = parse_particle_system_ini(
        b"\xef\xbb\xbf; General Settings\n1 0 0 1\n0 1 0 1\n0 0 1 1\n1 1 1 1\n0.42\n",
    );
    assert!((ps_bom.air_friction - 0.42).abs() < 1e-5);
    let tmp_pn = std::env::temp_dir().join(format!("rbr_r1_a1_2_bom_{}.ini", std::process::id()));
    std::fs::write(&tmp_pn, b"\xef\xbb\xbf[META]\nstage_spec = caf\xe9\n[PACENOTES]\ncount = 0\n")
        .expect("write BOM+Latin-1 pacenotes");
    let loaded_pn = StagePaceNoteOverrides::load(&tmp_pn, "fallback").expect("load BOM+Latin-1");
    let _ = std::fs::remove_file(&tmp_pn);
    assert_eq!(loaded_pn.stage_spec, "caf\u{e9}");

    // A1-O2-7: `SgaAnimation::wrap_time`, `SgaTrack::sample_matrix`, `SgaFloatTrack::sample`, and
    // `eval_bezier_float_2d` guard non-finite playback clocks and malformed non-finite key times.
    let id = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    let anim = SgaAnimation {
        start_time: 0.0,
        end_time: 2.0,
        tracks: vec![SgaTrack {
            name: "root::PRS".into(),
            bone_name_lower: "root".into(),
            data: SgaTrackData::PrsSampled {
                times: vec![0.0, 2.0],
                matrices: vec![id, id],
            },
        }],
    };
    assert!(anim.wrap_time(f32::INFINITY, true).is_finite());
    let m_inf = anim
        .sample_bone_matrix("root", f32::INFINITY, true)
        .expect("root bone");
    assert!(m_inf.iter().flatten().all(|v| v.is_finite()));
    let m_nan = anim.tracks[0].sample_matrix(f32::NAN).expect("nan sample");
    assert!(m_nan.iter().flatten().all(|v| v.is_finite()));
    let ft_bad = SgaFloatTrack {
        key_kind: 0x26,
        pre_ort: 0,
        post_ort: 0,
        keys: vec![
            SgaFloatKey {
                time: f32::NAN,
                value: 1.0,
                tension_or_in: 0.0,
                continuity_or_out: 0.0,
                bias: 0.0,
                out_y_or_ease_from: 0.0,
                in_y_or_ease_to: 0.0,
            },
            SgaFloatKey {
                time: 1.0,
                value: 2.0,
                tension_or_in: 0.0,
                continuity_or_out: 0.0,
                bias: 0.0,
                out_y_or_ease_from: 0.0,
                in_y_or_ease_to: 0.0,
            },
        ],
    };
    assert!(ft_bad.sample(0.5).is_finite());
    assert!(eval_bezier_float_2d(1.0, 0.2, 0.0, -0.2, 0.0, 2.0, f32::NAN).is_finite());

    // A1-O2-8: Unbounded Lua recursion returns `Err` instead of stack-overflowing.
    let mut lua_rt = LuaScriptRuntime::default();
    assert!(
        lua_rt.load_script("function f() return f() end\nf()\n").is_err(),
        "A1-O2-8: unbounded Lua recursion must return Err instead of stack-overflowing"
    );
}

#[test]
fn full_game_outer_r7_a1_formats_parity_regressions() {
    use rbr_formats::eng::EngSound;
    use rbr_formats::rbrhud::{RbrHudConfig, RbrHudDrawableKind, RbrHudElement, RbrHudGaugeConfig};
    use rbr_formats::replay::{RplControlFrame, RplInputRecorder, RPL_FLAG_DIRECT_GEAR};
    use rbr_formats::setup::CarSetupDoc;
    use rbr_formats::sgc::{SgcDeformData, SgcDeformZoneWeight, SgcScene};
    use std::path::Path;

    // A1-O7-1: `parse_car_deform_tail` reads `zone_count = 256` on shipped `.sgc` car meshes
    // (229 shipped meshes) and `evaluate` caps active zones at `64` (`HedgeHog3D.dll!0x10003c7e`).
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    if root.join("Cars").is_dir() {
        let mut meshes_256 = 0usize;
        let mut stack = vec![root.join("Cars")];
        while let Some(dir) = stack.pop() {
            if let Ok(rd) = std::fs::read_dir(&dir) {
                for ent in rd.flatten() {
                    let p = ent.path();
                    if p.is_dir() {
                        stack.push(p);
                    } else if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("sgc"))
                        && let Ok(bytes) = std::fs::read(&p)
                        && let Ok(sgc) = SgcScene::parse(&bytes)
                    {
                        for m in &sgc.meshes {
                            if let Some(def) = &m.deform
                                && def.zone_weights.len() == 256
                            {
                                meshes_256 += 1;
                            }
                        }
                    }
                }
            }
        }
        assert!(
            meshes_256 >= 200,
            "A1-O7-1: expected >= 200 shipped zone_count=256 .sgc meshes with parsed deform weights, got {meshes_256}"
        );
    }
    let mut zone_weights = vec![Vec::new(); 70];
    zone_weights[65].push(SgcDeformZoneWeight {
        vertex_index: 0,
        weight: 1.0,
    });
    let deform_cap = SgcDeformData {
        displacements: vec![[1.0, 0.0, 0.0]],
        zone_weights,
    };
    let mut out_pos = [[0.0f32; 3]];
    let dmg = [1.0f32; 64];
    let max_d = deform_cap.evaluate(&[[0.0; 3]], &dmg, &mut out_pos);
    assert_eq!(max_d, 0.0, "A1-O7-1: HedgeHog3D 0x10003c7e caps active deform zones at 64");

    // A1-O7-2: `RBRHUD.dll` 3 distinct bool contracts (`stoi != 0`, strict `"1"`, strict `"true"`).
    let cfg_num = RbrHudConfig::parse("[GAUGES]\nenabled = 0\n[WINDSCREEN]\ntransparentRegionsOnly = 0\n");
    assert!(!cfg_num.gauges_enabled && !cfg_num.windscreen_transparent_regions_only);
    let cfg_nz = RbrHudConfig::parse("[GAUGES]\nenabled = 0\n[GAUGES]\nenabled = 2\n[WINDSCREEN]\ntransparentRegionsOnly = 0\n[WINDSCREEN]\ntransparentRegionsOnly = -1\n");
    assert!(cfg_nz.gauges_enabled && cfg_nz.windscreen_transparent_regions_only, "A1-O7-2: nonzero ints must enable via stoi != 0");
    let cfg_str = RbrHudConfig::parse("[GAUGES]\nenabled = false\n[WINDSCREEN]\ntransparentRegionsOnly = false\n");
    assert!(cfg_str.gauges_enabled, "A1-O7-2: non-numeric enabled=\"false\" keeps default true");
    assert!(cfg_str.windscreen_transparent_regions_only, "A1-O7-2: non-numeric transparentRegionsOnly=\"false\" keeps default true");
    let g_hdr = "[main]\ntexture = t.dds\nremapped = r.dds\natlas = a.dds\n";
    let g_true = RbrHudGaugeConfig::parse(&format!("{g_hdr}[Needle]\ntype = rotating\ntexture = a.dds\ndigital = true\n")).unwrap();
    let g_one = RbrHudGaugeConfig::parse(&format!("{g_hdr}[Needle]\ntype = rotating\ntexture = a.dds\ndigital = 1\n")).unwrap();
    let digital_of = |g: &RbrHudGaugeConfig| match &g.drawables[0].kind {
        RbrHudDrawableKind::Rotating { digital, .. } => *digital,
        _ => panic!("expected rotating"),
    };
    assert!(!digital_of(&g_true), "A1-O7-2: digital=\"true\" must be false");
    assert!(digital_of(&g_one), "A1-O7-2: digital=\"1\" must be true");
    let ov_one = RbrHudElement::parse("[MAIN]\natlas = a.dds\nautoHideWhenNoDamage = 1\n[Dmg]\ntype = damage\ntexture = d.dds\ndamageLevelDisp0 = ffffffff, 2\ndamageLevelDisp1 = ffffffff, true\n").unwrap();
    let ov_true = RbrHudElement::parse("[MAIN]\natlas = a.dds\nautoHideWhenNoDamage = true\n").unwrap();
    let ov_cap = RbrHudElement::parse("[MAIN]\natlas = a.dds\nautoHideWhenNoDamage = True\n").unwrap();
    assert!(!ov_one.auto_hide_when_no_damage, "A1-O7-2: autoHideWhenNoDamage=\"1\" must be false");
    assert!(ov_true.auto_hide_when_no_damage, "A1-O7-2: autoHideWhenNoDamage=\"true\" must be true");
    assert!(!ov_cap.auto_hide_when_no_damage, "A1-O7-2: autoHideWhenNoDamage=\"True\" must be false");
    if let RbrHudDrawableKind::Damage { levels, .. } = &ov_one.drawables[0].kind {
        assert!(levels[0].blink, "A1-O7-2: blink=2 via stoi != 0 must be true");
        assert!(!levels[1].blink, "A1-O7-2: blink=true non-numeric must be false");
    } else {
        panic!("expected damage drawable");
    }

    // A1-O7-3: `.eng` 1..=3 truncated trailing bytes must fail with `UnexpectedEof`.
    let mut eng_buf = Vec::new();
    eng_buf.extend_from_slice(b"ENGI");
    eng_buf.extend_from_slice(&0x101u32.to_le_bytes());
    eng_buf.extend_from_slice(&1u32.to_le_bytes());
    eng_buf.extend_from_slice(&1u32.to_le_bytes());
    eng_buf.extend_from_slice(b"PART");
    eng_buf.extend_from_slice(&0x100u32.to_le_bytes());
    eng_buf.extend_from_slice(&2000u32.to_le_bytes());
    eng_buf.extend_from_slice(&100u32.to_le_bytes());
    eng_buf.extend_from_slice(&0u32.to_le_bytes());
    eng_buf.extend_from_slice(b"WAVE");
    eng_buf.extend_from_slice(&0x100u32.to_le_bytes());
    eng_buf.extend_from_slice(&44100u32.to_le_bytes());
    eng_buf.extend_from_slice(&2u32.to_le_bytes());
    eng_buf.extend_from_slice(&[0u8; 4]);
    let mut trunc_grain = eng_buf.clone();
    trunc_grain.extend_from_slice(&[1, 2]);
    assert!(
        EngSound::parse(&trunc_grain).is_err(),
        "A1-O7-3: 2 truncated grain_count bytes must error"
    );
    eng_buf.extend_from_slice(&0u32.to_le_bytes()); // grain_count = 0
    eng_buf.extend_from_slice(&[0xAA, 0xBB, 0xCC]); // 3 truncated trailing_curve bytes
    assert!(
        EngSound::parse(&eng_buf).is_err(),
        "A1-O7-3: 3 truncated trailing_curve bytes on ver=0x101 must error"
    );

    // A1-O7-4: `CarSetupDoc` preserves retail TyreCompoundIdx 5 (Gravel Wet) & 6 (Snow).
    for idx in [5u8, 6u8] {
        let s = CarSetupDoc {
            tyre_compound_idx: idx,
            ..CarSetupDoc::default()
        };
        let lsp = rbr_formats::lsp::LspDocument::parse_str(&s.to_lsp_string()).unwrap();
        let rt = CarSetupDoc::from_lsp(&lsp, "test").unwrap();
        assert_eq!(rt.tyre_compound_idx, idx, "A1-O7-4: TyreCompoundIdx {idx} must round-trip");
    }

    // A1-O7-5: `RplInputRecorder::push_frame` coalesces identical held `flags != 0` packets,
    // and `expand_controls` preserves `ctrl.flags` across `rep > 0`.
    let mut rec = RplInputRecorder::new();
    let held = RplControlFrame {
        flags: RPL_FLAG_DIRECT_GEAR,
        throttle: 1.0,
        ..RplControlFrame::default()
    };
    rec.push_frame(held, [0.0; 3]);
    rec.push_frame(held, [0.0; 3]);
    rec.push_frame(held, [0.0; 3]);
    assert_eq!(rec.packet_count(), 1, "A1-O7-5: identical held flags!=0 packets must coalesce");
    let rpl = rec.finish("test_flags", 41, 0, 0, 0, 100, None);
    assert_eq!(rpl.packets[0].repeat_count, 3);
    let expanded = rpl.expand_controls();
    assert_eq!(expanded.len(), 3);
    assert!(
        expanded.iter().all(|f| f.flags == RPL_FLAG_DIRECT_GEAR),
        "A1-O7-5: expand_controls must preserve ctrl.flags across repeated ticks"
    );
}
