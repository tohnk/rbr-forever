use std::path::PathBuf;

use glam::{Quat, Vec3};
use rbr_gameplay::{
    DrivelineSample, DrivelineTrack, StageEvent, StagePhase, StageSession, format_stage_time,
};
use rbr_physics::{CarInputs, VehicleState, WheelState};

fn make_vehicle_at(pos: Vec3, speed_mps: f32, gear_idx: usize, rpm: f32) -> VehicleState {
    VehicleState {
        cog_pos_phys: pos,
        car_origin_phys: pos,
        orientation_phys: Quat::IDENTITY,
        linear_vel_phys: Vec3::new(0.0, -speed_mps, 0.0),
        angular_vel_phys: Vec3::ZERO,
        forward_speed_mps: speed_mps,
        speed_kmh: speed_mps * 3.6,
        engine_rpm: rpm,
        engine_torque_nm: 200.0,
        gear_idx,
        shift_cooldown_s: 0.0,
        sim_time_s: 0.0,
        wheels: std::array::from_fn(|_| WheelState::default()),
        ..VehicleState::default()
    }
}

#[test]
fn synthetic_stage_lifecycle_countdown_false_start_splits_reset_and_finish() {
    let samples: Vec<DrivelineSample> = (0..=100)
        .map(|i| DrivelineSample {
            position: Vec3::new(0.0, -(i as f32) * 10.0, 0.0),
            tangent: Vec3::NEG_Y,
            distance_m: (i as f32) * 10.0,
        })
        .collect();
    let track = DrivelineTrack::from_samples(samples);
    let markers = rbr_formats::dls::DlsStageMarkers {
        start_m: 0.0,
        split1_m: Some(300.0),
        split2_m: Some(650.0),
        finish_m: 950.0,
        stop_control_m: Some(990.0),
    };
    let catalog = rbr_formats::pacenote::PaceNoteCatalog::load_from_game_root(
        std::path::Path::new("/nonexistent"),
    );
    let notes = vec![
        rbr_formats::dls::DlsCalloutNote {
            note_id: 8, // FOUR_RIGHT
            flags: rbr_formats::pacenote::flags::DONT_CUT,
            distance_m: 120.0,
        },
        rbr_formats::dls::DlsCalloutNote {
            note_id: 2, // THREE_LEFT
            flags: rbr_formats::pacenote::flags::LONG | rbr_formats::pacenote::flags::TIGHTENS_BAD,
            distance_m: 260.0,
        },
    ];
    let scheduler = rbr_gameplay::PaceNoteScheduler::new(notes, catalog);
    let mut session = StageSession::from_parts(
        "test-stage".to_string(),
        42,
        track,
        markers,
        scheduler,
        Vec3::ZERO,
        false,
    );

    let inputs = CarInputs::default();

    // 1a. Clean 7.0 s retail countdown without movement ticks through 3..2..1..GO! -> Running.
    let mut saw_beeps = Vec::new();
    for _step in 0..80 {
        let v = make_vehicle_at(Vec3::ZERO, 0.0, 2, 1200.0);
        for ev in session.update(&v, &inputs, 0.1) {
            if let StageEvent::CountdownBeep(d) = ev {
                saw_beeps.push(d);
            }
        }
        if matches!(session.phase, StagePhase::Running) {
            break;
        }
    }
    assert!(!session.false_start, "stationary car must not false-start");
    assert_eq!(saw_beeps, vec![3, 2, 1, 0]);
    assert!(matches!(session.phase, StagePhase::Running));

    // 1b. Reset and creep early -> false start (+10s) immediately enters Running (`RBR!0x00579430`).
    session.reset();
    let mut saw_false_start = false;
    for step in 0..40 {
        let pos = if step == 5 {
            Vec3::new(0.0, -1.5, 0.0)
        } else {
            Vec3::ZERO
        };
        let v = make_vehicle_at(pos, 0.0, 2, 1200.0);
        for ev in session.update(&v, &inputs, 0.1) {
            if let StageEvent::FalseStart { penalty_s } = ev {
                assert!((penalty_s - 10.0).abs() < 1e-4);
                saw_false_start = true;
            }
        }
        if matches!(session.phase, StagePhase::Running) {
            assert_eq!(
                step, 5,
                "jump-start must transition immediately to Running on the triggering step"
            );
            break;
        }
    }
    assert!(saw_false_start, "expected false start penalty");
    assert!(matches!(session.phase, StagePhase::Running));
    assert!(
        session.race_time_s > 2.0,
        "remaining countdown must be folded into race_time_s per RBR!0x00579430"
    );

    // 2. Drive through pacenotes, splits, Call-for-Help, and finish.
    let mut fired_notes = Vec::new();
    let mut splits = Vec::new();
    let mut finished = false;
    let mut called_help = false;

    for i in 0..100 {
        let dist = i as f32 * 10.0;
        let lat = if i == 40 { 20.0 } else { 0.0 };
        let v = make_vehicle_at(Vec3::new(lat, -dist, 0.0), 25.0, 3, 5500.0);
        for ev in session.update(&v, &inputs, 0.4) {
            match ev {
                StageEvent::PaceNoteAudio { label, .. } => fired_notes.push(label),
                StageEvent::SplitCrossed { split_index, .. } => splits.push(split_index),
                StageEvent::StageFinished { .. } => finished = true,
                _ => {}
            }
        }
        if i == 40 && !called_help {
            assert!(session.is_off_track());
            // Retail `RBR!0x004e7730` rejects manual CFH above 1.5 m/s (here 25 m/s).
            assert!(
                session.trigger_call_for_help().is_none(),
                "CFH must be rejected at 25 m/s (> 1.5 m/s retail gate)"
            );
            // Bring car to exact 1.5 m/s boundary while off-track -> CFH succeeds with +10 s
            // (`RBR!0x00576710` Damage Off/Safe tier).
            let stopped = make_vehicle_at(Vec3::new(lat, -dist, 0.0), 1.5, 2, 1200.0);
            let _ = session.update(&stopped, &inputs, 0.05);
            let (respawn_pos, respawn_fwd, ev) = session
                .trigger_call_for_help()
                .expect("CFH must succeed while Running at <= 1.5 m/s");
            assert!((respawn_pos.x).abs() < 1e-3);
            assert!(respawn_fwd.y < -0.9);
            assert!(matches!(ev, StageEvent::CallForHelpReset { penalty_s } if (penalty_s - 10.0).abs() < 1e-4));
            assert!(
                (session.penalties_s - 10.0).abs() < 1e-4,
                "CFH penalty must stay pending until 1.0 s elapses (only +10 s false start so far)"
            );
            called_help = true;
        }
    }

    assert_eq!(fired_notes.len(), 2);
    assert!(fired_notes[0].contains("RIGHT 4"));
    assert!(fired_notes[0].contains("DON'T CUT"));
    assert!(fired_notes[1].contains("LONG"));
    assert!(fired_notes[1].contains("TIGHTENS BAD"));
    assert_eq!(splits, vec![1, 2]);
    assert!(finished);
    let StagePhase::Finished(res) = &session.phase else {
        panic!("expected StagePhase::Finished");
    };
    assert!((res.penalties_s - 20.0).abs() < 1e-4); // 10s false start + 10s call for help
    assert_eq!(res.resets_count, 1);
    assert_eq!(format_stage_time(65.43), "01:05.43");

    // Verify roadside spare tyre change applies exact +90 s penalty per tyre while Running.
    session.reset();
    session.phase = StagePhase::Running;
    let ev = session.apply_spare_tyre_change(1);
    assert!(matches!(
        ev,
        StageEvent::SpareTyreChanged {
            tyres_changed: 1,
            penalty_s
        } if (penalty_s - 90.0).abs() < 1e-4
    ));
    assert!((session.penalties_s - 90.0).abs() < 1e-4);
    assert!(session.banner.as_ref().is_some_and(|b| b.title.contains("TYRE CHANGED")));
}

#[test]
fn real_rsf_loch_ard_and_kaihuavaara_stage_sessions_load_and_fire_voice_clips() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.is_dir() {
        eprintln!("skipping real stage session test: out/rbr_game missing");
        return;
    }

    for stem in ["Maps/127-Loch Ard/track-127_N", "Maps/track-10_O"] {
        let base = game_root.join(stem);
        let dl = DrivelineTrack::load_for_stage(&base);
        assert!(dl.len() > 200, "expected driveline for {stem}");
        let (start_pos, _) = dl.sample_at_distance(80.0).unwrap();
        let mut session = StageSession::load_for_stage(&game_root, &base, start_pos, true);
        assert!(
            session.pacenotes.note_count() >= 50,
            "{stem} should have >=50 pacenotes, got {}",
            session.pacenotes.note_count()
        );
        assert!(
            session.stage_length_m() > 3000.0,
            "{stem} stage length too short: {}",
            session.stage_length_m()
        );

        // Simulate gliding along the first 1,000m of the real driveline and verify real .ogg voice clips fire!
        let mut clips_fired = 0usize;
        let mut notes_fired = 0usize;
        let inputs = CarInputs::default();
        for step in 0..100 {
            let d = 80.0 + step as f32 * 10.0;
            let (pos, _) = session.driveline.sample_at_distance(d).unwrap();
            let v = make_vehicle_at(pos, 22.0, 3, 5000.0);
            for ev in session.update(&v, &inputs, 0.45) {
                if let StageEvent::PaceNoteAudio { clips, .. } = ev {
                    notes_fired += 1;
                    for p in &clips {
                        assert!(p.is_file(), "missing pacenote ogg: {}", p.display());
                    }
                    clips_fired += clips.len();
                }
            }
        }
        assert!(
            notes_fired >= 5 && clips_fired >= 5,
            "{stem}: expected >=5 pacenote audio calls & clips, got {notes_fired} notes / {clips_fired} clips"
        );
    }
}

#[test]
fn real_rsf_campaign_service_park_school_setup_and_tv_cameras() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.is_dir() {
        return;
    }

    // 1. Live Car Setup .lsp validation & application onto real CarPhysicsConfig.
    let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).expect("open VFS");
    let (pack_name, src) = rbr_physics::resolve_physics_for_car(
        &game_root,
        Some("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"),
        None,
    )
    .expect("resolve 124 Abarth physics");
    let mut cfg = rbr_physics::CarPhysicsConfig::load(
        &vfs,
        &pack_name,
        &src,
        rbr_physics::StageSurface::Gravel,
    )
    .expect("load CarPhysicsConfig");
    let ranges = rbr_formats::setup::CarSetupRanges::load_for_car(&src, &vfs, "gravel")
        .expect("load r_gravel.lsp");
    let mut setup = rbr_formats::setup::CarSetupDoc::load_default_for_car(&src, &vfs, "gravel")
        .expect("load d_gravel.lsp");
    let orig_spring = setup.corners[0].spring_stiffness;
    let new_spring = ranges.corners[0]
        .spring_stiffness
        .nudge(orig_spring, 10);
    setup.corners[0].spring_stiffness = new_spring;
    setup.corners[1].spring_stiffness = new_spring;
    setup.clamp_to_ranges(&ranges);

    // Round-trip canonical `.lsp` text and apply onto live physics config.
    let reparsed = rbr_formats::setup::CarSetupDoc::from_lsp(
        &rbr_formats::lsp::LspDocument::parse_str(&setup.to_lsp_string()).unwrap(),
        "test",
    )
    .unwrap();
    cfg.apply_setup(&reparsed);
    assert!((cfg.wheels[0].spring_stiffness - new_spring).abs() < 1.0);
    let extracted = cfg.extract_setup();
    assert!((extracted.corners[0].spring_stiffness - new_spring).abs() < 1.0);

    // 2. Real season.dat + aidrv.ini + times.ini + repair.ini campaign & timed Service Park.
    let season = rbr_formats::season::SeasonData::load_from_game_root(&game_root).unwrap();
    let ai = rbr_formats::season::AiDriverRoster::load_from_misc_rbz(&game_root).unwrap();
    let par =
        rbr_formats::season::StageParTimes::load_from_misc_rbz(&game_root, "Misc/times.ini")
            .unwrap();
    let catalog = rbr_formats::catalog::GameCatalog::scan(&game_root);
    let repair_tree = rbr_formats::season::RepairPartTree::parse_bytes(
        &src.read_file(&vfs, "repair.ini").unwrap(),
    )
    .unwrap();
    let mut camp = rbr_gameplay::RallyCampaign::from_season_index(
        &season, 1, 1, &catalog, &par, ai, "Driver",
    )
    .expect("England rally campaign");
    assert_eq!(camp.itinerary.len(), 7);
    assert_eq!(camp.standings.len(), 14); // Retail 14-entrant roster: Player + 13 AI (displacing Team 0 seat 0, A4-O4-1)

    let mut dmg = rbr_physics::VehicleDamageState {
        radiator_damage: 0.75,
        ..rbr_physics::VehicleDamageState::default()
    };
    dmg.damper_fade[0] = 0.50;
    // Retail Service Park schedule (`RBR!0x005d3b9b`): 20 min after SS1 (idx 0) and SS3 (idx 2),
    // 40 min overnight after SS4 (idx 3), none after SS2 (idx 1).
    camp.record_player_stage_finish(210.0, 0.0, dmg, Some(&repair_tree));
    assert!(camp.active_service_park.is_some());
    assert_eq!(camp.active_service_park.as_ref().unwrap().allowed_minutes, 20);
    let _pen = camp.commit_service_park();
    assert!(camp.persistent_damage.radiator_damage < 1e-4);
    camp.record_player_stage_finish(215.0, 0.0, dmg, Some(&repair_tree));
    assert!(camp.active_service_park.is_none());

    // 3. Real bstrings.eng Rally School curriculum & real .dls Trackside TV cameras.
    let eng = rbr_formats::locale::LocaleStringTable::load_from_game_root(&game_root, "eng")
        .unwrap();
    let school = rbr_gameplay::RallySchoolCurriculum::build(Some(&eng));
    assert_eq!(school.lessons.len(), 17);
    assert!(school.lessons.iter().any(|l| l.code == "A11" && l.briefing.contains("scandinavian")));

    let base = game_root.join("Maps/track-13_O");
    let dl = DrivelineTrack::load_for_stage(&base);
    let dls = rbr_formats::dls::DlsFile::parse(&std::fs::read(base.with_extension("dls")).unwrap())
        .unwrap();
    let mut tv = rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(Some(&dls), &dl);
    assert!(tv.is_authored_dls());
    assert!(tv.zone_count() >= 30);
    let (p1, _) = dl.sample_at_distance(100.0).unwrap();
    let (p2, _) = dl.sample_at_distance(1200.0).unwrap();
    let f1 = tv.evaluate(100.0, p1, Vec3::ZERO, 0.016);
    let f2 = tv.evaluate(1200.0, p2, Vec3::ZERO, 0.016);
    assert_ne!(f1.active_cam_id, f2.active_cam_id);
}

#[test]
fn stage_session_overrides_survive_reset_and_preserve_markers() {
    use rbr_formats::dls::DlsCalloutNote;
    use std::path::Path;

    let game_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let stage_base = game_root.join("Maps/track-41_O");
    if !stage_base.with_extension("dls").is_file() {
        return;
    }
    let mut sess = StageSession::load_for_stage(&game_root, &stage_base, Vec3::ZERO, false);
    let orig_markers = sess.markers;
    let orig_defaults = sess.pacenotes.default_notes().to_vec();
    assert!(!orig_defaults.is_empty());
    assert!(!sess.pacenotes.is_modified_from_default());

    let ov = rbr_formats::pacenote::StagePaceNoteOverrides {
        stage_spec: "Maps/track-41_O".to_string(),
        style: Some("Numeric".to_string()),
        notes: vec![
            DlsCalloutNote {
                note_id: 102,
                flags: rbr_formats::pacenote::flags::DONT_CUT | rbr_formats::pacenote::flags::NO_LINK,
                distance_m: orig_markers.start_m + 60.0,
            },
            DlsCalloutNote {
                note_id: 303,
                flags: rbr_formats::pacenote::flags::MAYBE,
                distance_m: orig_markers.start_m + 140.0,
            },
        ],
        control_notes: Vec::new(),
    };
    sess.apply_pacenote_overrides(&ov);
    assert_eq!(sess.markers, orig_markers, "markers must never be altered by pacenote overrides");
    assert_eq!(sess.pacenotes.default_notes(), &orig_defaults[..]);
    assert_eq!(sess.pacenotes.notes().len(), 2);
    assert!(sess.pacenotes.is_modified_from_default());

    // `[R]` full stage reset must preserve active overridden pacenotes while rewinding cursor.
    sess.reset();
    assert_eq!(sess.markers, orig_markers);
    assert_eq!(sess.pacenotes.notes().len(), 2);
    assert_eq!(sess.pacenotes.notes()[0].note_id, 102);
    assert_eq!(
        sess.pacenotes.peek_next(orig_markers.start_m).map(|n| n.note_id),
        Some(102)
    );
}
