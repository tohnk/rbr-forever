//! Phase 5 Section 4 (`rbr-gameplay`) audit invariant & regression suite covering tickets
//! `G1-1` through `G1-8` against real shipped RSF/vanilla assets and synthetic counterexamples.

use std::net::UdpSocket;
use std::path::{Path, PathBuf};

use glam::{Quat, Vec3};
use rbr_formats::catalog::GameCatalog;
use rbr_formats::dls::{DlsCalloutNote, DlsFile, DlsStageMarkers};
use rbr_formats::pacenote::PaceNoteCatalog;
use rbr_formats::replay::{
    RPL_FLAG_CALL_FOR_HELP, RPL_FLAG_RESPAWN, ReplayFrame, ReplayHeader, ReplayRecording,
    RplControlFrame, RplInputRecorder, RplReplayFile,
};
use rbr_formats::season::{
    AiDriverProfile, AiDriverRoster, SeasonData, SeasonRally, SeasonRallySetup, SeasonStageSlot,
    StageParTimes,
};
use rbr_gameplay::stage_loop::{CALL_FOR_HELP_PENALTY_S, FALSE_START_PENALTY_S};
use rbr_gameplay::{
    DeterministicReplayConfig, DrivelineSample, DrivelineTrack, HotseatSession, NgpTelemetryPacket,
    PaceNoteScheduler, RallyCampaign, RallySchoolCurriculum, ReplayPlayer, ReplayPose,
    ReplayRecorder, SchoolMedal, SchoolTriggerSession, StageEvent, StagePhase, StageSession,
    TracksideTvCameraController, UdpTelemetryBroadcaster, simulate_rpl_deterministically,
};
use rbr_physics::{
    CarInputs, CarPhysicsConfig, StageSurface, SurfaceDatabase, TyreCompound, VehicleDamageState,
    VehicleState, WheelState, flat_test_stage_with_surfaces, phys_to_render,
};

fn game_root() -> Option<PathBuf> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    root.is_dir().then_some(root)
}

fn straight_driveline(count: usize, step_m: f32) -> DrivelineTrack {
    let samples = (0..count)
        .map(|i| DrivelineSample {
            position: Vec3::new(0.0, -(i as f32) * step_m, 0.0),
            tangent: Vec3::NEG_Y,
            distance_m: i as f32 * step_m,
        })
        .collect();
    DrivelineTrack::from_samples(samples)
}

fn vehicle_at(pos: Vec3, vel: Vec3) -> VehicleState {
    let fwd_speed = -vel.y;
    VehicleState {
        cog_pos_phys: pos,
        car_origin_phys: pos,
        orientation_phys: Quat::IDENTITY,
        linear_vel_phys: vel,
        angular_vel_phys: Vec3::ZERO,
        forward_speed_mps: fwd_speed,
        speed_kmh: vel.length() * 3.6,
        gear_idx: 2,
        wheels: std::array::from_fn(|_| WheelState::default()),
        ..VehicleState::default()
    }
}

#[test]
fn g1_1_driveline_continuity_on_shipped_bergheim_and_school_a8_and_a9() {
    // 1. Boundary guards: non-finite final sample distance forces recompute; non-finite query stays finite.
    let bad_dl = DrivelineTrack::from_samples(vec![
        DrivelineSample {
            position: Vec3::ZERO,
            tangent: Vec3::NEG_Y,
            distance_m: 0.0,
        },
        DrivelineSample {
            position: Vec3::new(0.0, -50.0, 0.0),
            tangent: Vec3::NEG_Y,
            distance_m: f32::INFINITY,
        },
    ]);
    assert!(
        bad_dl.total_length_m().is_finite() && (bad_dl.total_length_m() - 50.0).abs() < 1e-3,
        "non-finite trailing distance_m must trigger Euclidean recompute"
    );
    let nan_proj = bad_dl.project(Vec3::new(f32::NAN, 0.0, 0.0), Some(0));
    assert!(nan_proj.distance_m.is_finite() && nan_proj.nearest_point.is_finite());

    let Some(root) = game_root() else {
        return;
    };

    // 2. Shipped multi-lap circuit Maps/151-Bergheim/track-151_O (~647 m/lap, 0.04 m crossing).
    let bergheim_base = root.join("Maps/151-Bergheim/track-151_O");
    let bergheim_dl = DrivelineTrack::load_for_stage(&bergheim_base);
    assert!(bergheim_dl.len() >= 400);

    let (p_lap1_a, t_lap1_a) = bergheim_dl.sample_at_distance(159.6).unwrap();
    let proj_a = bergheim_dl.project_near_distance(p_lap1_a, 159.6, 80.0);
    assert!(
        (proj_a.distance_m - 159.6).abs() < 5.0,
        "initial anchor at 159.6m must stay on Lap 1, got {}",
        proj_a.distance_m
    );
    let left_a = Vec3::new(-t_lap1_a.y, t_lap1_a.x, 0.0).normalize_or(Vec3::X);
    let proj_a2 = bergheim_dl.project(p_lap1_a + left_a * 0.40, Some(proj_a.segment_index));
    assert!(
        (proj_a2.distance_m - proj_a.distance_m).abs() < 20.0,
        "0.40 m movement on Bergheim must not teleport across laps: {} -> {}",
        proj_a.distance_m,
        proj_a2.distance_m
    );

    // Also test d=520m crossing zone with 1.0 m lateral offset and 60 m off-track excursion.
    let (p520, t520) = bergheim_dl.sample_at_distance(520.0).unwrap();
    let p520_anchor = bergheim_dl.project_near_distance(p520, 520.0, 80.0);
    let left520 = Vec3::new(-t520.y, t520.x, 0.0).normalize_or(Vec3::X);
    let p520_drift = bergheim_dl.project(p520 + left520 * 1.0, Some(p520_anchor.segment_index));
    assert!(
        (p520_drift.distance_m - 520.0).abs() < 25.0,
        "1 m lateral drift at Bergheim 520m must stay on Lap 1, got {}",
        p520_drift.distance_m
    );
    let p520_offtrack = bergheim_dl.project(p520 + left520 * 60.0, Some(p520_anchor.segment_index));
    assert!(
        (p520_offtrack.distance_m - 520.0).abs() < 95.0,
        "60 m off-track excursion must not global-jump onto Lap 2/3, got {}",
        p520_offtrack.distance_m
    );

    // Verify continuous trajectory hint reaches Lap 2 accurately.
    let lap2_positions: Vec<Vec3> = (0..=100)
        .map(|k| bergheim_dl.sample_at_distance(k as f32 * 10.0).unwrap().0)
        .collect();
    let lap2_hint = bergheim_dl
        .project_trajectory_hint(lap2_positions.iter().copied(), 0.0)
        .expect("trajectory hint");
    let lap2_proj = bergheim_dl.project(*lap2_positions.last().unwrap(), Some(lap2_hint));
    assert!(
        (lap2_proj.distance_m - 1000.0).abs() < 15.0,
        "continuous trajectory hint must track into Lap 2 (~1000m), got {}",
        lap2_proj.distance_m
    );

    // 3. Shipped Rally School A8 (`Maps/track-88_M`): start (9.8 m) and finish (498.4 m) are 5.68 m apart.
    let a8_base = root.join("Maps/track-88_M");
    let a8_dl = DrivelineTrack::load_for_stage(&a8_base);
    let (start_pos, start_tan) = a8_dl.sample_at_distance(18.77).unwrap();
    let mut sess = StageSession::load_for_stage(&root, &a8_base, start_pos, true);
    assert!(
        sess.projection.distance_m < 40.0,
        "A8 spawn must anchor near Start, got {}",
        sess.projection.distance_m
    );
    let (fin_pos, _) = a8_dl.sample_at_distance(505.7).unwrap();
    let toward_fin = (fin_pos - start_pos).normalize_or(start_tan);
    for step_dist in [0.21_f32, 2.0, 4.54] {
        let v = vehicle_at(start_pos + toward_fin * step_dist, toward_fin * 5.0);
        let evs = sess.update(&v, &CarInputs::default(), 0.05);
        assert!(
            !evs.iter().any(|e| matches!(e, StageEvent::StageFinished { .. })),
            "drifting {step_dist} m near A8 start must never false-finish at 505m (dist={})",
            sess.projection.distance_m
        );
        assert!(
            sess.projection.distance_m < 100.0,
            "A8 projection must stay near start leg, got {}",
            sess.projection.distance_m
        );
    }

    // 4. Full 60 Hz (32 km/h, 0.15 m/step) centerline traces on shipped `track-89_M` and `track-88_M`:
    //    must NEVER jump legs (e.g. 55.65->176.49 m, 303.37->420.10 m) or false-finish at 261 m!
    for stem in ["Maps/track-89_M", "Maps/track-88_M"] {
        let base = root.join(stem);
        let dl = DrivelineTrack::load_for_stage(&base);
        let dls = DlsFile::parse(&std::fs::read(base.with_extension("dls")).unwrap()).unwrap();
        let markers = dls.stage_markers().expect("stage markers");
        let (p0, _) = dl.sample_at_distance(markers.start_m).unwrap();
        let mut s = StageSession::load_for_stage(&root, &base, p0, true);
        let mut hint_proj = dl.project_near_distance(p0, markers.start_m, 80.0);
        let mut arc = markers.start_m;
        let mut finished_at_arc = None;
        while arc <= markers.finish_m + 5.0 {
            let (pos, tan) = dl.sample_at_distance(arc).unwrap();
            let next_hint = dl.project(pos, Some(hint_proj.segment_index));
            assert!(
                (next_hint.distance_m - hint_proj.distance_m).abs() < 25.0,
                "{stem} direct hinted project jumped at arc={arc:.2}: {} -> {}",
                hint_proj.distance_m,
                next_hint.distance_m
            );
            hint_proj = next_hint;

            let prev_d = s.projection.distance_m;
            let v = vehicle_at(pos, tan * 8.9);
            let evs = s.update(&v, &CarInputs::default(), 1.0 / 60.0);
            assert!(
                (s.projection.distance_m - prev_d).abs() < 15.0,
                "{stem} StageSession jumped at arc={arc:.2}: {prev_d:.3} -> {:.3}",
                s.projection.distance_m
            );
            if evs.iter().any(|e| matches!(e, StageEvent::StageFinished { .. })) {
                finished_at_arc = Some(arc);
                break;
            }
            arc += 0.15;
        }
        let fin_arc = finished_at_arc.expect("centerline trace must eventually reach Finish");
        assert!(
            (fin_arc - markers.finish_m).abs() < 5.0,
            "{stem} emitted StageFinished prematurely at arc={fin_arc:.2} vs authored finish {:.2}",
            markers.finish_m
        );
    }
}

#[test]
fn g1_2_pacenote_forward_braking_never_double_fires_and_reverse_still_rewinds() {
    let catalog = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));

    // 1. Synthetic forward heavy braking (`callout_lead_s = 2.5` & `6.0`) + small suspension rock.
    for lead_s in [2.5_f32, 6.0] {
        // Also pass unsorted notes to confirm `new()` sorts them cleanly.
        let mut sched = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote {
                    note_id: 2,
                    flags: 0,
                    distance_m: 635.0,
                },
                DlsCalloutNote {
                    note_id: 999_999, // unformattable id
                    flags: 0,
                    distance_m: 600.0,
                },
            ],
            catalog.clone(),
        );
        sched.set_callout_lead_s(lead_s);
        sched.set_callout_lead_s(f32::NAN); // must not poison lead_s
        assert!(
            sched.peek_next(500.0).is_some_and(|n| n.note_id == 2),
            "peek_next must skip unformattable note IDs"
        );
        sched.seek_to_distance(450.0);

        let c1 = sched.update(500.0, 40.0, 0.016);
        let c2 = sched.update(530.0, 12.0, 0.016);
        let c3 = sched.update(529.8, -0.2, 0.016); // minor suspension rock back
        let c4 = sched.update(570.0, 12.0, 0.016);
        let counts = [c1.len(), c2.len(), c3.len(), c4.len()];
        assert_eq!(
            counts,
            [1, 0, 0, 0],
            "lead={lead_s}: forward braking + tiny rock must fire note once, got {counts:?}"
        );
    }

    // 2. Continuous 60 Hz reversing (`-0.08 m/frame`) MUST still re-arm and re-emit on re-approach.
    let mut rev_sched = PaceNoteScheduler::new(
        vec![DlsCalloutNote {
            note_id: 2,
            flags: 0,
            distance_m: 100.0,
        }],
        catalog.clone(),
    );
    assert_eq!(rev_sched.update(65.0, 20.0, 0.016).len(), 1);
    let mut d = 65.0_f32;
    while d > 10.0 {
        d = (d - 0.08).max(10.0);
        assert!(rev_sched.update(d, -5.0, 0.016).is_empty());
    }
    assert_eq!(
        rev_sched.update(65.0, 20.0, 0.016).len(),
        1,
        "continuous 60 Hz reversing behind note must re-arm it on re-approach"
    );

    // 3. Shipped Sikakama (`Maps/track-12_O.dls`) note around 300.18 m under strictly forward braking.
    if let Some(root) = game_root() {
        let dls_path = root.join("Maps/track-12_O.dls");
        let dls = DlsFile::parse(&std::fs::read(&dls_path).unwrap()).unwrap();
        let notes = dls.callout_notes();
        let target = notes
            .iter()
            .copied()
            .find(|n| (n.distance_m - 300.18).abs() < 2.0)
            .expect("Sikakama ~300.18m note");
        let mut sched = PaceNoteScheduler::new(vec![target], PaceNoteCatalog::load_from_game_root(&root));
        sched.set_callout_lead_s(2.5);
        sched.seek_to_distance(120.0);
        let a = sched.update(170.0, 40.0, 0.016);
        let b = sched.update(205.0, 10.0, 0.016);
        let c = sched.update(245.0, 10.0, 0.016);
        assert_eq!(
            [a.len(), b.len(), c.len()],
            [1, 0, 0],
            "Sikakama 300.18m note must fire once under forward braking"
        );
    }
}

#[test]
fn g1_3_jump_start_immediate_running_slow_backward_roll_reset_steps_and_cfh_guard() {
    let dl = straight_driveline(100, 5.0);
    let markers = DlsStageMarkers {
        start_m: 10.0,
        split1_m: Some(150.0),
        split2_m: Some(300.0),
        finish_m: 450.0,
        stop_control_m: Some(490.0),
    };
    let catalog = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
    let start_pos = Vec3::new(0.0, -10.0, 0.0);
    let mut sess = StageSession::from_parts(
        "JumpStartTest".to_string(),
        10,
        dl,
        markers,
        PaceNoteScheduler::new(Vec::new(), catalog),
        start_pos,
        false,
    );

    // 1. Manual CFH & spectator recovery MUST return None during Countdown without mutating state.
    assert!(sess.trigger_call_for_help().is_none());
    assert!(sess.trigger_spectator_recovery().is_none());
    assert_eq!(sess.resets_count, 0);
    assert_eq!(sess.penalties_s, 0.0);

    // 2. Slow backward roll (0.5 m/s over 0.5 m behind start) must NOT trigger false start.
    for step in 1..=10 {
        let pos = Vec3::new(0.0, -10.0 + step as f32 * 0.05, 0.0); // rolling +Y (backward)
        let v = vehicle_at(pos, Vec3::new(0.0, 0.5, 0.0));
        let evs = sess.update(&v, &CarInputs::default(), 0.1);
        assert!(
            !sess.false_start && !evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
            "slow backward roll (0.5 m/s, 0.5 m) must not trigger false start"
        );
    }
    assert!(matches!(sess.phase, StagePhase::Countdown { .. }));

    // 3. Non-finite dt must not poison countdown or race_time_s.
    let _ = sess.update(&vehicle_at(start_pos, Vec3::ZERO), &CarInputs::default(), f32::NAN);
    assert!(sess.race_time_s.is_finite());
    assert!(matches!(sess.phase, StagePhase::Countdown { remaining_s } if remaining_s.is_finite()));

    // 4. Jump-start enters Running IMMEDIATELY (`RBR!0x00579430`) and clocks subsequent splits.
    let jump_v = vehicle_at(Vec3::new(0.0, -11.0, 0.0), Vec3::new(0.0, -10.0, 0.0));
    let evs = sess.update(&jump_v, &CarInputs::default(), 0.1);
    assert!(sess.false_start);
    assert!((sess.penalties_s - FALSE_START_PENALTY_S).abs() < 1e-4);
    assert!(evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })));
    assert!(
        matches!(sess.phase, StagePhase::Running),
        "jump-start must immediately transition from Countdown to Running"
    );
    assert!(sess.race_time_s > 1.5, "remaining countdown added to race_time_s");

    // Driving past Split 1 (150 m) right away MUST emit SplitCrossed!
    let mut saw_split1 = false;
    for i in 1..=18 {
        let d = 10.0 + i as f32 * 10.0;
        let v = vehicle_at(Vec3::new(0.0, -d, 0.0), Vec3::new(0.0, -30.0, 0.0));
        for ev in sess.update(&v, &CarInputs::default(), 0.1) {
            if matches!(ev, StageEvent::SplitCrossed { split_index: 1, .. }) {
                saw_split1 = true;
            }
        }
    }
    assert!(saw_split1 && sess.split1_s.is_some(), "Split 1 must trigger after jump-start");

    // 5. Final 0.05 s window must NOT be exempt from false start (`RBR!0x004783b0` case 0x15).
    sess.reset();
    assert_eq!(sess.total_steps, 0, "StageSession::reset must reset total_steps to 0");
    // Verify post-reset tick 1 suppresses spurious ChassisImpact just like a fresh session!
    let mut impact_v = vehicle_at(start_pos, Vec3::ZERO);
    impact_v.last_impact_impulse_ns = 2500.0;
    let reset_tick1_evs = sess.update(&impact_v, &CarInputs::default(), 0.1);
    assert!(
        !reset_tick1_evs.iter().any(|e| matches!(e, StageEvent::ChassisImpact { .. })),
        "first tick after reset() must suppress settle impact (total_steps <= 5)"
    );

    // Advance countdown to remaining_s = 0.04 s, then cross start beam at rem = 0.03 s.
    sess.reset();
    sess.phase = StagePhase::Countdown { remaining_s: 0.04 };
    let late_creep = vehicle_at(Vec3::new(0.0, -10.8, 0.0), Vec3::new(0.0, -0.5, 0.0));
    let late_evs = sess.update(&late_creep, &CarInputs::default(), 0.01);
    assert!(
        sess.false_start && late_evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
        "crossing start beam with 0.03 s remaining must trigger false start (no 50 ms loophole)"
    );

    // 6. Fast reverse (> 1.0 m/s while 0 < rem < 4.0) matches retail `RBR!0x00579590`.
    sess.reset();
    let fast_rev = vehicle_at(start_pos, Vec3::new(0.0, 2.0, 0.0));
    let fast_rev_evs = sess.update(&fast_rev, &CarInputs::default(), 0.1);
    assert!(
        sess.false_start && fast_rev_evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
        "speed > 1.0 m/s during countdown must match retail RBR!0x00579590"
    );

    // 7. Slow forward gravity roll behind authored `.dls` Start beam (`A5` spawn ~5.47 m vs
    //    authored start beam 10.170 m at 0.289 m/s) must NOT false-start before crossing the beam!
    if let Some(root) = game_root() {
        let a5_base = root.join("Maps/track-86_M");
        let a5_dl = DrivelineTrack::load_for_stage(&a5_base);
        let (spawn_p, _) = a5_dl.sample_at_distance(5.47).unwrap();
        let mut a5_sess = StageSession::load_for_stage(&root, &a5_base, spawn_p, false);
        assert!(a5_sess.markers.start_m > 9.5);
        // Coast gently at 0.289 m/s past 5.828 m (+0.36 m from spawn, still > 4 m before start beam).
        for step in 1..=25 {
            let d = 5.47 + step as f32 * 0.029;
            let (p, tan) = a5_dl.sample_at_distance(d).unwrap();
            let v = vehicle_at(p, tan * 0.289);
            let evs = a5_sess.update(&v, &CarInputs::default(), 0.1);
            assert!(
                !a5_sess.false_start
                    && !evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
                "slow forward roll at d={d:.3}m (0.289 m/s) before authored start {:.3}m must not false-start",
                a5_sess.markers.start_m
            );
        }
        assert!(matches!(a5_sess.phase, StagePhase::Countdown { .. }));
        // Crossing the authored start beam (10.170 m) while rem > 0 DOES trigger false start!
        let (p_cross, tan_cross) = a5_dl.sample_at_distance(a5_sess.markers.start_m + 0.15).unwrap();
        let v_cross = vehicle_at(p_cross, tan_cross * 0.5);
        let cross_evs = a5_sess.update(&v_cross, &CarInputs::default(), 0.1);
        assert!(
            a5_sess.false_start
                && matches!(a5_sess.phase, StagePhase::Running)
                && cross_evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
            "crossing authored start beam during countdown must trigger false start & enter Running"
        );
    }

    // 8. CFH returns None in Finished phase as well.
    sess.phase = StagePhase::Finished(rbr_gameplay::StageResult {
        raw_time_s: 30.0,
        penalties_s: 0.0,
        total_time_s: 30.0,
        split1_s: None,
        split2_s: None,
        false_start: false,
        resets_count: 0,
        impact_count: 0,
        tyres_changed: 0,
        max_speed_kmh: 100.0,
    });
    assert!(sess.trigger_call_for_help().is_none());
    assert!(sess.trigger_spectator_recovery().is_none());
    let _ = CALL_FOR_HELP_PENALTY_S;
}

#[test]
fn g1_4_ngp_telemetry_units_signs_centripetal_angular_accel_spline_progress_and_reset() {
    let dl = straight_driveline(20, 10.0); // 19 segments of 10 m each -> total 190 m
    let markers = DlsStageMarkers {
        start_m: 0.0,
        split1_m: None,
        split2_m: None,
        finish_m: 190.0,
        stop_control_m: None,
    };
    let mut sess = StageSession::from_parts(
        "TelemTest".to_string(),
        42,
        dl,
        markers,
        PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        ),
        Vec3::new(0.0, -25.0, 0.0), // segment 2, t = 0.5 -> spline_param = 2.5
        true,
    );
    let _ = sess.update(
        &vehicle_at(Vec3::new(0.0, -25.0, 0.0), Vec3::ZERO),
        &CarInputs::default(),
        0.01,
    );

    // 1. Controlled steady-speed left turn: v_body = (0, -20, 0), omega_z = +0.4 rad/s, dt = 0.01 s.
    let dt = 0.01_f32;
    let yaw_rate = 0.4_f32;
    let prev_world_vel = Vec3::new(0.0, -20.0, 0.0);
    let q_next = Quat::from_rotation_z(yaw_rate * dt);
    let next_world_vel = q_next * Vec3::new(0.0, -20.0, 0.0);
    let v_turn = VehicleState {
        cog_pos_phys: Vec3::new(0.0, -25.0, 0.0),
        orientation_phys: q_next,
        linear_vel_phys: next_world_vel,
        angular_vel_phys: Vec3::new(0.1, 0.2, yaw_rate), // pitch, roll, yaw in body/world ~aligned
        ..VehicleState::default()
    };
    let pkt = NgpTelemetryPacket::from_live(
        &sess,
        &v_turn,
        &CarInputs::default(),
        Some(prev_world_vel),
        Some(Vec3::new(0.0, 0.0, 0.0)),
        dt,
    );

    // Centripetal sway acceleration: -8.0 / 9.81 ≈ -0.8155 g (matching NGP!0x100b6bb0 + 0x100ccf70).
    assert!(
        (pkt.accelerations.sway - (-0.8155)).abs() < 0.01,
        "steady left turn must emit ~ -0.816 g sway accel, got {}",
        pkt.accelerations.sway
    );
    assert!(
        (pkt.velocities.surge - 20.0).abs() < 0.01,
        "forward surge velocity must be +20 m/s, got {}",
        pkt.velocities.surge
    );
    // Angular velocity in deg/s with (-y, -x, +z) sign convention!
    assert!(
        (pkt.velocities.yaw - yaw_rate.to_degrees()).abs() < 0.05,
        "yaw velocity must be deg/s (+22.92), got {}",
        pkt.velocities.yaw
    );
    assert!(
        pkt.velocities.roll < -10.0 && pkt.velocities.pitch < -5.0,
        "roll/pitch velocities must be negated deg/s (-y, -x), got roll={} pitch={}",
        pkt.velocities.roll,
        pkt.velocities.pitch
    );
    // Angular accelerations in deg/s^2 must be populated (non-zero!).
    assert!(
        (pkt.accelerations.yaw - (yaw_rate / dt).to_degrees()).abs() < 1.0,
        "yaw acceleration must be deg/s^2 (~2292), got {}",
        pkt.accelerations.yaw
    );
    // stage_progress must be spline_param (~2.5), not normalized 0..1 (~0.13).
    assert!(
        (pkt.stage_progress - 2.5).abs() < 1e-3,
        "stage_progress must match carInfo+0x13c spline param 2.5, got {}",
        pkt.stage_progress
    );

    // 2. UDP loopback reset test: restart after 20 m/s forward must emit 0.0 g surge (not -1000).
    let rx = UdpSocket::bind("127.0.0.1:0").expect("bind loopback rx");
    rx.set_nonblocking(false).unwrap();
    rx.set_read_timeout(Some(std::time::Duration::from_secs(2))).unwrap();
    let addr = rx.local_addr().unwrap();
    let mut tx = UdpTelemetryBroadcaster::bind(addr).expect("bind tx");

    let fast_v = vehicle_at(Vec3::new(0.0, -25.0, 0.0), Vec3::new(0.0, -20.0, 0.0));
    tx.send_live(&sess, &fast_v, &CarInputs::default(), 0.02);
    let mut buf = [0u8; 664];
    assert_eq!(rx.recv(&mut buf).unwrap(), 664);

    // Simulate stage restart / CFH reset!
    tx.reset();
    let stopped_v = vehicle_at(Vec3::ZERO, Vec3::ZERO);
    tx.send_live(&sess, &stopped_v, &CarInputs::default(), 0.02);
    assert_eq!(rx.recv(&mut buf).unwrap(), 664);
    let wire_acc_surge = f32::from_le_bytes(buf[112..116].try_into().unwrap());
    assert!(
        wire_acc_surge.abs() < 1e-6,
        "first packet after UdpTelemetryBroadcaster::reset() must emit 0.0 surge accel, got {wire_acc_surge}"
    );
}

#[test]
fn g1_5_finland_season_lookup_dnf_zero_points_and_campaign_hotseat_guards() {
    // 1. Shipped season.dat + GameCatalog: all 126 slots resolve exact stage_id (Finland 12->12, 15->15).
    if let Some(root) = game_root() {
        let season = SeasonData::load_from_game_root(&root).unwrap();
        let catalog = GameCatalog::scan(&root);
        let par = StageParTimes::load_from_misc_rbz(&root, "Misc/times.ini").unwrap();
        let ai = AiDriverRoster::load_from_misc_rbz(&root).unwrap();

        let mut total_slots = 0usize;
        for (ri, rally) in season.rallies.iter().enumerate() {
            for tier in 1u8..=3 {
                let camp = RallyCampaign::from_season_rally(
                    rally,
                    ri,
                    season.rallies.len(),
                    tier,
                    &catalog,
                    &par,
                    ai.clone(),
                    "Tester",
                );
                for st in &camp.itinerary {
                    total_slots += 1;
                    let low = st.stage_spec.to_ascii_lowercase();
                    let expected = format!("track-{}_", st.stage_id);
                    assert!(
                        low.contains(&expected),
                        "rally={} tier={tier} slot stage_id={} resolved to wrong spec '{}'",
                        rally.name,
                        st.stage_id,
                        st.stage_spec
                    );
                }
            }
        }
        assert_eq!(total_slots, 126);
    }

    // 2. Retired (DNF) driver on reduced roster must earn 0 championship points (not 8).
    // 3. Re-entering record_player_stage_finish while Service Park open or rally_finished is a no-op.
    let rally = SeasonRally {
        name: "Reduced".to_string(),
        setup: SeasonRallySetup::default(),
        stages: vec![
            SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id: 10,
                time_of_day: 0,
                tint_set: 0,
                hour: 9,
                minute: 0,
            },
            SeasonStageSlot {
                season_tier: 1,
                stage_index: 1,
                stage_id: 11,
                time_of_day: 0,
                tint_set: 0,
                hour: 11,
                minute: 0,
            },
            SeasonStageSlot {
                season_tier: 1,
                stage_index: 2,
                stage_id: 12,
                time_of_day: 0,
                tint_set: 0,
                hour: 13,
                minute: 0,
            },
        ],
    };
    let ai = AiDriverRoster {
        drivers: vec![AiDriverProfile {
            name: "Retired AI".to_string(),
            codriver: "Co".to_string(),
            photo_id: 0,
            technique: 5,
            temperament: 0,
            gravel_skill: 5,
            tarmac_skill: 5,
            snow_skill: 5,
            wet_skill: 5,
            speed: 5,
            endurance: 5,
            physical_condition: 9,
            history_string_id: 0,
            nationality: 3,
        }],
    };
    let mut camp = RallyCampaign::from_season_rally(
        &rally,
        0,
        1,
        1,
        &GameCatalog::default(),
        &StageParTimes::default(),
        ai,
        "Player",
    );
    // Force AI driver retirement before rally finishes.
    camp.standings
        .iter_mut()
        .find(|s| !s.is_player)
        .unwrap()
        .retired = true;

    camp.record_player_stage_finish(100.0, 0.0, VehicleDamageState::default(), None);
    assert_eq!(camp.current_stage_idx, 1);

    // Stage 2 opens Service Park; calling record_player_stage_finish again before commit must be ignored!
    camp.record_player_stage_finish(105.0, 0.0, VehicleDamageState::default(), None);
    assert!(camp.active_service_park.is_some());
    let time_before_dup = camp.standings.iter().find(|s| s.is_player).unwrap().total_time_s;
    camp.record_player_stage_finish(105.0, 0.0, VehicleDamageState::default(), None);
    let time_after_dup = camp.standings.iter().find(|s| s.is_player).unwrap().total_time_s;
    assert!(
        (time_before_dup - time_after_dup).abs() < 1e-4,
        "re-entering finish while Service Park is open must not double-add stage time"
    );

    let _ = camp.commit_service_park();
    assert_eq!(camp.current_stage_idx, 2);

    // Final stage completes rally; retired AI gets 0 pts, player gets 10 pts; re-entry must NOT double!
    camp.record_player_stage_finish(110.0, 0.0, VehicleDamageState::default(), None);
    assert!(camp.rally_finished);
    let player_pts_once = *camp.championship_points.get("Player").unwrap_or(&0);
    let ai_pts_once = *camp.championship_points.get("Retired AI").unwrap_or(&0);
    assert_eq!(player_pts_once, 10);
    assert_eq!(ai_pts_once, 0, "retired (DNF) driver must receive 0 championship points");

    camp.record_player_stage_finish(110.0, 0.0, VehicleDamageState::default(), None);
    assert_eq!(
        *camp.championship_points.get("Player").unwrap_or(&0),
        10,
        "re-entering finish after rally_finished must not double championship points"
    );

    // 4. Hotseat single-name preservation and terminal guard.
    let mut hs = HotseatSession::new_hotseat(
        "Maps/track-10_O".to_string(),
        "Stage".to_string(),
        "dry".to_string(),
        vec!["ALICE".to_string()],
    );
    assert_eq!(hs.drivers.len(), 2);
    assert_eq!(hs.drivers[0].name, "ALICE");
    assert_eq!(hs.drivers[1].name, "DRIVER 2");
    let _ = hs.record_active_driver_run(90.0, 0.0);
    let _ = hs.record_active_driver_run(95.0, 0.0);
    assert!(hs.round_complete);
    let d2_time_before = hs.drivers[1].total_time_s;
    let _ = hs.record_active_driver_run(95.0, 0.0);
    assert!(
        (hs.drivers[1].total_time_s - d2_time_before).abs() < 1e-4,
        "re-entering Hotseat finish after round_complete must not mutate last driver"
    );
}

#[test]
fn g1_6_school_b3_stop_box_a6_type3_gates_a2_no_false_flag_and_invalid_times() {
    let mut school = RallySchoolCurriculum::build(None);

    // 1. Persisted & direct invalid times (0, -1, NaN, +Inf) must NOT earn Gold or mutate best_time_s.
    let b3_idx = school.lessons.iter().position(|l| l.code == "B3").unwrap();
    for bad in [0.0_f32, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(school.lessons[b3_idx].record_attempt(bad), SchoolMedal::None);
        assert_eq!(school.lessons[b3_idx].best_time_s, None);
        assert_eq!(school.lessons[b3_idx].medal, SchoolMedal::None);
    }

    // Tampered INI file with 0.0 and -1.0 must also be rejected on load_progress.
    let tmp_ini = std::env::temp_dir().join("rbr_s4_school_invalid_test.ini");
    std::fs::write(&tmp_ini, "[B3]\nbest_time_s = 0.000\n\n[A6]\nbest_time_s = -1.000\n").unwrap();
    school.load_progress(&tmp_ini);
    let _ = std::fs::remove_file(&tmp_ini);
    assert_eq!(school.lessons[b3_idx].medal, SchoolMedal::None);
    assert_eq!(school.lessons[b3_idx].best_time_s, None);
    let a6_lesson = school.lessons.iter().find(|l| l.code == "A6").unwrap();
    assert_eq!(a6_lesson.medal, SchoolMedal::None);
    assert_eq!(a6_lesson.best_time_s, None);

    // 2. Lesson-specific gates from shipped `.dls` files (and standalone defaults).
    let dls_for = |tid: u32| -> Option<DlsFile> {
        let root = game_root()?;
        let bytes = std::fs::read(root.join(format!("Maps/track-{tid}_M.dls"))).ok()?;
        DlsFile::parse(&bytes).ok()
    };

    // B3 (Gravel Braking, track-83_M): type-4 stop gate at 160.392 m ± 34.1 m,
    // speed window 87..130 km/h at 113.31..115.91 m, authored times [9.0, 10.0, 11.0] s.
    let b3 = school.lessons.iter().find(|l| l.code == "B3").unwrap();
    let dls_b3 = dls_for(83);
    if let Some(d) = &dls_b3 {
        let ex = d.school_exercise().expect("track-83_M exercise block");
        assert!(ex.gates.iter().any(|g| g.gate_type == 4 && (g.distance_m - 160.392).abs() < 0.1));
        assert!(ex.gates.iter().any(|g| g.gate_type == 6 && (g.flags & 0x4) != 0));
    }
    let mut tr_b3 = SchoolTriggerSession::for_lesson_with_dls(b3, dls_b3.as_ref());
    assert!(tr_b3.requires_brake_stop);
    // Stopping far outside stop box (d = 50 m, before entering speed window) MUST NOT satisfy stop box!
    tr_b3.update_with_inputs(0.5, 0.0, 0.0, 0.0, 0.0, Some(50.0), false, 0.2);
    assert!(tr_b3.evaluate_pass().is_err(), "B3 stop outside 160.39±34.1m must not satisfy stop box");
    // Passing speed window [113.31..115.91] at 100 km/h and crossing 160 m flat-out with no stop MUST FAIL!
    tr_b3.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.2);
    tr_b3.update_with_inputs(90.0, 0.0, 0.0, 0.0, 0.0, Some(160.0), false, 0.2);
    assert!(tr_b3.evaluate_pass().is_err(), "B3 must fail at 90 km/h with no stop");
    // Stopping <= 1.0 km/h inside stop box (d = 162 m) MUST PASS for <= 9.0s (Gold) & 9.5s (Silver),
    // and FAIL (grade 0) at 12.0s (> 10.0s retail limit)!
    tr_b3.update_with_inputs(0.8, 0.0, 0.0, 1.0, 0.0, Some(162.0), false, 0.2);
    assert!(tr_b3.evaluate_pass().is_ok(), "B3 valid run failed: {:?}", tr_b3.evaluate_pass());
    assert_eq!(tr_b3.evaluate_exercise_grade(8.8, b3), Ok(SchoolMedal::Gold));
    assert_eq!(tr_b3.evaluate_exercise_grade(9.5, b3), Ok(SchoolMedal::Silver));
    assert!(
        tr_b3.evaluate_exercise_grade(12.0, b3).is_err(),
        "B3 at 12.0s (> 10.0s authored limit) must return grade 0 (Fail), not Gold"
    );

    // B3 prohibition gate (`gate[0]: type=6, flags=0x4` at 79.904 ± 36.4 m): braking early inside
    // the acceleration corridor must fail even if speed window + stop box + time all succeed!
    let mut tr_b3_early_brake = SchoolTriggerSession::for_lesson_with_dls(b3, dls_b3.as_ref());
    tr_b3_early_brake.update_with_inputs(80.0, 0.0, 0.0, 0.5, 0.0, Some(80.0), false, 0.2);
    tr_b3_early_brake.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.2);
    tr_b3_early_brake.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(160.39), false, 0.2);
    assert!(
        tr_b3_early_brake.evaluate_exercise_grade(8.5, b3).is_err(),
        "B3 braking inside type-6 prohibition gate (flags=0x4) must fail with grade 0"
    );

    // B3 & A5 at 82 km/h in authored 87/90 km/h minimum speed windows MUST fail (grade 0)
    // even after a perfect stop inside the box within 8.5s!
    let mut tr_b3_slow = SchoolTriggerSession::for_lesson_with_dls(b3, dls_b3.as_ref());
    tr_b3_slow.update_with_inputs(82.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.2);
    tr_b3_slow.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(160.39), false, 0.2);
    assert!(
        tr_b3_slow.evaluate_exercise_grade(8.5, b3).is_err(),
        "B3 at 82 km/h (< 87 km/h speed window) must fail with grade 0"
    );

    let a5 = school.lessons.iter().find(|l| l.code == "A5").unwrap();
    let dls_a5 = dls_for(86);
    let mut tr_a5_slow = SchoolTriggerSession::for_lesson_with_dls(a5, dls_a5.as_ref());
    tr_a5_slow.update_with_inputs(82.0, 0.0, 1.0, 0.0, 0.0, Some(123.5), false, 0.2);
    tr_a5_slow.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(164.68), false, 0.2);
    assert!(
        tr_a5_slow.evaluate_exercise_grade(8.5, a5).is_err(),
        "A5 at 82 km/h (< 90 km/h speed window) must fail with grade 0"
    );
    let mut tr_a5_overtime = SchoolTriggerSession::for_lesson_with_dls(a5, dls_a5.as_ref());
    tr_a5_overtime.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(123.5), false, 0.2);
    tr_a5_overtime.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(164.68), false, 0.2);
    assert!(
        tr_a5_overtime.evaluate_exercise_grade(12.0, a5).is_err(),
        "A5 at 12.0s (> 10.0s authored limit) must fail with grade 0"
    );
    assert_eq!(tr_a5_overtime.evaluate_exercise_grade(8.8, a5), Ok(SchoolMedal::Gold));

    // A6 (track-73_M): four type-3 gates strictly check handbrake (+0x8 / RPL byte 6 > 0.04),
    // NOT footbrake (`RBR!0x00498c2b`), with authored time thresholds [13.0, 15.0, 18.0] s.
    let a6 = school.lessons.iter().find(|l| l.code == "A6").unwrap();
    let dls_a6 = dls_for(73);
    if let Some(d) = &dls_a6 {
        let ex = d.school_exercise().expect("track-73_M exercise block");
        assert_eq!(ex.gates.iter().filter(|g| g.gate_type == 3).count(), 4);
        assert!(!ex.gates.iter().any(|g| g.gate_type == 4 || g.gate_type == 5));
    }
    let mut tr_a6_legacy = SchoolTriggerSession::for_lesson(a6);
    assert!(!tr_a6_legacy.requires_brake_stop);
    assert_eq!(tr_a6_legacy.braking_gates_m.len(), 4);
    tr_a6_legacy.update(90.0, 0.0, 0.0, false, 0.5);
    assert!(
        tr_a6_legacy.evaluate_pass().is_err(),
        "A6 must fail at flat-out 90 km/h with zero handbrake"
    );

    // Footbrake-only input (brake = 1.0, handbrake = 0.0) MUST NOT credit A6 type-3 gates!
    let mut tr_a6_footbrake_only = SchoolTriggerSession::for_lesson_with_dls(a6, dls_a6.as_ref());
    for gate_d in [38.0_f32, 78.4, 121.6, 148.8] {
        tr_a6_footbrake_only.update_with_inputs(80.0, 0.0, 0.0, 1.0, 0.0, Some(gate_d), false, 0.2);
    }
    assert!(
        tr_a6_footbrake_only.evaluate_pass().is_err()
            && tr_a6_footbrake_only.evaluate_exercise_grade(12.0, a6).is_err(),
        "A6 type-3 gates (RBR!0x00498c2b control +8) must NOT credit footbrake-only input"
    );

    // Handbrake > 0.04 at all 4 type-3 gates passes with authored time limits [13.0, 15.0, 18.0].
    let mut tr_a6 = SchoolTriggerSession::for_lesson_with_dls(a6, dls_a6.as_ref());
    for gate_d in [38.0_f32, 78.4, 121.6, 148.8] {
        tr_a6.update_with_inputs(80.0, 0.0, 0.0, 0.0, 0.6, Some(gate_d), false, 0.2);
    }
    assert_eq!(tr_a6.evaluate_exercise_grade(12.5, a6), Ok(SchoolMedal::Gold));
    assert_eq!(tr_a6.evaluate_exercise_grade(14.5, a6), Ok(SchoolMedal::Silver));
    assert!(tr_a6.evaluate_exercise_grade(16.0, a6).is_err());

    // A2 (Left-Foot Braking, track-77_M): NO type-4/5 stop gate, must NOT be falsely flagged!
    let a2 = school.lessons.iter().find(|l| l.code == "A2").unwrap();
    let dls_a2 = dls_for(77);
    let mut tr_a2 = SchoolTriggerSession::for_lesson_with_dls(a2, dls_a2.as_ref());
    assert!(
        !tr_a2.requires_brake_stop,
        "A2 (Left-Foot Braking) must not be flagged as requires_brake_stop"
    );
    tr_a2.update(95.0, 0.0, 0.0, false, 0.5);
    assert!(tr_a2.evaluate_pass().is_ok(), "A2 must pass without a full stop");
}

#[test]
fn g1_7_replay_zero_quat_50hz_cadence_finish_frame_and_rpl_0x20_vs_0x40_trailing_controls() {
    // 1. Encoded zero-quaternion ReplayFrame round-trips cleanly with finite pose (no NaN, no panic).
    let zero_frame = ReplayFrame {
        time_s: 0.0,
        car_origin_phys: [1.0, 2.0, 3.0],
        orientation_xyzw: [0.0, 0.0, 0.0, 0.0],
        speed_kmh: 50.0,
        engine_rpm: 3000.0,
        gear_idx: 2,
        surface_id: 0,
        flags: 0,
        throttle: 0.5,
        brake: 0.0,
        steer: 0.0,
        handbrake: 0.0,
        wheel_steer: [0.0; 4],
        wheel_spin: [0.0; 4],
        wheel_jounce: [0.0; 4],
    };
    let rec_bad = ReplayRecording {
        header: ReplayHeader {
            stage_spec: "test".to_string(),
            car_path: "test".to_string(),
            physics_pack: "test".to_string(),
            stage_time_s: 1.0,
            penalties_s: 0.0,
            sample_hz: 30.0,
        },
        frames: vec![zero_frame],
    };
    let decoded = ReplayRecording::parse(&rec_bad.encode()).expect("parse zero-quat rbrrpl");
    let pose = ReplayPose::from_frame(decoded.frames[0]);
    assert!(pose.body_render_mat.is_finite(), "body_render_mat must be finite for zero quat");
    assert!(pose.render_cog_pos.is_finite(), "render_cog_pos must be finite for zero quat");
    assert!(pose.render_forward.is_finite(), "render_forward must be finite for zero quat");

    // 2. ReplayRecorder at 50 Hz (dt = 0.02 s) preserves ~30 Hz cadence + captures exact finish frame.
    let mut recorder = ReplayRecorder::new("stage".into(), "car".into(), "pack".into());
    let mut v = vehicle_at(Vec3::ZERO, Vec3::new(0.0, -20.0, 0.0));
    let inputs = CarInputs {
        throttle: 0.9,
        ..CarInputs::default()
    };
    for step in 0..=100 {
        let t = step as f32 * 0.02;
        v.car_origin_phys = Vec3::new(0.0, -t * 20.0, 0.0);
        recorder.record_step(t, &v, &inputs, 0.02);
    }
    // Simulate finish crossing at t = 2.020 s right between cadence samples!
    v.car_origin_phys = Vec3::new(0.0, -40.4, 0.0);
    recorder.record_final_step(2.020, &v, &inputs);
    let finished_rec = recorder.finish(2.020, 0.0);
    // Over 2.00 s at 30 Hz we expect ~61 frames (+1 terminal finish = ~62), NOT 51 (25 Hz)!
    assert!(
        finished_rec.frames.len() >= 60 && finished_rec.frames.len() <= 64,
        "50 Hz recording must sustain 30 Hz cadence (~61-62 frames in 2.02s), got {}",
        finished_rec.frames.len()
    );
    let last_f = finished_rec.frames.last().unwrap();
    assert!(
        (last_f.time_s - 2.020).abs() < 1e-4,
        "final finish-crossing frame must reach 2.020 s, got {}",
        last_f.time_s
    );

    // 3. ReplayPlayer::advance guards negative/NaN speed_scale & dt.
    let mut player = ReplayPlayer::new(finished_rec, false);
    player.speed_scale = -2.0;
    let _ = player.advance(5.0);
    assert!(player.time_s >= 0.0 && player.time_s.is_finite());
    player.speed_scale = f32::NAN;
    let _ = player.advance(f32::NAN);
    assert!(player.time_s.is_finite());

    // 4. Deterministic `.rpl`: `0x20` (CFH) recovers to driveline spline (not spawn!),
    //    `0x40` (Respawn) resets to spawn, and trailing non-stride sample preserves real controls.
    let cfg_doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
    let car_cfg = CarPhysicsConfig::from_documents(
        "RplFlagTest".into(),
        StageSurface::Gravel,
        &cfg_doc,
        &cfg_doc,
        None,
        None,
    )
    .unwrap();
    let stage = flat_test_stage_with_surfaces(0, SurfaceDatabase::default());
    let tyre = TyreCompound::default_for(StageSurface::Gravel);
    let dl = straight_driveline(100, 5.0);
    let start_pos = Vec3::new(0.0, -10.0, 0.2);

    let run_with_flag = |flag_at_601: u8| {
        let mut rec = RplInputRecorder::new();
        for _ in 0..600 {
            rec.push_frame(
                RplControlFrame {
                    throttle: 1.0,
                    ..RplControlFrame::default()
                },
                [0.0; 3],
            );
        }
        // Tick 601 (non-multiple of 10-step 30Hz stride -> forces trailing flush sample!)
        rec.push_frame(
            RplControlFrame {
                throttle: 0.75,
                brake: 0.25,
                steer: -0.5,
                handbrake: 0.5,
                flags: flag_at_601,
                ..RplControlFrame::default()
            },
            [0.0; 3],
        );
        let rpl = RplReplayFile::parse(&rec.finish("FlagTest", 1, 0, 0, 0, 300, None).encode_v8())
            .unwrap();
        let mut opts = DeterministicReplayConfig::new("flat", "car", "pack");
        opts.driveline = Some(dl.clone());
        simulate_rpl_deterministically(&rpl, &stage, &car_cfg, tyre.clone(), start_pos, Vec3::NEG_Y, &opts)
    };

    let res_plain = run_with_flag(0);
    let res_cfh_moving = run_with_flag(RPL_FLAG_CALL_FOR_HELP);
    let res_respawn = run_with_flag(RPL_FLAG_RESPAWN);

    let last_plain = res_plain.recording.frames.last().unwrap();
    let last_cfh_moving = res_cfh_moving.recording.frames.last().unwrap();
    let last_respawn = res_respawn.recording.frames.last().unwrap();

    let plain_y = last_plain.car_origin_phys[1];
    let respawn_y = last_respawn.car_origin_phys[1];

    assert!(plain_y < -15.0, "car should drive well past spawn (-10m), got y={plain_y}");
    // 4a. Moving rejection (`RBR!0x004e7730`, speed > 1.5 m/s = 5.4 km/h): 0x20 MUST be rejected
    //     so moving car preserves its speed and pose (matching the no-flag control)!
    assert!(
        last_plain.speed_kmh > 15.0 && (last_cfh_moving.speed_kmh - last_plain.speed_kmh).abs() < 0.5,
        "RPL_FLAG_CALL_FOR_HELP (0x20) above 1.5 m/s must be rejected per RBR!0x004e7730: plain={:.2} km/h vs cfh={:.2} km/h",
        last_plain.speed_kmh,
        last_cfh_moving.speed_kmh
    );
    assert!(
        (last_cfh_moving.car_origin_phys[1] - plain_y).abs() < 0.1,
        "rejected moving CFH must not alter car position"
    );
    // 4b. Delayed stationary recovery (`<= 1.5 m/s`): steer off centerline, brake to stop, then
    //     assert `0x20` recovers onto driveline centerline (`|x| < 1.0`, near current y, NOT spawn!).
    let run_stationary_cfh = |with_cfh: bool| {
        let mut rec = RplInputRecorder::new();
        // Accelerate with steering to drift laterally off centerline (`x != 0`, `y < -15`).
        for _ in 0..450 {
            rec.push_frame(
                RplControlFrame {
                    throttle: 1.0,
                    steer: 0.35,
                    ..RplControlFrame::default()
                },
                [0.0; 3],
            );
        }
        // Brake firmly to a full standstill (`speed <= 1.5 m/s`).
        for _ in 0..750 {
            rec.push_frame(
                RplControlFrame {
                    brake: 1.0,
                    handbrake: 1.0,
                    ..RplControlFrame::default()
                },
                [0.0; 3],
            );
        }
        // Fire `0x20` once stationary!
        rec.push_frame(
            RplControlFrame {
                brake: 1.0,
                flags: if with_cfh { RPL_FLAG_CALL_FOR_HELP } else { 0 },
                ..RplControlFrame::default()
            },
            [0.0; 3],
        );
        let rpl = RplReplayFile::parse(&rec.finish("StationaryCfh", 1, 0, 0, 0, 300, None).encode_v8())
            .unwrap();
        let mut opts = DeterministicReplayConfig::new("flat", "car", "pack");
        opts.driveline = Some(dl.clone());
        simulate_rpl_deterministically(&rpl, &stage, &car_cfg, tyre.clone(), start_pos, Vec3::NEG_Y, &opts)
    };
    let stopped_no_cfh = run_stationary_cfh(false);
    let stopped_with_cfh = run_stationary_cfh(true);
    let stopped_pos = stopped_no_cfh.recording.frames.last().unwrap().car_origin_phys;
    let recovered_pos = stopped_with_cfh.recording.frames.last().unwrap().car_origin_phys;
    assert!(
        stopped_pos[0].abs() > 1.5 && stopped_pos[1] < -15.0,
        "car must stop off-centerline downstage before testing CFH, got {:?}",
        stopped_pos
    );
    assert!(
        recovered_pos[0].abs() < 0.5 && (recovered_pos[1] - stopped_pos[1]).abs() < 2.0,
        "stationary 0x20 CFH must recover onto nearest driveline centerline (x≈0, y≈{:.2}), got {:?}",
        stopped_pos[1],
        recovered_pos
    );
    assert!(
        (respawn_y - (-10.0)).abs() < 1.5,
        "RPL_FLAG_RESPAWN (0x40) must remain distinct and reset to spawn (~ -10), got {respawn_y:.2}"
    );

    // Trailing non-stride frame must preserve actual controls, not CarInputs::default() zeros!
    assert!(
        last_plain.throttle > 0.5 && last_plain.brake > 0.1 && last_plain.steer < -0.2 && last_plain.handbrake > 0.2,
        "trailing flush frame must preserve final controls, got thr={} brk={} str={} hb={}",
        last_plain.throttle,
        last_plain.brake,
        last_plain.steer,
        last_plain.handbrake
    );
}

#[test]
fn g1_8_tv_camera_same_zone_restart_snap_and_fixed_angle_plus_node_target_dls() {
    // 1. Same-zone restart snap (both explicit `reset()` AND >25 m jump guard).
    let dl = straight_driveline(40, 10.0);
    let mut tv = TracksideTvCameraController::from_dls_or_driveline(None, &dl);
    let mut fresh = TracksideTvCameraController::from_dls_or_driveline(None, &dl);

    // 1a. Sub-25m same-zone restart (14 m -> 0 m): discriminates `reset()` independently from the
    //     25 m discontinuity guard! Without `reset()`, 14 m lags smoothly; with `reset()`, it snaps.
    let f_14 = tv.evaluate(14.0, Vec3::new(0.0, -14.0, 0.0), Vec3::ZERO, 0.016);
    assert_eq!(f_14.zone_index, 0);
    let mut tv_no_reset = tv.clone();
    let f_no_reset = tv_no_reset.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    let f_fresh = fresh.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert!(
        (f_no_reset.target_render - f_fresh.target_render).length() > 8.0,
        "14 m shift without reset() should stay within smooth pan window (< 25 m)"
    );
    tv.reset();
    let f_reset_14 = tv.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert_eq!(f_reset_14.zone_index, 0);
    assert!(
        (f_reset_14.target_render - f_fresh.target_render).length() < 1e-4,
        "same-zone reset() on 14 m restart must snap exactly to fresh aim"
    );

    // 1b. Large (> 25 m) same-zone jump (140 m -> 0 m) snaps immediately even without `reset()`.
    let f_140 = tv.evaluate(140.0, Vec3::new(0.0, -140.0, 0.0), Vec3::new(0.0, -20.0, 0.0), 0.016);
    assert_eq!(f_140.zone_index, 0);
    let f_jump = tv.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert!(
        (f_jump.target_render - f_fresh.target_render).length() < 1e-4,
        "same-zone 140m->0m discontinuity must snap with zero residual lag"
    );

    let Some(root) = game_root() else {
        return;
    };

    // 2. Shipped Bergheim camera 39113 (`target_id == 0`, fixed-angle): moving car 20 m must NOT move aim!
    let bergheim_base = root.join("Maps/151-Bergheim/track-151_O");
    let b_dl = DrivelineTrack::load_for_stage(&bergheim_base);
    let b_dls = DlsFile::parse(&std::fs::read(bergheim_base.with_extension("dls")).unwrap()).unwrap();
    let b_zones = b_dls.tv_camera_zones();
    let z39113 = b_zones
        .iter()
        .find(|z| z.cam_id == 39113)
        .expect("Bergheim fixed-angle camera 39113");
    assert!(!z39113.track_player_car);
    assert!(z39113.target_pos_phys.is_none());

    let mut b_tv = TracksideTvCameraController::from_dls_or_driveline(Some(&b_dls), &b_dl);
    let mid_d = 0.5 * (z39113.enter_m + z39113.exit_m);
    let p_a = b_dl.sample_at_distance(mid_d).unwrap().0;
    let p_b = p_a + Vec3::new(20.0, 0.0, 0.0);
    let fa = b_tv.evaluate(mid_d, p_a, Vec3::ZERO, 0.016);
    let fb = b_tv.evaluate(mid_d, p_b, Vec3::ZERO, 0.016);
    assert_eq!(fa.active_cam_id, 39113);
    assert!(
        (fa.target_render - fb.target_render).length() < 1e-4,
        "fixed-angle camera 39113 aim must remain stationary when car moves 20 m, drifted by {}",
        (fa.target_render - fb.target_render).length()
    );

    // 3. Shipped `.dls` resolved node-target cuts (22 across catalog): verify static aim at node target!
    let catalog = GameCatalog::scan(&root);
    let mut node_target_checked = 0usize;
    for st in &catalog.stages {
        let dls_path = root.join(&st.spec).with_extension("dls");
        let Ok(bytes) = std::fs::read(&dls_path) else {
            continue;
        };
        let Ok(dls) = DlsFile::parse(&bytes) else {
            continue;
        };
        let zones = dls.tv_camera_zones();
        for z in &zones {
            if let Some(tpos) = z.target_pos_phys {
                let dl = DrivelineTrack::load_for_stage(&root.join(&st.spec));
                let mut ctrl = TracksideTvCameraController::from_dls_or_driveline(Some(&dls), &dl);
                let sample_d = if z.exit_m.is_finite() {
                    0.5 * (z.enter_m + z.exit_m)
                } else {
                    z.enter_m + 5.0
                };
                let f1 = ctrl.evaluate(sample_d, Vec3::ZERO, Vec3::ZERO, 0.016);
                let f2 = ctrl.evaluate(sample_d, Vec3::new(25.0, -25.0, 0.0), Vec3::ZERO, 0.016);
                if f1.active_cam_id == z.cam_id && f2.active_cam_id == z.cam_id {
                    let expected_target = phys_to_render(Vec3::from(tpos));
                    assert!(
                        (f1.target_render - expected_target).length() < 1e-3
                            && (f2.target_render - expected_target).length() < 1e-3,
                        "node-target cut cam {} must aim statically at resolved target node",
                        z.cam_id
                    );
                    node_target_checked += 1;
                }
            }
        }
    }
    assert!(
        node_target_checked >= 15,
        "expected >=15 verified shipped node-target .dls cuts, checked {node_target_checked}"
    );
}
