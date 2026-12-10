//! Phase 5 Section 4 (`rbr-gameplay`) audit invariant & regression suite covering tickets
//! `G1-1` through `G1-8` against real shipped RSF/vanilla assets and synthetic counterexamples.

use std::net::UdpSocket;
use std::path::{Path, PathBuf};

use glam::{EulerRot, Quat, Vec3};
use rbr_formats::catalog::GameCatalog;
use rbr_formats::dls::{DlsCalloutNote, DlsFile, DlsStageMarkers};
use rbr_formats::pacenote::PaceNoteCatalog;
use rbr_formats::replay::{
    GhoGhostFile, REPLAY_FLAG_RESET_ON_TRACK, REPLAY_FLAG_RESET_TO_START, RPL_FLAG_CALL_FOR_HELP,
    RPL_FLAG_DIRECT_GEAR, RPL_FLAG_RESPAWN, RPL_FLAG_SHIFT_DOWN, RPL_FLAG_SHIFT_UP, ReplayFrame,
    ReplayHeader, ReplayRecording, RplControlFrame, RplInputPacket, RplInputRecorder,
    RplReplayFile,
};
use rbr_formats::vfs::read_rbz_entry;
use rbr_formats::season::{
    AiDriverProfile, AiDriverRoster, SeasonData, SeasonRally, SeasonRallySetup, SeasonStageSlot,
    StageParTimes,
};
use rbr_gameplay::stage_loop::{
    CALL_FOR_HELP_MAX_SPEED_MPS, CALL_FOR_HELP_PENALTY_S, FALSE_START_PENALTY_S,
    OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S, OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S,
    OUTSIDE_ASSISTANCE_PENALTY_SAFE_S, OutsideAssistanceRule,
};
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

    // 4. Full 60 Hz (32 km/h, 0.15 m/step) traces with realistic +0.45 m CoG height offset on
    //    shipped `track-89_M` and `track-88_M`: must NEVER jump legs (e.g. 55.65->176.49 m,
    //    303.37->420.10 m) or false-finish at 261 m!
    let cog_height = Vec3::new(0.0, 0.0, 0.45);
    for stem in ["Maps/track-89_M", "Maps/track-88_M"] {
        let base = root.join(stem);
        let dl = DrivelineTrack::load_for_stage(&base);
        let dls = DlsFile::parse(&std::fs::read(base.with_extension("dls")).unwrap()).unwrap();
        let markers = dls.stage_markers().expect("stage markers");
        let (p0, _) = dl.sample_at_distance(markers.start_m).unwrap();
        let mut s = StageSession::load_for_stage(&root, &base, p0 + cog_height, true);
        let mut hint_proj = dl.project_near_distance(p0 + cog_height, markers.start_m, 80.0);
        let mut arc = markers.start_m;
        let mut finished_at_arc = None;
        while arc <= markers.finish_m + 5.0 {
            let (raw_pos, tan) = dl.sample_at_distance(arc).unwrap();
            let pos = raw_pos + cog_height;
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

    // 5. Shipped `Maps/track-10_O`: both long (`279 -> 87 m`) and short (`97.8 -> 87 m`,
    //    `10.841 m` jump!) `0x40` respawns must snap cleanly in `ReplayRecording::sample_at` and
    //    re-anchor back to Start (`86.967 m`) via `project_replay_frames_continuous`!
    let t10_base = root.join("Maps/track-10_O");
    let t10_dl = DrivelineTrack::load_for_stage(&t10_base);
    if !t10_dl.is_empty() {
        let init_d = t10_dl.samples().first().map_or(0.0, |s| s.distance_m);
        let mut trace = Vec::new();
        let mut d = 86.967_f32;
        while d <= 279.5 {
            trace.push(t10_dl.sample_at_distance(d).unwrap().0 + cog_height);
            d += 2.0;
        }
        let (respawn_pos, _) = t10_dl.sample_at_distance(86.967).unwrap();
        trace.push(respawn_pos + cog_height);
        let proj_after_respawn = t10_dl
            .project_trajectory_continuous(trace, init_d)
            .expect("track-10_O trajectory projection");
        assert!(
            (proj_after_respawn.distance_m - 86.967).abs() < 5.0,
            "track-10_O trajectory must re-anchor near 86.97 m after 0x40 respawn, got {:.3} m",
            proj_after_respawn.distance_m
        );

        // Short 10.841 m `0x40` respawn (`97.808 m -> 86.967 m`) carrying `REPLAY_FLAG_RESET_TO_START`:
        let (p_pre, _) = t10_dl.sample_at_distance(97.808).unwrap();
        let make_frame = |time_s: f32, pos: Vec3, flags: u8| ReplayFrame {
            time_s,
            car_origin_phys: (pos + cog_height).to_array(),
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 25.0,
            engine_rpm: 3000.0,
            gear_idx: 2,
            surface_id: 0,
            flags,
            throttle: 0.5,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        };
        let short_rec = ReplayRecording {
            header: ReplayHeader {
                stage_spec: "Maps/track-10_O".to_string(),
                car_path: "test".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 0.066,
                penalties_s: 0.0,
                sample_hz: 30.0,
                stage_condition: None,
                stage_wear: None,
            },
            frames: vec![
                make_frame(0.000, respawn_pos, 0),
                make_frame(0.033, p_pre, 0),
                make_frame(0.066, respawn_pos, REPLAY_FLAG_RESET_TO_START),
            ],
        };
        // Mid-interval sampling at 25% and 75% MUST snap to an exact endpoint (0 m error, never 2.71 m lerp!).
        for mid_t in [0.041_f32, 0.058] {
            let s = short_rec.sample_at(mid_t).unwrap();
            let sp = Vec3::from(s.car_origin_phys);
            let d_pre = sp.distance(p_pre + cog_height);
            let d_post = sp.distance(respawn_pos + cog_height);
            assert!(
                d_pre.min(d_post) < 1e-4,
                "short 10.841 m 0x40 respawn at t={mid_t} must snap to endpoint, got min dist {:.4} m",
                d_pre.min(d_post)
            );
        }
        let (short_proj, _) = t10_dl
            .project_replay_frames_continuous(&short_rec.frames, 0.066, init_d)
            .unwrap();
        assert!(
            (short_proj.distance_m - 86.967).abs() < 1.0,
            "short 0x40 respawn must re-anchor to 86.967 m, got {:.3} m",
            short_proj.distance_m
        );
    }

    // 6. Shipped Bergheim (`Maps/151-Bergheim/track-151_O`): Lap 2 CFH recovery at `1216.674 m`
    //    (> 25 m off-track jump back to centerline) must retain Lap 2 (`~1216.67 m`) instead of
    //    jumping to Lap 1 (`~569 m`) in BOTH flagged (`REPLAY_FLAG_RESET_ON_TRACK`) AND unflagged
    //    recordings!
    {
        let init_d = bergheim_dl.samples().first().map_or(0.0, |s| s.distance_m);
        let mut base_frames: Vec<ReplayFrame> = Vec::new();
        let mut t = 0.0_f32;
        let mut d = init_d;
        while d <= 1216.674 {
            let (p, _) = bergheim_dl.sample_at_distance(d).unwrap();
            base_frames.push(ReplayFrame {
                time_s: t,
                car_origin_phys: (p + cog_height).to_array(),
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 60.0,
                engine_rpm: 4000.0,
                gear_idx: 3,
                surface_id: 0,
                flags: 0,
                throttle: 0.7,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            });
            d += 5.0;
            t += 0.25;
        }
        // Drift 32 m off-track at 1216.674 m (5 m steps -> continuous), then CFH back to centerline!
        let (p_cfh, tan_cfh) = bergheim_dl.sample_at_distance(1216.674).unwrap();
        let left_cfh = Vec3::Z.cross(tan_cfh).normalize_or(Vec3::X);
        for step in 1..=7 {
            let off_p = p_cfh + left_cfh * (step as f32 * 4.5);
            base_frames.push(ReplayFrame {
                time_s: t,
                car_origin_phys: (off_p + cog_height).to_array(),
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 5.0,
                engine_rpm: 1500.0,
                gear_idx: 1,
                surface_id: 0,
                flags: 0,
                throttle: 0.0,
                brake: 1.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            });
            t += 0.25;
        }
        for flag in [REPLAY_FLAG_RESET_ON_TRACK, 0u8] {
            let mut frames = base_frames.clone();
            frames.push(ReplayFrame {
                time_s: t,
                car_origin_phys: (p_cfh + cog_height).to_array(),
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 0.0,
                engine_rpm: 1200.0,
                gear_idx: 2,
                surface_id: 0,
                flags: flag,
                throttle: 0.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            });
            let (proj, _) = bergheim_dl
                .project_replay_frames_continuous(&frames, t, init_d)
                .expect("Bergheim Lap 2 CFH projection");
            assert!(
                (proj.distance_m - 1216.674).abs() < 5.0,
                "Bergheim Lap 2 CFH (flag=0x{flag:02x}) must stay on Lap 2 (~1216.67 m), not jump to Lap 1 (~569 m), got {:.3} m",
                proj.distance_m
            );
        }
    }

    // 7. Shipped `Maps/track-88_M`: legacy UNFLAGGED CFH recovery at `257.322 m` (`30.1 m` jump
    //    whose destination lies only `12.1 m` from Start!) must retain `~257.32 m`, NOT snap to
    //    Start (`9.859 m`)!
    {
        let init_d = a8_dl.samples().first().map_or(0.0, |s| s.distance_m);
        let (p_spawn, _) = a8_dl.sample_at_distance(9.859).unwrap();
        let (p_257, tan_257) = a8_dl.sample_at_distance(257.322).unwrap();
        assert!(
            p_257.distance(p_spawn) < 15.0,
            "track-88_M 257.322 m crossing should lie within 15 m of spawn, got {:.3} m",
            p_257.distance(p_spawn)
        );
        let left_257 = Vec3::Z.cross(tan_257).normalize_or(Vec3::X);
        let mut frames = Vec::new();
        let mut t = 0.0_f32;
        let mut d = 9.859_f32;
        while d <= 257.322 {
            let (p, _) = a8_dl.sample_at_distance(d).unwrap();
            frames.push(ReplayFrame {
                time_s: t,
                car_origin_phys: (p + cog_height).to_array(),
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 45.0,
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
            });
            d += 4.0;
            t += 0.25;
        }
        // Drift 30.1 m off-track in small steps, then unflagged CFH jump back to 257.322 m!
        for step in 1..=7 {
            let off_p = p_257 + left_257 * (step as f32 * 4.3);
            frames.push(ReplayFrame {
                time_s: t,
                car_origin_phys: (off_p + cog_height).to_array(),
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 5.0,
                engine_rpm: 1500.0,
                gear_idx: 1,
                surface_id: 0,
                flags: 0,
                throttle: 0.0,
                brake: 1.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            });
            t += 0.25;
        }
        frames.push(ReplayFrame {
            time_s: t,
            car_origin_phys: (p_257 + cog_height).to_array(),
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 0.0,
            engine_rpm: 1200.0,
            gear_idx: 2,
            surface_id: 0,
            flags: 0, // Unflagged legacy replay!
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        });
        let (proj, _) = a8_dl
            .project_replay_frames_continuous(&frames, t, init_d)
            .expect("track-88_M legacy CFH projection");
        assert!(
            (proj.distance_m - 257.322).abs() < 2.0,
            "legacy unflagged track-88_M CFH near Start must stay at ~257.32 m, not jump to 9.86 m, got {:.3} m",
            proj.distance_m
        );
    }

    // 8. Shipped Bergheim (`Maps/151-Bergheim/track-151_O`): long-arc CFH recovery onto `693.593 m`
    //    from `prev = 767.442 m` (`73.85 m` delta, catches `±60 m` endpoint clipping at `707.442 m`)
    //    AND `prev = 752.0 m` (`58.4 m` delta, catches `±45 m` endpoint clipping at `707.0 m`),
    //    plus Lap 2 long-arc recovery `1290.0 m -> 1216.674 m`, in BOTH flagged (`0x80`) and
    //    legacy unflagged (`0x00`) modes!
    if !bergheim_dl.is_empty() {
        let init_d = bergheim_dl.samples().first().map_or(0.0, |s| s.distance_m);
        for &(pre_arc, rec_arc) in &[
            (767.442_f32, 693.593_f32),
            (752.0_f32, 693.593_f32),
            (1290.0_f32, 1216.674_f32),
        ] {
            let (p_pre, _) = bergheim_dl.sample_at_distance(pre_arc).unwrap();
            let (p_rec, _) = bergheim_dl.sample_at_distance(rec_arc).unwrap();
            assert!(
                p_pre.distance(p_rec) > 25.0,
                "Bergheim {pre_arc} -> {rec_arc} test requires >25 m 3D jump, got {:.3} m",
                p_pre.distance(p_rec)
            );
            let mut base_frames = Vec::new();
            let mut t = 0.0_f32;
            let mut d = init_d;
            while d < pre_arc {
                let (p, _) = bergheim_dl.sample_at_distance(d).unwrap();
                base_frames.push(ReplayFrame {
                    time_s: t,
                    car_origin_phys: (p + cog_height).to_array(),
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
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
                });
                d = (d + 5.0).min(pre_arc);
                t += 1.0 / 30.0;
            }
            base_frames.push(ReplayFrame {
                time_s: t,
                car_origin_phys: (p_pre + cog_height).to_array(),
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 5.0,
                engine_rpm: 1500.0,
                gear_idx: 1,
                surface_id: 0,
                flags: 0,
                throttle: 0.0,
                brake: 1.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            });
            let cfh_t = t + 1.0 / 30.0;
            for flag in [REPLAY_FLAG_RESET_ON_TRACK, 0u8] {
                let mut frames = base_frames.clone();
                frames.push(ReplayFrame {
                    time_s: cfh_t,
                    car_origin_phys: (p_rec + cog_height).to_array(),
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                    speed_kmh: 0.0,
                    engine_rpm: 1200.0,
                    gear_idx: 1,
                    surface_id: 0,
                    flags: flag,
                    throttle: 0.0,
                    brake: 0.0,
                    steer: 0.0,
                    handbrake: 0.0,
                    wheel_steer: [0.0; 4],
                    wheel_spin: [0.0; 4],
                    wheel_jounce: [0.0; 4],
                });
                let (proj, _) = bergheim_dl
                    .project_replay_frames_continuous(&frames, cfh_t, init_d)
                    .expect("Bergheim long-arc CFH projection");
                assert!(
                    (proj.distance_m - rec_arc).abs() < 1.0,
                    "Bergheim CFH {pre_arc:.1} -> {rec_arc:.3} (flag=0x{flag:02x}) must land on true centerline (not clipped window endpoint), got {:.3} m",
                    proj.distance_m
                );
                // Stepping chronologically via `step_replay_frame_projection` must match
                // `project_replay_frames_continuous` bit-for-bit and signal `reanchored == true`.
                let start_pos = Vec3::from(frames[0].car_origin_phys);
                let mut step_proj = bergheim_dl.project_first_pass(start_pos, init_d);
                let mut prev_pos = start_pos;
                let mut saw_reanchor = false;
                for f in &frames[1..] {
                    let (np, re) = bergheim_dl.step_replay_frame_projection(
                        f, step_proj, prev_pos, start_pos, init_d,
                    );
                    step_proj = np;
                    saw_reanchor |= re;
                    prev_pos = Vec3::from(f.car_origin_phys);
                }
                assert!(
                    saw_reanchor && (step_proj.distance_m - proj.distance_m).abs() < 1e-4,
                    "step_replay_frame_projection must match project_replay_frames_continuous and flag reanchor"
                );
                // `advance_replay_cursor` live incremental playback across 10/30/60 Hz must match
                // direct seek bit-for-bit at every timestamp (and never mutate recorded history).
                for &dt in &[0.10_f32, 1.0 / 30.0, 1.0 / 60.0] {
                    let mut live_cur = rbr_gameplay::ReplayDrivelineCursor::default();
                    let mut seek_cur = rbr_gameplay::ReplayDrivelineCursor::default();
                    let mut cur_t = (cfh_t - 0.15).max(0.0);
                    let mut first = true;
                    while cur_t <= cfh_t + 0.01 {
                        let f_idx = frames
                            .partition_point(|f| f.time_s <= cur_t)
                            .saturating_sub(1);
                        let pos = Vec3::from(frames[f_idx].car_origin_phys);
                        let fl = frames[f_idx].flags;
                        let (lp, _) = bergheim_dl.advance_replay_cursor(
                            &frames,
                            cur_t,
                            pos,
                            fl,
                            &mut live_cur,
                            first,
                        );
                        let (sp, _) = bergheim_dl.advance_replay_cursor(
                            &frames,
                            cur_t,
                            pos,
                            fl,
                            &mut seek_cur,
                            true,
                        );
                        assert!(
                            (lp.distance_m - sp.distance_m).abs() < 1e-5,
                            "advance_replay_cursor live ({:.5}) vs seek ({:.5}) must be identical at dt={dt} t={cur_t:.4}",
                            lp.distance_m,
                            sp.distance_m
                        );
                        first = false;
                        cur_t += dt;
                    }
                }
            }
        }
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

        let c1 = sched.update(536.0, 40.0, 0.016);
        let c2 = sched.update(555.0, 12.0, 0.016);
        let c3 = sched.update(554.8, -0.2, 0.016); // minor suspension rock back
        let c4 = sched.update(590.0, 12.0, 0.016);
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
        let a = sched.update(202.0, 40.0, 0.016);
        let b = sched.update(230.0, 10.0, 0.016);
        let c = sched.update(265.0, 10.0, 0.016);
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

    // 6. Fast reverse (> 1.0 m/s): ignored while rem >= 4.0 s (`7.0 s` retail countdown),
    //    triggers false start once `0 < rem < 4.0` (`RBR!0x00579590`).
    sess.reset();
    let fast_rev = vehicle_at(start_pos, Vec3::new(0.0, 2.0, 0.0));
    let early_rev_evs = sess.update(&fast_rev, &CarInputs::default(), 0.1);
    assert!(
        !sess.false_start && !early_rev_evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
        "speed > 1.0 m/s at rem=6.9 s (>= 4.0 s) must not trigger motion false start"
    );
    sess.phase = StagePhase::Countdown { remaining_s: 3.5 };
    let fast_rev_evs = sess.update(&fast_rev, &CarInputs::default(), 0.1);
    assert!(
        sess.false_start && fast_rev_evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
        "speed > 1.0 m/s during countdown (< 4.0 s) must match retail RBR!0x00579590"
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
        fidelity_mode: rbr_gameplay::FidelityMode::AuthenticNgp75,
        experimental_als_enthalpy: false,
        practice_tainted: false,
        retired_reason: None,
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
        ..AiDriverRoster::default()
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

    // Stage 1 opens 20 min Service Park (`RBR!0x005d3b9b`); calling record_player_stage_finish
    // again before commit must be ignored!
    camp.record_player_stage_finish(100.0, 0.0, VehicleDamageState::default(), None);
    assert!(camp.active_service_park.is_some());
    let time_before_dup = camp.standings.iter().find(|s| s.is_player).unwrap().total_time_s;
    camp.record_player_stage_finish(100.0, 0.0, VehicleDamageState::default(), None);
    let time_after_dup = camp.standings.iter().find(|s| s.is_player).unwrap().total_time_s;
    assert!(
        (time_before_dup - time_after_dup).abs() < 1e-4,
        "re-entering finish while Service Park is open must not double-add stage time"
    );

    let _ = camp.commit_service_park();
    assert_eq!(camp.current_stage_idx, 1);

    // Stage 2 has no Service Park -> advances directly to Stage 3 (idx 2).
    camp.record_player_stage_finish(105.0, 0.0, VehicleDamageState::default(), None);
    assert!(camp.active_service_park.is_none());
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

    // 1b. Retail `RBR!0x005657f0` 17-lesson stage ID table must match bit-for-bit!
    let expected_stage_ids = [
        ("B1", 81u32),
        ("B2", 87),
        ("B3", 83),
        ("B4", 82),
        ("B5", 80),
        ("B6", 79),
        ("A1", 78),
        ("A2", 77),
        ("A3", 76),
        ("A4", 84),
        ("A5", 85),
        ("A6", 86),
        ("A8", 73),
        ("A9", 88),
        ("A10", 89),
        ("A11", 75),
        ("A12", 74),
    ];
    for (idx, (code, tid)) in expected_stage_ids.iter().enumerate() {
        assert_eq!(school.lessons[idx].code, *code);
        assert_eq!(
            school.lessons[idx].stage_id, *tid,
            "retail RBR!0x005657f0 maps {code} (idx {idx}) to track-{tid}_M"
        );
    }

    // 2. Lesson-specific gates from shipped `.dls` files (and standalone defaults).
    let dls_for = |tid: u32| -> Option<DlsFile> {
        let root = game_root()?;
        let bytes = std::fs::read(root.join(format!("Maps/track-{tid}_M.dls"))).ok()?;
        DlsFile::parse(&bytes).ok()
    };

    // 2a. B1 (`track-81_M`, idx 0) and A5 (`track-85_M`, idx 10) untimed yard parking stops:
    //     retail `RBR!0x00499033..0x004990c9` + `0x00497b10` requires L-infinity offset strictly
    //     `< 2.0 m` (`(1.9, 1.9, 0.0)` accepted; `(2.0, 0.0, 0.0)` and `(4.0, 0.0, 0.0)` rejected!).
    for (code, tid, gate_dist) in [("B1", 81u32, 24.995_f32), ("A5", 85u32, 27.538_f32)] {
        let lesson = school.lessons.iter().find(|l| l.code == code).unwrap();
        let dls = dls_for(tid);
        let mut tr = SchoolTriggerSession::for_lesson_with_dls(lesson, dls.as_ref());
        assert!(tr.requires_brake_stop);
        assert!(tr.requires_yard_stop_linf_2m);
        for bad_off in [
            [4.0_f32, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 2.0, 0.0],
            [0.0, 0.0, 2.0],
            [1.9, -2.0, 0.0],
        ] {
            tr.update_with_pose_inputs(
                0.8,
                0.0,
                0.0,
                1.0,
                0.0,
                Some(gate_dist),
                Some(bad_off),
                false,
                0.2,
            );
            assert!(
                !tr.triggered_finish_event() && tr.evaluate_pass().is_err(),
                "{code} yard stop must reject L-inf >= 2.0 m offset {bad_off:?}"
            );
        }
        // Omitting spline offset (`None`) must also be rejected on B1/A5.
        tr.update_with_inputs(0.8, 0.0, 0.0, 1.0, 0.0, Some(gate_dist), false, 0.2);
        assert!(
            !tr.triggered_finish_event() && tr.evaluate_pass().is_err(),
            "{code} yard stop must reject missing spline offset"
        );
        // `(1.9, 1.9, 0.0)` has L-inf = 1.9 < 2.0 m -> ACCEPTED & untimed Gold!
        tr.update_with_pose_inputs(
            0.8,
            0.0,
            0.0,
            1.0,
            0.0,
            Some(gate_dist),
            Some([1.9, 1.9, 0.0]),
            false,
            0.2,
        );
        assert!(
            tr.triggered_finish_event(),
            "{code} yard stop at (1.9, 1.9, 0.0) must emit finish event"
        );
        assert_eq!(tr.evaluate_exercise_grade(18.0, lesson), Ok(SchoolMedal::Gold));
    }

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
    assert!(!tr_b3.requires_yard_stop_linf_2m);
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

    // B3 (`track-83_M`) & A6 (`track-86_M`, Tarmac Braking) at 82 km/h in authored 87/90 km/h
    // minimum speed windows MUST fail (grade 0) even after a perfect stop inside the box within 8.5s!
    let mut tr_b3_slow = SchoolTriggerSession::for_lesson_with_dls(b3, dls_b3.as_ref());
    tr_b3_slow.update_with_inputs(82.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.2);
    tr_b3_slow.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(160.39), false, 0.2);
    assert!(
        tr_b3_slow.evaluate_exercise_grade(8.5, b3).is_err(),
        "B3 at 82 km/h (< 87 km/h speed window) must fail with grade 0"
    );

    let a6 = school.lessons.iter().find(|l| l.code == "A6").unwrap();
    let dls_a6 = dls_for(86);
    let mut tr_a6_slow = SchoolTriggerSession::for_lesson_with_dls(a6, dls_a6.as_ref());
    tr_a6_slow.update_with_inputs(82.0, 0.0, 1.0, 0.0, 0.0, Some(123.5), false, 0.2);
    tr_a6_slow.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(164.68), false, 0.2);
    assert!(
        tr_a6_slow.evaluate_exercise_grade(8.5, a6).is_err(),
        "A6 (Tarmac Braking) at 82 km/h (< 90 km/h speed window) must fail with grade 0"
    );
    let mut tr_a6_overtime = SchoolTriggerSession::for_lesson_with_dls(a6, dls_a6.as_ref());
    tr_a6_overtime.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(123.5), false, 0.2);
    tr_a6_overtime.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(164.68), false, 0.2);
    assert!(
        tr_a6_overtime.evaluate_exercise_grade(12.0, a6).is_err(),
        "A6 at 12.0s (> 10.0s authored limit) must fail with grade 0"
    );
    assert_eq!(tr_a6_overtime.evaluate_exercise_grade(8.8, a6), Ok(SchoolMedal::Gold));

    // A8 (Tarmac Handbrake Turn, `track-73_M`): four type-3 gates strictly check handbrake
    // (+0x8 / RPL byte 6 > 0.04), NOT footbrake (`RBR!0x00498c2b`), with times [13.0, 15.0, 18.0] s.
    let a8 = school.lessons.iter().find(|l| l.code == "A8").unwrap();
    let dls_a8 = dls_for(73);
    if let Some(d) = &dls_a8 {
        let ex = d.school_exercise().expect("track-73_M exercise block");
        assert_eq!(ex.gates.iter().filter(|g| g.gate_type == 3).count(), 4);
        assert!(!ex.gates.iter().any(|g| g.gate_type == 4 || g.gate_type == 5));
    }
    let mut tr_a8_legacy = SchoolTriggerSession::for_lesson(a8);
    assert!(!tr_a8_legacy.requires_brake_stop);
    assert_eq!(tr_a8_legacy.braking_gates_m.len(), 4);
    tr_a8_legacy.update(90.0, 0.0, 0.0, false, 0.5);
    assert!(
        tr_a8_legacy.evaluate_pass().is_err(),
        "A8 must fail at flat-out 90 km/h with zero handbrake"
    );

    // Footbrake-only input (brake = 1.0, handbrake = 0.0) MUST NOT credit A8 type-3 gates!
    let mut tr_a8_footbrake_only = SchoolTriggerSession::for_lesson_with_dls(a8, dls_a8.as_ref());
    for gate_d in [38.0_f32, 78.4, 121.6, 148.8] {
        tr_a8_footbrake_only.update_with_inputs(80.0, 0.0, 0.0, 1.0, 0.0, Some(gate_d), false, 0.2);
    }
    assert!(
        tr_a8_footbrake_only.evaluate_pass().is_err()
            && tr_a8_footbrake_only.evaluate_exercise_grade(12.0, a8).is_err(),
        "A8 type-3 gates (RBR!0x00498c2b control +8) must NOT credit footbrake-only input"
    );

    // Handbrake > 0.04 at all 4 type-3 gates passes with authored time limits [13.0, 15.0, 18.0].
    let mut tr_a8 = SchoolTriggerSession::for_lesson_with_dls(a8, dls_a8.as_ref());
    for gate_d in [38.0_f32, 78.4, 121.6, 148.8] {
        tr_a8.update_with_inputs(80.0, 0.0, 0.0, 0.0, 0.6, Some(gate_d), false, 0.2);
    }
    assert_eq!(tr_a8.evaluate_exercise_grade(12.5, a8), Ok(SchoolMedal::Gold));
    assert_eq!(tr_a8.evaluate_exercise_grade(14.5, a8), Ok(SchoolMedal::Silver));
    assert!(tr_a8.evaluate_exercise_grade(16.0, a8).is_err());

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

    // A9 (`track-88_M`) & A10 (`track-89_M`): time-only `.dls` exercises (`gates=[]`, `zones=[]`,
    // `times=[35, 40, 50]`): a clean 30.0 s run at 62.3 km/h peak (< 75 km/h!) MUST earn Gold per
    // retail `RBR!0x004982e0`, NEVER fail with synthetic `BELOW TARGET SPEED`!
    for (code, tid) in [("A9", 88u32), ("A10", 89u32)] {
        let lesson = school.lessons.iter().find(|l| l.code == code).unwrap();
        let dls = dls_for(tid);
        let mut tr = SchoolTriggerSession::for_lesson_with_dls(lesson, dls.as_ref());
        tr.update_with_inputs(62.3, 0.0, 0.6, 0.0, 0.0, Some(250.0), false, 0.5);
        assert_eq!(
            tr.evaluate_exercise_grade(30.0, lesson),
            Ok(SchoolMedal::Gold),
            "{code} clean 30.0 s run at 62.3 km/h peak must award Gold per RBR!0x004982e0"
        );
        assert_eq!(
            tr.evaluate_exercise_grade(37.5, lesson),
            Ok(SchoolMedal::Silver),
            "{code} 37.5 s run (35 < t <= 40) must award Silver"
        );
        assert!(
            tr.evaluate_exercise_grade(42.0, lesson).is_err(),
            "{code} 42.0 s run (> 40 s limit) must fail"
        );
    }

    // 3. Retail type-4 stop-gate immediate finish (`RBR!0x00498e10` -> `0x00499110`):
    //    feed shipped instructor `.gho` trajectories for B3 (`rse2.gho` on `track-83_M`) and
    //    A6 (`rse11.gho` on `track-86_M`, Tarmac Braking) through `StageSession` +
    //    `SchoolTriggerSession`: both must trigger `triggered_finish_event()` + `finish_now()`
    //    right at the authored stop box (~161–169 m, well before `markers.finish_m`) and grade Gold!
    if let Some(root) = game_root() {
        let ghosts_rbz = root.join("ghosts.rbz");
        for (code, tid, ghost_entry) in [
            ("B3", 83u32, "Ghosts/rse2.gho"),
            ("A6", 86u32, "Ghosts/rse11.gho"),
        ] {
            let lesson = school.lessons.iter().find(|l| l.code == code).unwrap();
            let base = root.join(format!("Maps/track-{tid}_M"));
            let dls = DlsFile::parse(&std::fs::read(base.with_extension("dls")).unwrap()).unwrap();
            let gho_bytes = read_rbz_entry(&ghosts_rbz, ghost_entry).expect("instructor ghost");
            let gho = GhoGhostFile::parse(&gho_bytes).expect("parse instructor ghost");
            let rec = gho.to_replay_recording(&format!("Maps/track-{tid}_M"), "Impreza");
            assert!(rec.frames.len() > 20);
            let p0 = Vec3::from(rec.frames[0].car_origin_phys);
            let mut sess = StageSession::load_for_stage(&root, &base, p0, true);
            let mut tracker = SchoolTriggerSession::for_lesson_with_dls(lesson, Some(&dls));
            let mut finished_dist = None;
            let mut prev_t = rec.frames[0].time_s;
            let mut prev_p = p0;
            for f in &rec.frames[1..] {
                let dt = (f.time_s - prev_t).max(1e-4);
                let pos = Vec3::from(f.car_origin_phys);
                let vel = (pos - prev_p) / dt;
                let v = vehicle_at(pos, vel);
                let _ = sess.update(&v, &CarInputs::default(), dt);
                if matches!(sess.phase, StagePhase::Running) {
                    tracker.update_with_inputs(
                        v.speed_kmh,
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                        Some(sess.projection.distance_m),
                        sess.is_off_track(),
                        dt,
                    );
                    if tracker.triggered_finish_event() {
                        let ev = sess.finish_now();
                        assert!(matches!(ev, Some(StageEvent::StageFinished { .. })));
                        finished_dist = Some(sess.projection.distance_m);
                        break;
                    }
                }
                prev_t = f.time_s;
                prev_p = pos;
            }
            let fin_d = finished_dist.unwrap_or_else(|| {
                panic!("{code} instructor ghost must finish immediately at stop box, stayed {:?}", sess.phase)
            });
            assert!(
                fin_d < sess.markers.finish_m - 5.0,
                "{code} stop-gate finish ({fin_d:.2} m) must precede generic finish marker ({:.2} m)",
                sess.markers.finish_m
            );
            let StagePhase::Finished(res) = &sess.phase else {
                panic!("{code} must be Finished after stop-gate trigger");
            };
            assert_eq!(
                tracker.evaluate_exercise_grade(res.total_time_s, lesson),
                Ok(SchoolMedal::Gold),
                "{code} instructor ghost must earn Gold at stop-gate time {:.3}s",
                res.total_time_s
            );
        }
    }

    // 4. `save_progress` / `load_progress` must preserve the saved judged medal (e.g. B3 9.5 s
    //    Silver must reload as Silver, NOT be promoted to Gold by the legacy 24 s fallback),
    //    while legacy INI files without a `medal` key retain the time-only fallback!
    let tmp_ini = std::env::temp_dir().join(format!("rbr_s4_school_reload_{}.ini", std::process::id()));
    let _ = std::fs::remove_file(&tmp_ini);
    {
        let mut saver = RallySchoolCurriculum::build(None);
        let b3_mut = saver.lessons.iter_mut().find(|l| l.code == "B3").unwrap();
        assert_eq!(b3_mut.record_graded_attempt(9.5, SchoolMedal::Silver), SchoolMedal::Silver);
        let a5_mut = saver.lessons.iter_mut().find(|l| l.code == "A5").unwrap();
        a5_mut.best_time_s = Some(12.0);
        a5_mut.medal = SchoolMedal::None;
        saver.save_progress(&tmp_ini).expect("save school.ini");
    }
    let mut reloaded = RallySchoolCurriculum::build(None);
    reloaded.load_progress(&tmp_ini);
    let b3_reloaded = reloaded.lessons.iter().find(|l| l.code == "B3").unwrap();
    assert_eq!(
        b3_reloaded.medal,
        SchoolMedal::Silver,
        "reloaded B3 9.5 s Silver must remain Silver, not be upgraded to Gold!"
    );
    assert!((b3_reloaded.best_time_s.unwrap() - 9.5).abs() < 1e-3);
    let a5_reloaded = reloaded.lessons.iter().find(|l| l.code == "A5").unwrap();
    assert_eq!(
        a5_reloaded.medal,
        SchoolMedal::None,
        "reloaded A5 medal=\"-\" must remain None, not be upgraded to Gold!"
    );
    // Legacy INI without `medal` field retains time-only fallback (B3 retail gold = 9.0 s).
    std::fs::write(&tmp_ini, "[B3]\nbest_time_s = 8.500\n").unwrap();
    let mut legacy_reload = RallySchoolCurriculum::build(None);
    legacy_reload.load_progress(&tmp_ini);
    assert_eq!(
        legacy_reload.lessons.iter().find(|l| l.code == "B3").unwrap().medal,
        SchoolMedal::Gold,
        "legacy INI without medal field must keep time-only fallback"
    );
    let _ = std::fs::remove_file(&tmp_ini);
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
            stage_condition: None,
            stage_wear: None,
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

    // 4c. RLE packet-boundary invariance + delayed `rep > 0` CFH retry across the 1.5 m/s gate:
    //     Find the exact 100 Hz braking tick where speed straddles 1.5 m/s (above 1.5 m/s on
    //     tick 0, dropping <= 1.5 m/s on tick 1..3), then encode the exact same 4 `0x20` ticks
    //     as `[4]`, `[2, 2]`, and `[1, 1, 1, 1]` and verify bit-for-bit identical simulation
    //     output (final fingerprint, trajectory hash, and recovery pose) AND that delayed
    //     recovery actually fires on `rep > 0` (differing from a plain no-`0x20` run)!
    {
        let accel_ctrl = RplControlFrame {
            throttle: 1.0,
            steer: 0.35,
            ..RplControlFrame::default()
        };
        let brake_ctrl = RplControlFrame {
            brake: 1.0,
            handbrake: 1.0,
            ..RplControlFrame::default()
        };
        let cfh_brake_ctrl = RplControlFrame {
            brake: 1.0,
            handbrake: 1.0,
            flags: RPL_FLAG_CALL_FOR_HELP,
            ..RplControlFrame::default()
        };
        let make_rpl = |pkts: Vec<RplInputPacket>| {
            let mut rpl = RplInputRecorder::new().finish("CfhSplit", 1, 0, 0, 0, 100, None);
            rpl.total_frames = pkts.iter().map(|p| u32::from(p.repeat_count)).sum();
            rpl.packets = pkts;
            RplReplayFile::parse(&rpl.encode_v8()).unwrap()
        };
        // Locate braking step count (at 100 Hz) where speed crosses 1.5 m/s (5.4 km/h) so
        // the 4-tick `0x20` window starts > 1.5 m/s on tick 0 (`rep == 0`) and drops <= 1.5 m/s
        // on tick 1..3.
        let probe_rpl = make_rpl(vec![
            RplInputPacket {
                repeat_count: 150,
                state_crc8: 0,
                inputs: accel_ctrl.quantize(),
            },
            RplInputPacket {
                repeat_count: 250,
                state_crc8: 0,
                inputs: brake_ctrl.quantize(),
            },
        ]);
        let mut probe_opts = DeterministicReplayConfig::new("flat", "car", "pack");
        probe_opts.driveline = Some(dl.clone());
        probe_opts.sample_hz = 100.0;
        let probe_res = simulate_rpl_deterministically(
            &probe_rpl,
            &stage,
            &car_cfg,
            tyre.clone(),
            start_pos,
            Vec3::NEG_Y,
            &probe_opts,
        );
        let cross_idx = probe_res
            .recording
            .frames
            .windows(2)
            .position(|w| w[0].speed_kmh > 5.45 && w[1].speed_kmh <= 5.40)
            .expect("braking trace must cross 1.5 m/s (5.4 km/h)");
        // Start the 4-tick `0x20` window on the tick BEFORE crossing so tick 0 (`rep == 0`) is
        // strictly > 1.5 m/s and tick 1..3 drop <= 1.5 m/s.
        let brake_before_cfh = (cross_idx as u16).saturating_sub(151).max(1);
        let run_rle_split = |cfh_splits: &[u16], use_cfh: bool| {
            let mut pkts = vec![
                RplInputPacket {
                    repeat_count: 150,
                    state_crc8: 0,
                    inputs: accel_ctrl.quantize(),
                },
                RplInputPacket {
                    repeat_count: brake_before_cfh,
                    state_crc8: 0,
                    inputs: brake_ctrl.quantize(),
                },
            ];
            let c = if use_cfh { cfh_brake_ctrl } else { brake_ctrl };
            for &rep in cfh_splits {
                pkts.push(RplInputPacket {
                    repeat_count: rep,
                    state_crc8: 0,
                    inputs: c.quantize(),
                });
            }
            pkts.push(RplInputPacket {
                repeat_count: 10,
                state_crc8: 0,
                inputs: brake_ctrl.quantize(),
            });
            let rpl = make_rpl(pkts);
            let mut opts = DeterministicReplayConfig::new("flat", "car", "pack");
            opts.driveline = Some(dl.clone());
            simulate_rpl_deterministically(&rpl, &stage, &car_cfg, tyre.clone(), start_pos, Vec3::NEG_Y, &opts)
        };
        let plain = run_rle_split(&[4], false);
        let run_4 = run_rle_split(&[4], true);
        let run_2_2 = run_rle_split(&[2, 2], true);
        let run_1_1_1_1 = run_rle_split(&[1, 1, 1, 1], true);

        let plain_x = plain.recording.frames.last().unwrap().car_origin_phys[0];
        let rec_x = run_4.recording.frames.last().unwrap().car_origin_phys[0];
        assert!(
            plain_x.abs() > 1.0 && rec_x.abs() < 0.5,
            "delayed 0x20 retry on rep > 0 across 1.5 m/s must recover off-centerline car: plain_x={plain_x:.3}, rec_x={rec_x:.3}"
        );
        assert_eq!(
            run_4.summary.final_fingerprint, run_2_2.summary.final_fingerprint,
            "RLE split [4] vs [2, 2] on 0x20 straddling 1.5 m/s must yield identical final_fingerprint"
        );
        assert_eq!(
            run_4.summary.trajectory_hash_u64, run_2_2.summary.trajectory_hash_u64,
            "RLE split [4] vs [2, 2] on 0x20 straddling 1.5 m/s must yield identical trajectory_hash_u64"
        );
        assert_eq!(
            run_4.summary.final_fingerprint, run_1_1_1_1.summary.final_fingerprint,
            "RLE split [4] vs [1, 1, 1, 1] on 0x20 straddling 1.5 m/s must yield identical final_fingerprint"
        );
        assert_eq!(
            run_4.summary.trajectory_hash_u64, run_1_1_1_1.summary.trajectory_hash_u64,
            "RLE split [4] vs [1, 1, 1, 1] on 0x20 straddling 1.5 m/s must yield identical trajectory_hash_u64"
        );
        assert!(
            run_4.recording.frames.iter().any(ReplayFrame::is_reset_on_track),
            "simulated 0x20 CFH recovery must tag emitted ReplayFrame with REPLAY_FLAG_RESET_ON_TRACK"
        );

        // 4d. Held `RPL_FLAG_RESPAWN` (`0x40`) RLE packet-boundary invariance (`[4]` vs `[2, 2]` vs
        //     `[1, 1, 1, 1]`): with throttle active during the 4-tick held `0x40` run, a packet-
        //     scoped latch would reset a second time at packet 2 and diverge in final pose/hash!
        let respawn_ctrl = RplControlFrame {
            throttle: 1.0,
            flags: RPL_FLAG_RESPAWN,
            ..RplControlFrame::default()
        };
        let run_respawn_split = |splits: &[u16]| {
            let mut pkts = vec![RplInputPacket {
                repeat_count: 60,
                state_crc8: 0,
                inputs: accel_ctrl.quantize(),
            }];
            for &rep in splits {
                pkts.push(RplInputPacket {
                    repeat_count: rep,
                    state_crc8: 0,
                    inputs: respawn_ctrl.quantize(),
                });
            }
            pkts.push(RplInputPacket {
                repeat_count: 20,
                state_crc8: 0,
                inputs: accel_ctrl.quantize(),
            });
            let rpl = make_rpl(pkts);
            let mut opts = DeterministicReplayConfig::new("flat", "car", "pack");
            opts.driveline = Some(dl.clone());
            simulate_rpl_deterministically(&rpl, &stage, &car_cfg, tyre.clone(), start_pos, Vec3::NEG_Y, &opts)
        };
        let resp_4 = run_respawn_split(&[4]);
        let resp_2_2 = run_respawn_split(&[2, 2]);
        let resp_1s = run_respawn_split(&[1, 1, 1, 1]);
        assert_eq!(
            resp_4.summary.final_fingerprint, resp_2_2.summary.final_fingerprint,
            "held 0x40 respawn split [4] vs [2, 2] must yield identical final_fingerprint"
        );
        assert_eq!(
            resp_4.summary.trajectory_hash_u64, resp_2_2.summary.trajectory_hash_u64,
            "held 0x40 respawn split [4] vs [2, 2] must yield identical trajectory_hash_u64"
        );
        assert_eq!(
            resp_4.summary.final_fingerprint, resp_1s.summary.final_fingerprint,
            "held 0x40 respawn split [4] vs [1, 1, 1, 1] must yield identical final_fingerprint"
        );
        assert!(
            resp_4.recording.frames.iter().any(ReplayFrame::is_reset_to_start),
            "simulated 0x40 respawn must tag emitted ReplayFrame with REPLAY_FLAG_RESET_TO_START"
        );
    }

    // Trailing non-stride frame must preserve actual controls, not CarInputs::default() zeros!
    // Retail `.rpl` `steer = -0.50` (left) maps to `CarInputs::steer = +0.50` (left, `S6-CTR-1`).
    assert!(
        last_plain.throttle > 0.5 && last_plain.brake > 0.1 && last_plain.steer > 0.2 && last_plain.handbrake > 0.2,
        "trailing flush frame must preserve final controls, got thr={} brk={} str={} hb={}",
        last_plain.throttle,
        last_plain.brake,
        last_plain.steer,
        last_plain.handbrake
    );
}

#[test]
fn g1_8_tv_camera_same_zone_restart_snap_and_fixed_angle_plus_node_target_dls() {
    // 1. Retail `RBR!0x00489f70` tracks the car directly without fabricated pan lag, and `reset()`
    //    restores fresh handheld-shake / knockback state cleanly across same-zone restarts.
    let dl = straight_driveline(40, 10.0);
    let mut tv = TracksideTvCameraController::from_dls_or_driveline(None, &dl);
    let mut fresh = TracksideTvCameraController::from_dls_or_driveline(None, &dl);

    let f_14 = tv.evaluate(14.0, Vec3::new(0.0, -14.0, 0.0), Vec3::ZERO, 0.016);
    assert_eq!(f_14.zone_index, 0);
    let f_fresh = fresh.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    tv.reset();
    let f_reset_14 = tv.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert_eq!(f_reset_14.zone_index, 0);
    assert!(
        (f_reset_14.target_render - f_fresh.target_render).length() < 1e-4,
        "same-zone reset() on 14 m restart must match fresh aim"
    );

    // 1b. Large same-zone jump (140 m -> 0 m) snaps immediately with zero lag.
    let f_140 = tv.evaluate(140.0, Vec3::new(0.0, -140.0, 0.0), Vec3::new(0.0, -20.0, 0.0), 0.016);
    assert_eq!(f_140.zone_index, 0);
    let f_jump = tv.evaluate(0.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert!(
        (f_jump.target_render - f_fresh.target_render).length() < 1e-4,
        "same-zone 140m->0m discontinuity must track directly with zero residual lag"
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

#[test]
fn g2_1_ngp_telemetry_angles_total_clock_and_car_index() {
    let dl = straight_driveline(50, 10.0);
    let markers = DlsStageMarkers {
        start_m: 0.0,
        split1_m: None,
        split2_m: None,
        finish_m: 450.0,
        stop_control_m: None,
    };
    let mut sess = StageSession::from_parts(
        "TelemetryStage".to_string(),
        41,
        dl,
        markers,
        PaceNoteScheduler::new(Vec::new(), PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"))),
        Vec3::ZERO,
        true,
    );
    sess.set_car_index(5);
    sess.race_time_s = 0.0625;
    sess.penalties_s = 10.0;

    let read_f32 = |buf: &[u8; 664], off: usize| f32::from_le_bytes(buf[off..off + 4].try_into().unwrap());
    let read_i32 = |buf: &[u8; 664], off: usize| i32::from_le_bytes(buf[off..off + 4].try_into().unwrap());

    // Exact `NGP.dll!0x100b6bb0` + `0x100ccf70` orientation checks (including compound pose
    // where sign/offset tweaks on ZXY Euler diverge from retail signed vector angles).
    let cases: &[(&str, Quat, f32, f32, f32)] = &[
        ("identity", Quat::IDENTITY, 0.0, 0.0, -90.0),
        ("pure nose-up RotX(-15)", Quat::from_rotation_x((-15.0_f32).to_radians()), 0.0, 15.0, -90.0),
        ("pure bank-left RotY(+20)", Quat::from_rotation_y((20.0_f32).to_radians()), -20.0, 0.0, -90.0),
        ("pure yaw CCW RotZ(+30)", Quat::from_rotation_z((30.0_f32).to_radians()), 0.0, 0.0, -120.0),
        (
            "compound ZXY(45, -10, 12)",
            Quat::from_euler(
                EulerRot::ZXY,
                45.0_f32.to_radians(),
                (-10.0_f32).to_radians(),
                12.0_f32.to_radians(),
            ),
            -11.815,
            10.0,
            -134.136,
        ),
    ];

    for &(label, q, exp_roll, exp_pitch, exp_yaw) in cases {
        let veh = VehicleState {
            orientation_phys: q,
            ..VehicleState::default()
        };
        let pkt = NgpTelemetryPacket::from_live(
            &sess,
            &veh,
            &CarInputs::default(),
            None,
            None,
            1.0 / 60.0,
        );
        let wire = pkt.encode_le();
        // Wire offsets: 12 = stage_.raceTime_, 56 = car_.index_, 76/80/84 = roll/pitch/yaw.
        let wire_race_time = read_f32(&wire, 12);
        let wire_car_index = read_i32(&wire, 56);
        let wire_roll = read_f32(&wire, 76);
        let wire_pitch = read_f32(&wire, 80);
        let wire_yaw = read_f32(&wire, 84);
        assert!(
            (wire_race_time - 10.0625).abs() < 1e-4,
            "{label}: stage_.raceTime_ must emit total_time_s (10.0625), got {wire_race_time}"
        );
        assert_eq!(wire_car_index, 5, "{label}: car_.index_ must emit resolved slot 5");
        assert!(
            (wire_roll - exp_roll).abs() < 0.01
                && (wire_pitch - exp_pitch).abs() < 0.01
                && (wire_yaw - exp_yaw).abs() < 0.01,
            "{label}: expected NGP ({exp_roll:.3}, {exp_pitch:.3}, {exp_yaw:.3}), got ({wire_roll:.3}, {wire_pitch:.3}, {wire_yaw:.3})"
        );
    }

    // `StageSession::reset()` must preserve `car_index` while zeroing elapsed time & penalties.
    sess.reset();
    let pkt_after_reset = NgpTelemetryPacket::from_live(
        &sess,
        &VehicleState::default(),
        &CarInputs::default(),
        None,
        None,
        1.0 / 60.0,
    );
    assert_eq!(pkt_after_reset.car_index, 5);
    assert!((pkt_after_reset.stage_race_time - 0.0).abs() < 1e-6);
}

#[test]
fn g2_2_live_cfh_speed_gate_and_retail_outside_assistance_penalties() {
    let make_sess = || {
        let dl = straight_driveline(60, 10.0);
        let markers = DlsStageMarkers {
            start_m: 0.0,
            split1_m: None,
            split2_m: None,
            finish_m: 500.0,
            stop_control_m: None,
        };
        StageSession::from_parts(
            "CFHStage".to_string(),
            12,
            dl,
            markers,
            PaceNoteScheduler::new(Vec::new(), PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"))),
            Vec3::ZERO,
            true,
        )
    };

    // 1. Verify exact retail `RBR!0x00573900` -> `0x00576710` penalty table AND exact 1.0 s
    //    delayed posting to both `penalties_s` and NGP UDP wire offset 12 (`stage_.raceTime_`)
    //    across all damage indices & season tiers, for both manual CFH and spectator recovery.
    let wire_race_time = |s: &StageSession, st: &VehicleState| -> f32 {
        let wire = NgpTelemetryPacket::from_live(s, st, &CarInputs::default(), None, None, 0.0625)
            .encode_le();
        f32::from_le_bytes(wire[12..16].try_into().unwrap())
    };
    let idle_veh = VehicleState {
        cog_pos_phys: Vec3::new(0.0, -50.0, 0.0),
        linear_vel_phys: Vec3::ZERO,
        ..VehicleState::default()
    };
    for (lvl, expected) in [
        (0u8, OUTSIDE_ASSISTANCE_PENALTY_SAFE_S),
        (1, OUTSIDE_ASSISTANCE_PENALTY_SAFE_S),
        (2, OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S),
        (3, OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S),
    ] {
        assert_eq!(OutsideAssistanceRule::from_damage_level(lvl).penalty_s(), expected);
    }
    for (rule, expected, allows_spectator) in [
        (OutsideAssistanceRule::SeasonTier(1), 10.0_f32, true),
        (OutsideAssistanceRule::SeasonTier(2), 20.0, true),
        (OutsideAssistanceRule::DamageRealistic, 35.0, true),
    ] {
        let mut s = make_sess();
        s.set_outside_assistance_rule(rule);
        // Retail `RBR!0x0056a620` blocks manual CFH while total_time < 2.0 s.
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_none());
        s.race_time_s = 2.0;
        // Preserve `assistance_rule` across `reset()` while clearing any pending timer.
        let _ = s.trigger_call_for_help_at_velocity(Vec3::ZERO);
        assert_eq!(s.pending_outside_assistance_age_s(), Some(0.0));
        s.reset();
        assert_eq!(s.outside_assistance_penalty_s(), expected);
        assert_eq!(s.pending_outside_assistance_age_s(), None);
        s.race_time_s = 2.0;

        // (a) Manual CFH: pending through 0.000, 0.125, 0.500, 0.875 s -> posts at exact 1.000 s.
        let (_, _, ev_cfh) = s
            .trigger_call_for_help_at_velocity(Vec3::ZERO)
            .expect("stationary CFH must succeed once total_time >= 2.0 s");
        assert_eq!(ev_cfh, StageEvent::CallForHelpReset { penalty_s: expected });
        assert_eq!(s.penalties_s, 0.0);
        assert!((wire_race_time(&s, &idle_veh) - s.race_time_s).abs() < 1e-5);
        for step in 1..=14 {
            // 14 * 0.0625 s = 0.875 s exact in binary f32
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
            assert_eq!(
                s.penalties_s, 0.0,
                "rule {rule:?} CFH must stay uncharged at age={} s",
                step as f32 * 0.0625
            );
            assert!(
                (wire_race_time(&s, &idle_veh) - s.race_time_s).abs() < 1e-5,
                "rule {rule:?} wire[12] must not include CFH penalty before 1.0 s"
            );
        }
        // Step 15 (0.9375 s) still uncharged; Step 16 (1.000 s) crosses 1.0 s -> charges +expected!
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        assert_eq!(s.penalties_s, 0.0);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        assert!((s.penalties_s - expected).abs() < 1e-4);
        assert!((wire_race_time(&s, &idle_veh) - (s.race_time_s + expected)).abs() < 1e-4);
        assert_eq!(s.pending_outside_assistance_age_s(), None);

        // (b) Non-retirement spectator recovery: identical 0.000..0.875 pending -> 1.000 crossing!
        assert!(allows_spectator);
        let (_, _, ev_spec) = s
            .trigger_spectator_recovery()
            .expect("spectator recovery must succeed");
        assert_eq!(ev_spec, StageEvent::CallForHelpReset { penalty_s: expected });
        assert!((s.penalties_s - expected).abs() < 1e-4);
        for _ in 0..14 {
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
            assert!((s.penalties_s - expected).abs() < 1e-4);
            assert!((wire_race_time(&s, &idle_veh) - (s.race_time_s + expected)).abs() < 1e-4);
        }
        for _ in 0..2 {
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }
        assert!((s.penalties_s - expected * 2.0).abs() < 1e-4);
        assert!((wire_race_time(&s, &idle_veh) - (s.race_time_s + expected * 2.0)).abs() < 1e-4);

        // Wait out retail 8.5 s CFH cooldown (`RBR!0x00573920`) before triggering manual CFH again!
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_none());
        for _ in 0..128 {
            // 128 * 0.0625 = 8.0 s -> total age 9.0 s >= 8.5 s
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }

        // (c) CFH followed 0.5 s later by spectator recovery resets CHUD+0x270 to 0.0: at 0.5 s
        //     since second (1.0 s since first) STILL no charge; at 1.0 s since second, ONLY ONE +expected!
        let pen_base = s.penalties_s;
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        for _ in 0..8 {
            // 0.500 s elapsed since first signal
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }
        assert!((s.penalties_s - pen_base).abs() < 1e-4);
        assert!(s.trigger_spectator_recovery().is_some());
        for _ in 0..8 {
            // 0.500 s elapsed since second signal (1.000 s since first) -> STILL uncharged!
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
            assert!((s.penalties_s - pen_base).abs() < 1e-4);
            assert!((wire_race_time(&s, &idle_veh) - (s.race_time_s + pen_base)).abs() < 1e-4);
        }
        for _ in 0..8 {
            // 1.000 s elapsed since second signal -> exactly ONE +expected charge!
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }
        assert!((s.penalties_s - (pen_base + expected)).abs() < 1e-4);
        assert!((wire_race_time(&s, &idle_veh) - (s.race_time_s + pen_base + expected)).abs() < 1e-4);

        // Wait out retail 8.5 s cooldown again before (d).
        for _ in 0..128 {
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }

        // (d) Finishing before 1.0 s elapses clears pending charge (`RBR!0x00576791` CHUD+0x144 != 0).
        let pen_pre_fin = s.penalties_s;
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        for _ in 0..8 {
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }
        assert!(s.finish_now().is_some());
        for _ in 0..16 {
            let _ = s.update(&idle_veh, &CarInputs::default(), 0.0625);
        }
        assert!((s.penalties_s - pen_pre_fin).abs() < 1e-4);
    }

    // (e) Exact Stage A retail `RBR!0x00576710` `f32` `addss`/`subss` crossing quirk:
    //     on NGP's 11/12/12/13-step frame batches (`0x3c7a4fa5`, `0x3c888889`, `0x3c888889`,
    //     `0x3c93e93f`), frame 60 hits `age == 1.0` (`+35 s`) and frame 61 computes
    //     `f32(1.0 + dt) - dt == 0.99999994 < 1.0` (second `+35 s`) for BOTH manual CFH and
    //     non-retirement spectator recovery (`DamageRealistic` +35 s tier)!
    let ngp_batch_dts = [
        f32::from_bits(0x3c7a_4fa5),
        f32::from_bits(0x3c88_8889),
        f32::from_bits(0x3c88_8889),
        f32::from_bits(0x3c93_e93f),
    ];
    for use_spectator in [false, true] {
        let mut s = make_sess();
        s.set_outside_assistance_rule(OutsideAssistanceRule::DamageRealistic);
        s.race_time_s = 2.0;
        if use_spectator {
            assert!(s.trigger_spectator_recovery().is_some());
        } else {
            assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        }
        for frame in 1..=64 {
            let dt = ngp_batch_dts[(frame - 1) % 4];
            let _ = s.update(&idle_veh, &CarInputs::default(), dt);
            let wire = wire_race_time(&s, &idle_veh);
            match frame {
                59 => {
                    assert_eq!(s.penalties_s, 0.0);
                    assert!((wire - 2.9819445).abs() < 1e-5, "frame 59 wire={wire}");
                }
                60 => {
                    assert!((s.penalties_s - 35.0).abs() < 1e-4);
                    assert!((wire - 38.0).abs() < 1e-5, "frame 60 wire={wire}");
                }
                61 => {
                    assert!(
                        (s.penalties_s - 70.0).abs() < 1e-4,
                        "retail RBR!0x00576710 posts second +35 s on frame 61 (spectator={use_spectator}), got {}",
                        s.penalties_s
                    );
                    assert!(
                        (wire - 73.015274).abs() < 1e-4,
                        "frame 61 wire[12] must match retail 73.015274 s, got {wire}"
                    );
                }
                64 => {
                    assert!((s.penalties_s - 70.0).abs() < 1e-4);
                }
                _ => {}
            }
        }
    }
    assert_eq!(CALL_FOR_HELP_PENALTY_S, 10.0);
    assert_eq!(CALL_FOR_HELP_MAX_SPEED_MPS, 1.5);
    assert_eq!(rbr_gameplay::OUTSIDE_ASSISTANCE_CHARGE_DELAY_S, 1.0);

    // 2. Retail `RBR!0x004e7730` 3D speed gate: reject > 1.5 m/s (horizontal, vertical-only,
    //    or NaN) with ZERO state mutation; accept at exact 1.5 m/s (vertical or 3D norm).
    let mut sess = make_sess();
    sess.race_time_s = 3.0;
    let fast_horiz = VehicleState {
        cog_pos_phys: Vec3::new(20.0, -50.0, 0.0),
        linear_vel_phys: Vec3::new(0.0, -55.56, 0.0), // 200 km/h
        forward_speed_mps: 55.56,
        ..VehicleState::default()
    };
    let _ = sess.update(&fast_horiz, &CarInputs::default(), 0.05);
    let pen_before = sess.penalties_s;
    let resets_before = sess.resets_count;
    let dist_before = sess.projection.distance_m;
    assert!(
        sess.trigger_call_for_help().is_none(),
        "200 km/h horizontal velocity must reject manual CFH"
    );
    assert!(
        sess.trigger_call_for_help_at_velocity(Vec3::new(0.0, 0.0, 1.501)).is_none(),
        "vertical-only velocity > 1.5 m/s must reject manual CFH"
    );
    assert!(
        sess.trigger_call_for_help_at_velocity(Vec3::new(f32::NAN, 0.0, 0.0)).is_none(),
        "non-finite velocity must reject manual CFH"
    );
    assert_eq!(sess.penalties_s, pen_before);
    assert_eq!(sess.resets_count, resets_before);
    assert_eq!(sess.projection.distance_m, dist_before);
    assert!(sess.banner.is_none());

    // Exact 1.5 m/s boundary passes (vertical-only and 3-4-5 diagonal norm, separated by 8.5 s cooldown).
    assert!(
        sess.trigger_call_for_help_at_velocity(Vec3::new(0.0, 0.0, -1.5)).is_some(),
        "exact 1.5 m/s vertical velocity must pass RBR!0x004e7730 <= 1.5 gate"
    );
    for _ in 0..90 {
        let _ = sess.update(&idle_veh, &CarInputs::default(), 0.1);
    }
    assert!(
        sess.trigger_call_for_help_at_velocity(Vec3::new(0.9, -1.2, 0.0)).is_some(),
        "exact 1.5 m/s 3D norm must pass RBR!0x004e7730 <= 1.5 gate"
    );

    // Spectator recovery is NOT speed-gated even when last observed speed was 200 km/h.
    let _ = sess.update(&fast_horiz, &CarInputs::default(), 0.05);
    assert!(
        sess.trigger_spectator_recovery().is_some(),
        "spectator recovery must still execute at high speed"
    );
}

#[test]
fn g2_3_rpl_shift_dispatch_per_tick_and_rle_split_invariance() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&root).expect("open game root");
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load surfaces");
    let (pack_name, pack_src) =
        rbr_physics::resolve_physics_for_car(&root, None, None).expect("resolve physics pack");
    let cfg = CarPhysicsConfig::load(&vfs, &pack_name, &pack_src, StageSurface::Tarmac)
        .expect("load car physics config");
    let stage = flat_test_stage_with_surfaces(37, surfaces.clone());
    let tyre = surfaces.tyre_for_surface(StageSurface::Tarmac);
    let opts = DeterministicReplayConfig::new("flat", "default", &pack_name);

    let make_rpl = |packets: Vec<RplInputPacket>| -> RplReplayFile {
        let mut rpl = RplInputRecorder::new().finish("ShiftSplit", 10, 0, 0, 0, 300, None);
        rpl.total_frames = packets.iter().map(|p| u32::from(p.repeat_count)).sum();
        rpl.packets = packets;
        RplReplayFile::parse(&rpl.encode_v8()).expect("parse encoded v8 rpl")
    };
    let pkt = |repeat_count: u16, ctrl: RplControlFrame| RplInputPacket {
        repeat_count,
        state_crc8: 0,
        inputs: ctrl.quantize(),
    };
    let throttle_ctrl = |flags: u8, direct_gear: u8| RplControlFrame {
        flags,
        throttle: 1.0,
        direct_gear,
        ..RplControlFrame::default()
    };

    // 1. Coalesced `[repeat=2, SHIFT_UP]` vs split `[1, SHIFT_UP], [1, SHIFT_UP]`:
    //    must dispatch BOTH upshifts (`2 -> 3 -> 4`) with bit-exact identical trajectory!
    let rpl_up_coal = make_rpl(vec![
        pkt(30, throttle_ctrl(0, 0)),
        pkt(2, throttle_ctrl(RPL_FLAG_SHIFT_UP, 0)),
        pkt(150, throttle_ctrl(0, 0)),
    ]);
    let rpl_up_split = make_rpl(vec![
        pkt(30, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_UP, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_UP, 0)),
        pkt(150, throttle_ctrl(0, 0)),
    ]);
    let res_up_coal = simulate_rpl_deterministically(
        &rpl_up_coal,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_up_split = simulate_rpl_deterministically(
        &rpl_up_split,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(res_up_coal.summary.shift_events, 2, "two expanded SHIFT_UP ticks must execute 2 upshifts");
    assert_eq!(res_up_split.summary.shift_events, 2);
    assert_eq!(res_up_coal.summary.final_fingerprint.gear_idx, 4);
    assert_eq!(res_up_coal.summary.final_fingerprint, res_up_split.summary.final_fingerprint);
    assert_eq!(res_up_coal.summary.trajectory_hash_u64, res_up_split.summary.trajectory_hash_u64);

    // 2. Coalesced `[repeat=2, SHIFT_DOWN]` after reaching gear 4 vs split `[1, DOWN], [1, DOWN]`:
    let rpl_dn_coal = make_rpl(vec![
        pkt(30, throttle_ctrl(0, 0)),
        pkt(2, throttle_ctrl(RPL_FLAG_SHIFT_UP, 0)),
        pkt(60, throttle_ctrl(0, 0)),
        pkt(2, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        pkt(90, throttle_ctrl(0, 0)),
    ]);
    let rpl_dn_split = make_rpl(vec![
        pkt(30, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_UP, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_UP, 0)),
        pkt(60, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        pkt(90, throttle_ctrl(0, 0)),
    ]);
    let res_dn_coal = simulate_rpl_deterministically(
        &rpl_dn_coal,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_dn_split = simulate_rpl_deterministically(
        &rpl_dn_split,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(res_dn_coal.summary.shift_events, 4);
    assert_eq!(res_dn_coal.summary.final_fingerprint.gear_idx, 2);
    assert_eq!(res_dn_coal.summary.final_fingerprint, res_dn_split.summary.final_fingerprint);
    assert_eq!(res_dn_coal.summary.trajectory_hash_u64, res_dn_split.summary.trajectory_hash_u64);

    // 3. Repeated `RPL_FLAG_DIRECT_GEAR` (gear 4 held for 3 ticks) vs split `[1, 1, 1]`:
    //    bit-exact identical AND counts 1 actual target_gear change (not 3 redundant holds!).
    let rpl_dg_coal = make_rpl(vec![
        pkt(30, throttle_ctrl(0, 0)),
        pkt(3, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 4)),
        pkt(90, throttle_ctrl(0, 0)),
    ]);
    let rpl_dg_split = make_rpl(vec![
        pkt(30, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 4)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 4)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 4)),
        pkt(90, throttle_ctrl(0, 0)),
    ]);
    let res_dg_coal = simulate_rpl_deterministically(
        &rpl_dg_coal,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_dg_split = simulate_rpl_deterministically(
        &rpl_dg_split,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(res_dg_coal.summary.shift_events, 1);
    assert_eq!(res_dg_split.summary.shift_events, 1);
    assert_eq!(res_dg_coal.summary.final_fingerprint, res_dg_split.summary.final_fingerprint);
    assert_eq!(res_dg_coal.summary.trajectory_hash_u64, res_dg_split.summary.trajectory_hash_u64);

    // 4. Vetoed downshift into Reverse while moving forward > 3 m/s (coalesced vs split):
    //    accelerate to > 15 m/s in 1st, shift to Neutral (1), then issue 2 ticks of SHIFT_DOWN
    //    (requesting Reverse 0 -> vetoed by forward-speed lockout!).
    let rpl_veto_coal = make_rpl(vec![
        pkt(360, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 1)),
        pkt(2, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        pkt(60, throttle_ctrl(0, 0)),
    ]);
    let rpl_veto_split = make_rpl(vec![
        pkt(360, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 1)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        pkt(60, throttle_ctrl(0, 0)),
    ]);
    let res_veto_coal = simulate_rpl_deterministically(
        &rpl_veto_coal,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_veto_split = simulate_rpl_deterministically(
        &rpl_veto_split,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(
        res_veto_coal.summary.shift_events, 1,
        "only Neutral selection (2->1) should count; vetoed Reverse downshifts must not count"
    );
    assert_eq!(res_veto_coal.summary.final_fingerprint.gear_idx, 1);
    assert_eq!(res_veto_coal.summary.final_fingerprint, res_veto_split.summary.final_fingerprint);
    assert_eq!(res_veto_coal.summary.trajectory_hash_u64, res_veto_split.summary.trajectory_hash_u64);

    // 5. Held `RPL_FLAG_DIRECT_GEAR` Reverse (gear 0) while moving forward > 3 m/s (12 ticks):
    //    must preserve live held-gate Reverse lockout debounce (`gearbox_health` stays ~0.92,
    //    NOT crushed down to 0.15 across 12 ticks), report `shift_events == 0` while vetoed
    //    (dropping 2->1 to Neutral on veto is NOT an admitted shift!), match live `VehicleSim`
    //    held H-shifter `CarInputs::direct_gear` AND 1-tick Reverse pulse speed after re-engaging
    //    1st (`gear 2`, `shift_events == 1`), remain bit-exact under RLE splitting `[12]` vs
    //    `[1; 12]`, and disarm the lockout once released so a fresh second slam pays wear again.
    let rpl_rev_hold12_only = make_rpl(vec![
        pkt(360, throttle_ctrl(0, 0)),
        pkt(12, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
    ]);
    let mut split_rev_only = vec![pkt(360, throttle_ctrl(0, 0))];
    split_rev_only.extend((0..12).map(|_| pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0))));
    let rpl_rev_hold12_only_split = make_rpl(split_rev_only);

    let res_rev_hold_only = simulate_rpl_deterministically(
        &rpl_rev_hold12_only,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_rev_hold_only_split = simulate_rpl_deterministically(
        &rpl_rev_hold12_only_split,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(
        res_rev_hold_only.summary.shift_events, 0,
        "vetoed direct Reverse (dropping 2->1 to Neutral) must NOT be counted as an admitted shift"
    );
    assert_eq!(res_rev_hold_only_split.summary.shift_events, 0);
    assert_eq!(res_rev_hold_only.summary.final_fingerprint.gear_idx, 1);
    assert_eq!(
        res_rev_hold_only.summary.final_fingerprint,
        res_rev_hold_only_split.summary.final_fingerprint
    );
    assert_eq!(
        res_rev_hold_only.summary.trajectory_hash_u64,
        res_rev_hold_only_split.summary.trajectory_hash_u64
    );

    // Compare 1-tick Reverse pulse vs 12-tick coalesced hold vs 12-tick split hold vs live
    // held H-shifter (`VehicleSim::step_fixed_once` with `CarInputs::direct_gear = Some(0)`),
    // then re-engage 1st gear for 180 ticks.
    let rpl_rev_pulse_reengage = make_rpl(vec![
        pkt(360, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
        pkt(11, throttle_ctrl(0, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)),
        pkt(180, throttle_ctrl(0, 0)),
    ]);
    let rpl_rev_hold_reengage = make_rpl(vec![
        pkt(360, throttle_ctrl(0, 0)),
        pkt(12, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)),
        pkt(180, throttle_ctrl(0, 0)),
    ]);
    let mut split_rev_reengage = vec![pkt(360, throttle_ctrl(0, 0))];
    split_rev_reengage.extend((0..12).map(|_| pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0))));
    split_rev_reengage.push(pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)));
    split_rev_reengage.push(pkt(180, throttle_ctrl(0, 0)));
    let rpl_rev_hold_reengage_split = make_rpl(split_rev_reengage);

    let res_pulse = simulate_rpl_deterministically(
        &rpl_rev_pulse_reengage,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_hold = simulate_rpl_deterministically(
        &rpl_rev_hold_reengage,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_hold_split = simulate_rpl_deterministically(
        &rpl_rev_hold_reengage_split,
        &stage,
        &cfg,
        tyre.clone(),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(res_pulse.summary.shift_events, 1, "only admitted 1st re-engage counts");
    assert_eq!(res_hold.summary.shift_events, 1, "only admitted 1st re-engage counts");
    assert_eq!(res_hold_split.summary.shift_events, 1);
    assert_eq!(
        res_hold.summary.final_fingerprint, res_hold_split.summary.final_fingerprint,
        "held Reverse coalesced [12] vs split [1; 12] must be bit-exact"
    );
    assert_eq!(
        res_hold.summary.trajectory_hash_u64, res_hold_split.summary.trajectory_hash_u64
    );
    assert_eq!(
        res_hold.summary.trajectory_hash_u64, res_pulse.summary.trajectory_hash_u64,
        "12-tick unbroken Reverse hold must not overcharge gearbox wear vs 1-tick Reverse pulse"
    );

    // Verify exact parity with live `VehicleSim` held H-shifter (`gearbox_health == 0.92`, NOT 0.15).
    let mut live_sim = rbr_physics::VehicleSim::new(
        cfg.clone(),
        tyre,
        &stage,
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
    );
    let base_in = CarInputs {
        throttle: 1.0,
        auto_shift: false,
        ..CarInputs::default()
    };
    for _ in 0..360 {
        live_sim.step_fixed_once(&stage, base_in);
    }
    assert!(
        live_sim.state.forward_speed_mps > 3.0,
        "expected > 3 m/s before Reverse lockout test, got {}",
        live_sim.state.forward_speed_mps
    );
    let rev_in = CarInputs {
        direct_gear: Some(0),
        ..base_in
    };
    for _ in 0..12 {
        live_sim.step_fixed_once(&stage, rev_in);
    }
    assert!(
        (live_sim.state.gearbox_health - 0.92).abs() < 1e-4,
        "live held H-shifter Reverse debounce must charge -0.08 once (0.92), got {}",
        live_sim.state.gearbox_health
    );
    live_sim.step_fixed_once(&stage, CarInputs { direct_gear: Some(2), ..base_in });
    for _ in 0..180 {
        live_sim.step_fixed_once(&stage, base_in);
    }
    assert_eq!(
        res_hold.summary.final_fingerprint,
        live_sim.state.fingerprint(),
        "deterministic replay held Reverse + re-engage 1st must match live H-shifter bit-for-bit"
    );

    // Releasing Reverse for 1 tick disarms held-gate lockout so a fresh second Reverse slam pays
    // another -0.08 crunch (0.92 -> 0.84) and diverges from an unbroken 12-tick hold, matching live!
    let rpl_rev_reslam = make_rpl(vec![
        pkt(360, throttle_ctrl(0, 0)),
        pkt(5, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
        pkt(1, throttle_ctrl(0, 0)),
        pkt(6, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
        pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)),
        pkt(180, throttle_ctrl(0, 0)),
    ]);
    let res_reslam = simulate_rpl_deterministically(
        &rpl_rev_reslam,
        &stage,
        &cfg,
        surfaces.tyre_for_surface(StageSurface::Tarmac),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(res_reslam.summary.shift_events, 1);
    assert!(
        (res_hold.summary.final_gearbox_health - 0.92).abs() < 1e-4
            && (res_reslam.summary.final_gearbox_health - 0.84).abs() < 1e-4,
        "releasing Reverse gate must disarm lockout so a fresh slam charges wear again (hold={}, reslam={})",
        res_hold.summary.final_gearbox_health,
        res_reslam.summary.final_gearbox_health
    );

    // 6. High-rate 600 Hz v8 replay (where even ticks run 0 physics substeps because 300 < 600):
    //    (a) A 1-tick Neutral (`DIRECT_GEAR = 1`) pulse on tick 0 (zero-substep tick!) MUST be
    //        dispatched just like tick 1 (1-substep tick), yielding 1 shift and Neutral (`1`).
    //    (b) Unbroken 24-tick held Reverse at 600 Hz (12 physics substeps) preserves held-Reverse
    //        debounce (`shift_events == 0`, RLE split invariant `[24]` == `[1; 24]`), and a 1-tick
    //        release on a zero-substep tick disarms lockout so a second slam diverges!
    let make_rpl_hz = |hz: u32, packets: Vec<RplInputPacket>| -> RplReplayFile {
        let mut rpl = RplInputRecorder::new().finish("Shift600Hz", 10, 0, 0, 0, hz, None);
        rpl.total_frames = packets.iter().map(|p| u32::from(p.repeat_count)).sum();
        rpl.packets = packets;
        RplReplayFile::parse(&rpl.encode_v8()).expect("parse encoded v8 600 Hz rpl")
    };
    let rpl_600_tick0 = make_rpl_hz(
        600,
        vec![
            pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 1)),
            pkt(179, throttle_ctrl(0, 0)),
        ],
    );
    let rpl_600_tick1 = make_rpl_hz(
        600,
        vec![
            pkt(1, throttle_ctrl(0, 0)),
            pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 1)),
            pkt(178, throttle_ctrl(0, 0)),
        ],
    );
    let res_600_t0 = simulate_rpl_deterministically(
        &rpl_600_tick0,
        &stage,
        &cfg,
        surfaces.tyre_for_surface(StageSurface::Tarmac),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_600_t1 = simulate_rpl_deterministically(
        &rpl_600_tick1,
        &stage,
        &cfg,
        surfaces.tyre_for_surface(StageSurface::Tarmac),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(
        (res_600_t0.summary.shift_events, res_600_t0.summary.final_fingerprint.gear_idx),
        (1, 1),
        "600 Hz zero-substep tick 0 direct-gear Neutral pulse must dispatch 1 shift to Neutral"
    );
    assert_eq!(
        (res_600_t1.summary.shift_events, res_600_t1.summary.final_fingerprint.gear_idx),
        (1, 1)
    );

    let rpl_600_rev_hold = make_rpl_hz(
        600,
        vec![
            pkt(720, throttle_ctrl(0, 0)),
            pkt(24, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
            pkt(2, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)),
            pkt(360, throttle_ctrl(0, 0)),
        ],
    );
    let rpl_600_rev_zero_substep_release = make_rpl_hz(
        600,
        vec![
            pkt(720, throttle_ctrl(0, 0)),
            pkt(12, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
            // Tick 732 (even -> 0 physics substeps) releases DIRECT_GEAR, disarming Reverse latch!
            pkt(1, throttle_ctrl(0, 0)),
            pkt(11, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
            pkt(2, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)),
            pkt(360, throttle_ctrl(0, 0)),
        ],
    );
    let res_600_hold = simulate_rpl_deterministically(
        &rpl_600_rev_hold,
        &stage,
        &cfg,
        surfaces.tyre_for_surface(StageSurface::Tarmac),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    let res_600_rel = simulate_rpl_deterministically(
        &rpl_600_rev_zero_substep_release,
        &stage,
        &cfg,
        surfaces.tyre_for_surface(StageSurface::Tarmac),
        Vec3::new(0.0, 0.0, 0.2),
        Vec3::NEG_Y,
        &opts,
    );
    assert_eq!(res_600_hold.summary.shift_events, 1);
    assert_eq!(res_600_rel.summary.shift_events, 1);
    assert_eq!(
        res_600_hold.summary.final_fingerprint, res_hold.summary.final_fingerprint,
        "600 Hz 24-tick unbroken Reverse hold must match 300 Hz 12-tick hold (live 0.92 health) bit-for-bit"
    );
    assert!(
        (res_600_hold.summary.final_gearbox_health - 0.92).abs() < 1e-4
            && (res_600_rel.summary.final_gearbox_health - 0.84).abs() < 1e-4,
        "600 Hz zero-substep gate release must disarm Reverse lockout so a second slam pays wear (hold={}, rel={})",
        res_600_hold.summary.final_gearbox_health,
        res_600_rel.summary.final_gearbox_health
    );

    // 7. High-rate 600 Hz and 720 Hz queued/held Reverse arbitration at input-sample boundaries:
    //    - Queued + held Reverse on the SAME zero-substep sample deduplicates to 1 charge (0.92),
    //      matching a single queued Reverse bit-for-bit.
    //    - Separate queued Reverse on a zero-substep sample followed by a fresh held Reverse
    //      (immediately at 600 Hz, or after an intervening zero-substep idle sample at 720 Hz)
    //      must charge BOTH (0.84), matching two separate queued Reverse samples bit-for-bit.
    //    - Releasing a held Reverse ON the sample carrying a new queued Reverse must charge BOTH
    //      (0.84), matching releasing one zero-substep sample earlier bit-for-bit.
    for (hz, warmup, gap_idle) in [(600u32, 720u16, 0u16), (720u32, 864u16, 1u16)] {
        let accel_after = (hz / 2) as u16; // 0.5 s in 1st gear so 0.92 vs 0.84 wear diverges
        let prep_neutral = vec![
            pkt(warmup - 2, throttle_ctrl(0, 0)),
            pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 1)), // select Neutral
            pkt(1, throttle_ctrl(0, 0)),                    // release gate before zero-substep test tick
        ];
        let run_seq = |mid: Vec<RplInputPacket>| {
            let mut pkts = prep_neutral.clone();
            pkts.extend(mid);
            pkts.push(pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 2)));
            pkts.push(pkt(accel_after, throttle_ctrl(0, 0)));
            let rpl = make_rpl_hz(hz, pkts);
            simulate_rpl_deterministically(
                &rpl,
                &stage,
                &cfg,
                surfaces.tyre_for_surface(StageSurface::Tarmac),
                Vec3::new(0.0, 0.0, 0.2),
                Vec3::NEG_Y,
                &opts,
            )
        };
        let pad_gap = |v: &mut Vec<RplInputPacket>| {
            if gap_idle > 0 {
                v.push(pkt(gap_idle, throttle_ctrl(0, 0)));
            }
        };

        // (a) Single queued Reverse on zero-substep tick (1 charge -> 0.92).
        let mut s_q1 = vec![pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0))];
        pad_gap(&mut s_q1);
        s_q1.push(pkt(1, throttle_ctrl(0, 0)));
        let res_q1 = run_seq(s_q1);

        // (b) Queued + held Reverse on SAME zero-substep tick (deduplicated -> 1 charge -> 0.92).
        let mut s_same = vec![pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN | RPL_FLAG_DIRECT_GEAR, 0))];
        pad_gap(&mut s_same);
        s_same.push(pkt(1, throttle_ctrl(0, 0)));
        let res_same = run_seq(s_same);

        // (c) Two separate queued Reverse samples (2 charges -> 0.84).
        let mut s_q2 = vec![pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0))];
        pad_gap(&mut s_q2);
        s_q2.push(pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)));
        let res_q2 = run_seq(s_q2);

        // (d) Separate queued Reverse on zero-substep tick, then fresh held Reverse (2 charges -> 0.84).
        let mut s_q_then_h = vec![pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0))];
        pad_gap(&mut s_q_then_h);
        s_q_then_h.push(pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)));
        let res_q_then_h = run_seq(s_q_then_h);

        // (e) Held Reverse -> release on prior zero-substep tick -> queued Reverse (2 charges -> 0.84).
        let s_h_rel_before = vec![
            pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
            pkt(1, throttle_ctrl(0, 0)),
            pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        ];
        let res_h_rel_before = run_seq(s_h_rel_before);

        // (f) Held Reverse -> release ON SAME sample as queued Reverse (2 charges -> 0.84).
        let mut s_h_rel_on = vec![
            pkt(1, throttle_ctrl(RPL_FLAG_DIRECT_GEAR, 0)),
            pkt(1, throttle_ctrl(RPL_FLAG_SHIFT_DOWN, 0)),
        ];
        s_h_rel_on.push(pkt(1, throttle_ctrl(0, 0)));
        let res_h_rel_on = run_seq(s_h_rel_on);

        assert_eq!(
            res_same.summary.trajectory_hash_u64, res_q1.summary.trajectory_hash_u64,
            "{hz} Hz same-sample queued+held Reverse must deduplicate to 1 charge (0.92)"
        );
        assert!(
            (res_q1.summary.final_gearbox_health - 0.92).abs() < 1e-4
                && (res_same.summary.final_gearbox_health - 0.92).abs() < 1e-4,
            "{hz} Hz single / deduplicated Reverse charge must yield 0.92 health (q1={}, same={})",
            res_q1.summary.final_gearbox_health,
            res_same.summary.final_gearbox_health
        );
        assert!(
            (res_q2.summary.final_gearbox_health - 0.84).abs() < 1e-4,
            "{hz} Hz two separate queued Reverse samples must charge 2x (0.84 vs 0.92), got {}",
            res_q2.summary.final_gearbox_health
        );
        assert!(
            (res_q_then_h.summary.final_gearbox_health - 0.84).abs() < 1e-4
                && res_q_then_h.summary.trajectory_hash_u64 == res_q2.summary.trajectory_hash_u64,
            "{hz} Hz separate queued then fresh held Reverse must charge 2x (0.84), not merge across zero-substep ticks (got {})",
            res_q_then_h.summary.final_gearbox_health
        );
        assert!(
            (res_h_rel_on.summary.final_gearbox_health - 0.84).abs() < 1e-4
                && (res_h_rel_before.summary.final_gearbox_health - 0.84).abs() < 1e-4
                && res_h_rel_on.summary.trajectory_hash_u64
                    == res_h_rel_before.summary.trajectory_hash_u64,
            "{hz} Hz releasing held Reverse on the queued-Reverse sample must match releasing one zero-substep tick earlier (0.84; on={}, before={})",
            res_h_rel_on.summary.final_gearbox_health,
            res_h_rel_before.summary.final_gearbox_health
        );
    }
}

#[test]
fn g2_4_rally_campaign_carries_championship_points_across_rallies() {
    let make_rally = |name: &str, s0: u32, s1: u32| SeasonRally {
        name: name.to_string(),
        setup: SeasonRallySetup::default(),
        stages: vec![
            SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id: s0,
                time_of_day: 0,
                tint_set: 0,
                hour: 9,
                minute: 0,
            },
            SeasonStageSlot {
                season_tier: 1,
                stage_index: 1,
                stage_id: s1,
                time_of_day: 0,
                tint_set: 0,
                hour: 11,
                minute: 0,
            },
        ],
    };
    let season = SeasonData {
        rallies: vec![
            make_rally("Canberra", 10, 11),
            make_rally("England", 20, 21),
        ],
    };
    let ai = AiDriverRoster {
        drivers: vec![AiDriverProfile {
            name: "R. Burns".to_string(),
            codriver: "R. Reid".to_string(),
            photo_id: 0,
            technique: 9,
            temperament: 0,
            gravel_skill: 9,
            tarmac_skill: 9,
            snow_skill: 9,
            wet_skill: 9,
            speed: 9,
            endurance: 9,
            physical_condition: 9,
            history_string_id: 0,
            nationality: 1,
        }],
        ..AiDriverRoster::default()
    };

    // Rally 0: Player wins (10 pts), R. Burns P2 (8 pts).
    let mut r0 = RallyCampaign::from_season_index(
        &season,
        0,
        1,
        &GameCatalog::default(),
        &StageParTimes::default(),
        ai.clone(),
        "Player",
    )
    .unwrap();
    r0.record_player_stage_finish(120.0, 0.0, VehicleDamageState::default(), None);
    if r0.active_service_park.is_some() {
        let _ = r0.commit_service_park();
    }
    r0.record_player_stage_finish(120.0, 0.0, VehicleDamageState::default(), None);
    assert!(r0.rally_finished);
    assert_eq!(r0.championship_points.get("Player"), Some(&10));
    assert_eq!(r0.championship_points.get("R. Burns"), Some(&8));

    // Rally 1 seeded with carried-over points: mid-rally save_summary must preserve (10, 8),
    // NOT overwrite them with 0, and finishing Rally 1 must accumulate to (20, 16).
    let mut r1 = RallyCampaign::from_season_index(
        &season,
        1,
        1,
        &GameCatalog::default(),
        &StageParTimes::default(),
        ai,
        "Player",
    )
    .unwrap()
    .with_prior_championship_points(&r0.championship_points);
    assert_eq!(r1.championship_points.get("Player"), Some(&10));
    assert_eq!(r1.standings.iter().find(|s| s.is_player).unwrap().championship_points, 10);
    assert_eq!(r1.standings.iter().find(|s| s.driver_name == "R. Burns").unwrap().championship_points, 8);

    let tmp_ini = std::env::temp_dir().join("rbr_g2_4_campaign_carryover.ini");
    r1.record_player_stage_finish(120.0, 0.0, VehicleDamageState::default(), None);
    if r1.active_service_park.is_some() {
        let _ = r1.commit_service_park();
    }
    assert!(!r1.rally_finished);
    r1.save_summary(&tmp_ini).unwrap();
    let mid_saved = RallyCampaign::load_saved_points(&tmp_ini);
    assert_eq!(mid_saved.get("Player"), Some(&10), "Rally 1 SS1 save must not wipe Rally 0 points");
    assert_eq!(mid_saved.get("R. Burns"), Some(&8));

    r1.record_player_stage_finish(120.0, 0.0, VehicleDamageState::default(), None);
    assert!(r1.rally_finished);
    assert_eq!(r1.championship_points.get("Player"), Some(&20));
    assert_eq!(r1.championship_points.get("R. Burns"), Some(&16));
    assert_eq!(r1.standings.iter().find(|s| s.is_player).unwrap().championship_points, 20);
    assert_eq!(r1.standings.iter().find(|s| s.driver_name == "R. Burns").unwrap().championship_points, 16);
    r1.save_summary(&tmp_ini).unwrap();
    let end_saved = RallyCampaign::load_saved_points(&tmp_ini);
    let _ = std::fs::remove_file(&tmp_ini);
    assert_eq!(end_saved.get("Player"), Some(&20));
    assert_eq!(end_saved.get("R. Burns"), Some(&16));
}

#[test]
fn stage_b_s4_1_fidelity_mode_prevents_outside_assistance_double_charge() {
    use rbr_gameplay::FidelityMode;

    let dl = straight_driveline(40, 10.0);
    let markers = DlsStageMarkers {
        start_m: 10.0,
        split1_m: Some(150.0),
        split2_m: Some(250.0),
        finish_m: 380.0,
        stop_control_m: Some(400.0),
    };
    let make_sess = || {
        let mut sched = PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        sched.set_callout_lead_s(2.5);
        StageSession::from_parts(
            "Stage B S4-1 Test".to_string(),
            10,
            dl.clone(),
            markers,
            sched,
            Vec3::new(0.0, -10.0, 0.0),
            true,
        )
    };
    let idle_veh = VehicleState {
        cog_pos_phys: Vec3::new(0.0, -50.0, 0.0),
        ..VehicleState::default()
    };
    let wire_race_time = |s: &StageSession, v: &VehicleState| -> f32 {
        let wire = NgpTelemetryPacket::from_live(s, v, &CarInputs::default(), None, None, 0.0625)
            .encode_le();
        f32::from_le_bytes(wire[12..16].try_into().unwrap())
    };

    // 1. Exact NGP 720 Hz 11/12/12/13 batch repro across all 3 tiers and both CFH + spectator:
    //    under StageBEnhanced, frame 60 charges ONCE and frames 61..=200 NEVER double-charge!
    let ngp_batch_dts = [
        f32::from_bits(0x3c7a_4fa5),
        f32::from_bits(0x3c88_8889),
        f32::from_bits(0x3c88_8889),
        f32::from_bits(0x3c93_e93f),
    ];
    for (rule, expected_pen) in [
        (OutsideAssistanceRule::SeasonTier(1), 10.0),
        (OutsideAssistanceRule::SeasonTier(2), 20.0),
        (OutsideAssistanceRule::DamageRealistic, 35.0),
    ] {
        for use_spectator in [false, true] {
            let mut s = make_sess();
            s.set_fidelity_mode(FidelityMode::StageBEnhanced);
            s.set_outside_assistance_rule(rule);
            s.race_time_s = 2.0;
            if use_spectator {
                assert!(s.trigger_spectator_recovery().is_some());
            } else {
                assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
            }
            for frame in 1..=200 {
                let dt = ngp_batch_dts[(frame - 1) % 4];
                let _ = s.update(&idle_veh, &CarInputs::default(), dt);
                if frame == 59 {
                    assert_eq!(s.penalties_s, 0.0);
                } else if frame == 60 {
                    assert!((s.penalties_s - expected_pen).abs() < 1e-4);
                    if expected_pen == 35.0 {
                        assert!((wire_race_time(&s, &idle_veh) - 38.0).abs() < 1e-5);
                    }
                } else if frame >= 61 {
                    assert!(
                        (s.penalties_s - expected_pen).abs() < 1e-4,
                        "StageBEnhanced must never double-charge on frame {frame} (spectator={use_spectator}), got {}",
                        s.penalties_s
                    );
                }
            }
            // Wait past retail 8.5 s cooldown (`RBR!0x00573920`) before triggering second CFH.
            for _ in 0..420 {
                let _ = s.update(&idle_veh, &CarInputs::default(), ngp_batch_dts[0]);
            }
            // A clean second recovery arms the latch anew and charges exactly one more penalty.
            assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
            for frame in 1..=90 {
                let dt = ngp_batch_dts[(frame - 1) % 4];
                let _ = s.update(&idle_veh, &CarInputs::default(), dt);
            }
            assert!(
                (s.penalties_s - 2.0 * expected_pen).abs() < 1e-4,
                "second recovery must charge exactly once more ({}), got {}",
                2.0 * expected_pen,
                s.penalties_s
            );
        }
    }

    // 2. Adversarial dt sweep (steady 12/720..=22/720 where even f64 back-subtraction fails,
    //    plus zero/negative/NaN dt and mid-window superseding signal).
    for k in 12..=22 {
        let dt = (k as f32) / 720.0;
        let mut s = make_sess();
        s.set_fidelity_mode(FidelityMode::StageBEnhanced);
        s.set_outside_assistance_rule(OutsideAssistanceRule::DamageRealistic);
        s.race_time_s = 2.0;
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        for _ in 0..240 {
            let _ = s.update(&idle_veh, &CarInputs::default(), dt);
        }
        assert!(
            (s.penalties_s - 35.0).abs() < 1e-4,
            "steady {k}/720 must charge exactly once under StageBEnhanced, got {}",
            s.penalties_s
        );
    }
    {
        let mut s = make_sess();
        s.set_fidelity_mode(FidelityMode::StageBEnhanced);
        s.set_outside_assistance_rule(OutsideAssistanceRule::DamageRealistic);
        s.race_time_s = 2.0;
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.0);
        let _ = s.update(&idle_veh, &CarInputs::default(), -0.5);
        let _ = s.update(&idle_veh, &CarInputs::default(), f32::NAN);
        assert_eq!(s.penalties_s, 0.0);
        // Cancel before 1.0 s by finishing -> 0 penalties.
        assert!(s.finish_now().is_some());
        assert_eq!(s.penalties_s, 0.0);
    }

    // 3. Mid-stage toggle & anti-laundering provenance semantics:
    // (a) Authentic frame 60 charge -> switch to StageBEnhanced before frame 61 -> NO double charge!
    {
        let mut s = make_sess();
        s.set_outside_assistance_rule(OutsideAssistanceRule::DamageRealistic);
        s.race_time_s = 2.0;
        assert!(s.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        for frame in 1..=60 {
            let _ = s.update(&idle_veh, &CarInputs::default(), ngp_batch_dts[(frame - 1) % 4]);
        }
        assert!((s.penalties_s - 35.0).abs() < 1e-4);
        s.set_fidelity_mode(FidelityMode::StageBEnhanced);
        let _ = s.update(&idle_veh, &CarInputs::default(), ngp_batch_dts[60 % 4]);
        assert!((s.penalties_s - 35.0).abs() < 1e-4);
        assert!(s.finish_now().is_some());
        match &s.phase {
            StagePhase::Finished(res) => assert_eq!(res.fidelity_mode, FidelityMode::StageBEnhanced),
            _ => panic!("expected Finished"),
        }
    }
    // (b) Toggling StageBEnhanced ON then OFF while paused (0 running ticks in Stage B) does NOT taint!
    {
        let mut s = make_sess();
        s.set_fidelity_mode(FidelityMode::StageBEnhanced);
        s.set_fidelity_mode(FidelityMode::AuthenticNgp75);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.016);
        assert!(s.finish_now().is_some());
        match &s.phase {
            StagePhase::Finished(res) => assert_eq!(res.fidelity_mode, FidelityMode::AuthenticNgp75),
            _ => panic!("expected Finished"),
        }
    }
    // (c) Running 1 tick in StageBEnhanced then toggling OFF cannot launder provenance; post-finish
    //     toggle never mutates frozen StageResult; reset() clears latch while keeping fidelity_mode.
    {
        let mut s = make_sess();
        s.set_fidelity_mode(FidelityMode::StageBEnhanced);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.016);
        s.set_fidelity_mode(FidelityMode::AuthenticNgp75);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.016);
        assert!(s.finish_now().is_some());
        match &s.phase {
            StagePhase::Finished(res) => assert_eq!(res.fidelity_mode, FidelityMode::StageBEnhanced),
            _ => panic!("expected Finished"),
        }
        s.set_fidelity_mode(FidelityMode::AuthenticNgp75);
        match &s.phase {
            StagePhase::Finished(res) => assert_eq!(res.fidelity_mode, FidelityMode::StageBEnhanced),
            _ => panic!("expected Finished"),
        }
        s.reset();
        assert!(!s.stage_b_active_during_run);
        assert_eq!(s.fidelity_mode, FidelityMode::AuthenticNgp75);
    }
    // (d) Experimental ALS (`STAGE-B-S2-3`) provenance latches independently of `FidelityMode`:
    //     toggling ON->OFF paused doesn't taint; running 1 tick in AuthenticNgp75 with EXP ALS
    //     latches `StageResult::experimental_als_enthalpy = true` while keeping AuthenticNgp75!
    {
        let mut s = make_sess();
        s.set_experimental_als_enthalpy(true);
        s.set_experimental_als_enthalpy(false);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.016);
        assert!(!s.experimental_als_active_during_run);
        assert!(s.finish_now().is_some());
        match &s.phase {
            StagePhase::Finished(res) => {
                assert_eq!(res.fidelity_mode, FidelityMode::AuthenticNgp75);
                assert!(!res.experimental_als_enthalpy);
            }
            _ => panic!("expected Finished"),
        }

        s.reset();
        s.set_experimental_als_enthalpy(true);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.016);
        s.set_experimental_als_enthalpy(false);
        let _ = s.update(&idle_veh, &CarInputs::default(), 0.016);
        assert!(s.finish_now().is_some());
        match &s.phase {
            StagePhase::Finished(res) => {
                assert_eq!(res.fidelity_mode, FidelityMode::AuthenticNgp75);
                assert!(res.experimental_als_enthalpy);
            }
            _ => panic!("expected Finished"),
        }
        s.reset();
        assert!(!s.experimental_als_active_during_run);
        assert!(!s.experimental_als_enthalpy);
    }
}

#[test]
fn heldout_rerbr_wave4_gameplay_parity_rg1_through_rg13() {
    use rbr_formats::dls::{DlsCalloutNote, DlsSphere, DlsTvCameraMode};
    use rbr_formats::season::{
        AiDriverProfile, AiDriverRoster, RepairPartTree, SeasonRally, SeasonRallySetup,
        SeasonStageSlot, StageParTimes,
    };
    use rbr_gameplay::{
        CallForHelpRejectReason, DEFAULT_CALLOUT_LEAD_S, DEFAULT_COUNTDOWN_S,
        DISTANCE_CALL_NOTE_ID, HotseatSession, RALLY_FALSE_START_PENALTIES_S,
        RESCUE_HELICOPTER_RETIRE_DELAY_S, RallyCampaign, RallySchoolCurriculum, SchoolMedal,
        SchoolTriggerSession, ServiceParkSession, SpectatorIncidentOutcome, StageRetireReason,
        TracksideTvCameraController, retail_ai_par_multiplier, retail_service_after_minutes,
    };

    // RG-1: TV camera cut sentinels (-16/-15 onboard Mode 4, -14 chase Mode 1) & near_clip & heli.
    if let Some(root) = game_root() {
        let base = root.join("Maps/track-32_M");
        if base.with_extension("dls").is_file() {
            let dls = DlsFile::parse(&std::fs::read(base.with_extension("dls")).unwrap()).unwrap();
            let dl = DrivelineTrack::load_for_stage(&base);
            let onboard_desc = dls
                .camera_descriptors
                .iter()
                .find(|d| d.tv_mode() == DlsTvCameraMode::CutToOnboardMode4)
                .expect("RG-1: track-32_M must contain an authored -16/-15 onboard cut descriptor");
            let chase_desc = dls
                .camera_descriptors
                .iter()
                .find(|d| d.tv_mode() == DlsTvCameraMode::CutToChaseMode1)
                .expect("RG-1: track-32_M must contain an authored -14 chase cut descriptor");
            assert!(onboard_desc.tv_mode().is_car_cut());
            assert!(chase_desc.tv_mode().is_car_cut());

            let zones = dls.tv_camera_zones();
            let heli_zone = zones
                .iter()
                .find(|z| z.mode == DlsTvCameraMode::Helicopter)
                .expect("RG-1: track-32_M must contain an authored helicopter TV zone");
            let mut tv = TracksideTvCameraController::from_dls_or_driveline(Some(&dls), &dl);
            let mid_d = 0.5 * (heli_zone.enter_m + heli_zone.exit_m);
            let (p, _) = dl.sample_at_distance(mid_d).unwrap_or((Vec3::ZERO, Vec3::NEG_Y));
            let heli_frame = tv.evaluate(mid_d, p, Vec3::new(0.0, 20.0, 0.0), 0.016);
            assert_eq!(heli_frame.mode, DlsTvCameraMode::Helicopter);
            assert!(heli_frame.is_helicopter);
            assert!(!heli_frame.is_car_cut());
            assert!(heli_frame.near_clip >= 0.05 && heli_frame.near_clip <= 50.0);
        }
    }
    let mut cut_tv = TracksideTvCameraController::from_zones(
        vec![
            rbr_formats::dls::DlsTvCameraZone {
                cam_id: 43793,
                enter_m: 0.0,
                exit_m: 100.0,
                pos_phys: [0.0, 0.0, 2.0],
                euler_rad: [0.0; 3],
                fov_deg: 80.0,
                zoom_or_lead: 0.0,
                near_clip: 0.35,
                mode: DlsTvCameraMode::CutToOnboardMode4,
                track_player_car: false,
                is_helicopter: false,
                is_knockable: false,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            },
            rbr_formats::dls::DlsTvCameraZone {
                cam_id: 43792,
                enter_m: 100.0,
                exit_m: 200.0,
                pos_phys: [0.0, 0.0, 2.0],
                euler_rad: [0.0; 3],
                fov_deg: 80.0,
                zoom_or_lead: 0.0,
                near_clip: 0.75,
                mode: DlsTvCameraMode::CutToChaseMode1,
                track_player_car: false,
                is_helicopter: false,
                is_knockable: false,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            },
        ],
        true,
    );
    let f_onboard = cut_tv.evaluate(50.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert_eq!(f_onboard.mode, DlsTvCameraMode::CutToOnboardMode4);
    assert!(f_onboard.is_car_cut());
    assert!((f_onboard.near_clip - 0.35).abs() < 1e-6);
    let f_chase = cut_tv.evaluate(150.0, Vec3::ZERO, Vec3::ZERO, 0.016);
    assert_eq!(f_chase.mode, DlsTvCameraMode::CutToChaseMode1);
    assert!(f_chase.is_car_cut());
    assert!((f_chase.near_clip - 0.75).abs() < 1e-6);

    // RG-2, RG-3, RG-4, RG-11: Rally School first-touch latch, flags & 1 rejection, B2 speed zone
    // 0..40 km/h, A10 gravel setup, B5/A12 title_keys, SeverityMax cap, and obstacle-hit fail latch.
    let school = RallySchoolCurriculum::build(None);
    let a10 = school.lessons.iter().find(|l| l.code == "A10").unwrap();
    assert_eq!(a10.school_setup_entry, "Physics/school/gravel.lsp", "RG-4: A10 must load gravel.lsp");
    if let Some(root) = game_root()
        && let Ok(eng) = rbr_formats::locale::LocaleStringTable::load_from_game_root(&root, "eng")
    {
        let loc_school = RallySchoolCurriculum::build(Some(&eng));
        let b5 = loc_school.lessons.iter().find(|l| l.code == "B5").unwrap();
        let a12 = loc_school.lessons.iter().find(|l| l.code == "A12").unwrap();
        assert_ne!(b5.title, a12.title, "RG-4: B5 and A12 localized titles must be distinct");
        assert!(
            b5.title.to_ascii_lowercase().contains("qual")
                || b5.title.to_ascii_lowercase().contains("test")
                || b5.title.to_ascii_lowercase().contains("trial")
                || b5.title.to_ascii_lowercase().contains("school"),
            "RG-4: B5 localized title got {:?}",
            b5.title
        );
    }

    // RG-2: B3 stop gate has flags=0x1 (`distance_m=160.392, thresholds=[18.1, 28.1, 34.1]`):
    // stopping 25 m early (`135.4 m`, diff = -25.0 < -18.1) MUST be rejected (`grade = 0`), and
    // stopping 25 m late (`185.4 m`, diff = +25.0 -> Silver 3) must LATCH Silver even if later at 160.4 m!
    let b3 = school.lessons.iter().find(|l| l.code == "B3").unwrap();
    let mut b3_early = SchoolTriggerSession::for_lesson(b3);
    b3_early.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.1);
    b3_early.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(135.4), false, 0.1);
    assert!(
        !b3_early.triggered_finish_event(),
        "RG-2: stopping 25 m early on flags&1 stop gate must NOT pass Bronze/Silver"
    );

    let mut b3_latch = SchoolTriggerSession::for_lesson(b3);
    b3_latch.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.1);
    b3_latch.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(185.4), false, 0.1); // latches Silver (3)
    b3_latch.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(160.4), false, 0.1); // cannot upgrade to Gold!
    assert_eq!(
        b3_latch.evaluate_exercise_grade(8.5, b3),
        Ok(SchoolMedal::Silver),
        "RG-2: first-touch latch must hold Silver and refuse upgrade to Gold"
    );

    // RG-11: SeverityMax caps Gold -> Silver (sev=2) / Bronze (sev=4), skipped on B5/A12; obstacle hit fails.
    let mut b3_dmg = SchoolTriggerSession::for_lesson(b3);
    b3_dmg.update_with_inputs(100.0, 0.0, 1.0, 0.0, 0.0, Some(114.5), false, 0.1);
    b3_dmg.update_with_inputs(0.5, 0.0, 0.0, 1.0, 0.0, Some(160.4), false, 0.1);
    b3_dmg.record_damage_severity(2);
    assert_eq!(b3_dmg.evaluate_exercise_grade(8.5, b3), Ok(SchoolMedal::Silver));
    b3_dmg.record_damage_severity(4);
    assert_eq!(b3_dmg.evaluate_exercise_grade(8.5, b3), Ok(SchoolMedal::Bronze));
    b3_dmg.record_obstacle_hit();
    assert!(b3_dmg.evaluate_exercise_grade(8.5, b3).is_err(), "RG-11: obstacle hit must fail");

    let b5_lesson = school.lessons.iter().find(|l| l.code == "B5").unwrap();
    let mut b5_dmg = SchoolTriggerSession::for_lesson(b5_lesson);
    b5_dmg.update_with_inputs(90.0, 0.0, 1.0, 0.0, 0.0, Some(50.0), false, 0.1);
    b5_dmg.record_damage_severity(5);
    assert_eq!(
        b5_dmg.evaluate_exercise_grade(70.0, b5_lesson),
        Ok(SchoolMedal::Gold),
        "RG-11: B5 must exempt car damage from SeverityMax cap"
    );

    // RG-3: B2 zone[1] (`min=0, max=40 km/h` from target=20 ± 20 fallback) fails if speed > 40 km/h!
    if let Some(root) = game_root() {
        let b2_dls_path = root.join("Maps/track-87_M.dls");
        if b2_dls_path.is_file() {
            let b2_dls = DlsFile::parse(&std::fs::read(&b2_dls_path).unwrap()).unwrap();
            let b2 = school.lessons.iter().find(|l| l.code == "B2").unwrap();
            let mut b2_fast = SchoolTriggerSession::for_lesson_with_dls(b2, Some(&b2_dls));
            b2_fast.update_with_inputs(55.0, 0.0, 1.0, 0.0, 0.0, Some(795.0), false, 0.1);
            assert!(
                b2_fast.evaluate_pass().is_err(),
                "RG-3: exceeding B2 zone[1] 40 km/h ceiling (min=0) must fail"
            );
        }
    }

    // RG-5: Pacenote default 4.0 s, no 38 m floor / 145 m cap, AND prefixed onto NEXT note,
    // explicit DISTANCE_CALL (13) required for numeric straight distance calls & clears pending AND!
    let catalog = game_root().map_or_else(
        || PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        |r| PaceNoteCatalog::load_from_game_root(&r),
    );
    let mut sched = PaceNoteScheduler::new(
        vec![
            DlsCalloutNote { note_id: 4, flags: 0, distance_m: 25.0 },
            DlsCalloutNote { note_id: 5, flags: 0, distance_m: 45.0 }, // 20m -> snaps to 15 -> pending AND before note 2!
            DlsCalloutNote { note_id: 2, flags: 0, distance_m: 145.0 }, // 100m gap WITHOUT id=13 -> SILENT numeric!
            DlsCalloutNote { note_id: 8, flags: 0, distance_m: 245.0 }, // 100m WITH id=13 -> calls 100!
            DlsCalloutNote { note_id: DISTANCE_CALL_NOTE_ID, flags: 0, distance_m: 246.0 },
            DlsCalloutNote { note_id: 3, flags: 0, distance_m: 345.0 },
            DlsCalloutNote { note_id: 6, flags: 0, distance_m: 700.0 },
        ],
        catalog,
    );
    assert_eq!(sched.callout_lead_s(), DEFAULT_CALLOUT_LEAD_S);
    assert_eq!(DEFAULT_CALLOUT_LEAD_S, 4.0);
    // Stationary on start line: note 25 m ahead must NOT fire prematurely (no bogus 38 m floor!).
    assert!(sched.update(0.0, 0.0, 0.016).is_empty(), "RG-5: stationary car must not trigger 25 m note");
    // Fire note 0 (25 m) & note 1 (45 m): note 1 gets prefixed `and.ogg` (not trailing on note 0)!
    let f0 = sched.update(10.0, 5.0, 0.016); // lead=20m -> 30 >= 25 (fires note 0 only)
    assert_eq!(f0.len(), 1);
    assert!(
        !f0[0].voice_clips.iter().any(|p| p.file_name().is_some_and(|n| n == "and.ogg")),
        "RG-5: AND must NOT trail note A"
    );
    let f1 = sched.update(30.0, 5.0, 0.016); // lead=20m -> 50 >= 45 (fires note 1 with leading AND!)
    assert_eq!(f1.len(), 1);
    if !f1[0].voice_clips.is_empty() {
        assert!(
            f1[0].voice_clips[0].file_name().is_some_and(|n| n == "and.ogg"),
            "RG-5: AND must prefix note B, got {:?}",
            f1[0].voice_clips
        );
    }
    assert_eq!(f1[0].hud_note.next_gap_m, None, "RG-5: gap without DISTANCE_CALL (13) must stay silent");
    let f23 = sched.update(250.0, 5.0, 0.016);
    let note8 = f23.iter().find(|t| t.hud_note.note_id == 8).expect("note 8 fired");
    assert_eq!(note8.hud_note.next_gap_m, Some(100), "RG-5: explicit DISTANCE_CALL (13) emits 100 m");
    // At 200 km/h (55.56 m/s), lead = 222.2 m (> old 145 m cap), so 700 m note fires at 485 m!
    let f_fast = sched.update(485.0, 55.56, 0.016);
    assert!(
        f_fast.iter().any(|t| (t.hud_note.note_distance_m - 700.0).abs() < 1e-3),
        "RG-5: at 55.56 m/s (lead=222 m), 700 m note must fire at 485 m (no 145 m cap)"
    );

    // RG-6, RG-8, RG-9: Championship retirement + Hotseat DNF turn advance + retail service schedule
    // (20/none/20/40/none/none) + AI Rookie/Pro/Champion & wet par multipliers + hierarchical repair subtree.
    assert_eq!(retail_service_after_minutes(0, 7), Some(20));
    assert_eq!(retail_service_after_minutes(1, 7), None);
    assert_eq!(retail_service_after_minutes(2, 7), Some(20));
    assert_eq!(retail_service_after_minutes(3, 7), Some(40));
    assert_eq!(retail_service_after_minutes(4, 7), None);
    assert_eq!(retail_service_after_minutes(5, 7), None);
    assert_eq!(retail_service_after_minutes(6, 7), None);
    assert!((retail_ai_par_multiplier(1, 10, false) - 1.30).abs() < 1e-4);
    assert!((retail_ai_par_multiplier(1, 20, false) - 1.30).abs() < 1e-4);
    assert!((retail_ai_par_multiplier(2, 10, false) - 1.11).abs() < 1e-4);
    assert!((retail_ai_par_multiplier(3, 10, false) - 1.00).abs() < 1e-4);
    assert!((retail_ai_par_multiplier(3, 10, true) - 1.09).abs() < 1e-4);

    // Hierarchical repair tree billing (`HubLB` -> `damper_LB` -> `driveshaft_LB`):
    let hier_ini = concat!(
        "3\n",
        "{\n151\n8\nHubLB\n180.0\n0.0\n0.0\n100.0\n0.0\n0.0\n",
        "  {\n141\n6\ndamper_LB\n180.0\n0.0\n0.0\n100.0\n0.0\n0.0\n",
        "    {\n142\n8\ndriveshaft_LB\n180.0\n0.0\n0.0\n100.0\n0.0\n0.0\n}\n",
        "  }\n",
        "}\n",
    );
    let hier_tree = RepairPartTree::parse_bytes(hier_ini.as_bytes()).unwrap();
    let mut hub_dmg = VehicleDamageState::default();
    hub_dmg.hub_damage[2] = 0.6;
    hub_dmg.damper_fade[2] = 0.6;
    let sp_hier = ServiceParkSession::from_damage("T".into(), 0, Some(&hier_tree), &hub_dmg, 20, 4, 6);
    assert_eq!(sp_hier.items.len(), 1, "RG-9: parent HubLB covers descendant damper_LB");
    let expected_sub = 840.0 * 1.2 * 0.075;
    assert!(
        (sp_hier.items[0].repair_time_s - expected_sub).abs() < 1e-3,
        "RG-9: HubLB must bill full subtree (840 s * 1.2 * 0.075 = {expected_sub}), got {}",
        sp_hier.items[0].repair_time_s
    );
    let _ = sp_hier.apply_repairs(&mut hub_dmg);
    assert_eq!(hub_dmg.hub_damage[2], 0.0);
    assert_eq!(hub_dmg.damper_fade[2], 0.0, "RG-9: repairing HubLB must repair covered child damper_LB");

    // Hotseat DNF advances turn; Championship retirement marks player DNF & finishes rally.
    let mut hs = HotseatSession::new_hotseat(
        "Maps/track-10_O".into(),
        "Harwood".into(),
        "dry".into(),
        vec!["P1".into(), "P2".into()],
    );
    let msg_dnf = hs.record_active_driver_retirement();
    assert!(msg_dnf.contains("P2") && hs.active_driver_idx == 1 && hs.drivers[0].retired);
    let _ = hs.record_active_driver_run(180.0, 0.0);
    assert!(hs.round_complete && hs.sorted_standings()[0].name == "P2");

    let rally = SeasonRally {
        name: "Test".into(),
        setup: SeasonRallySetup::default(),
        stages: (0..3)
            .map(|i| SeasonStageSlot {
                season_tier: 1,
                stage_index: i,
                stage_id: 10 + i as u32,
                time_of_day: 0,
                tint_set: 0,
                hour: 9 + i,
                minute: 0,
            })
            .collect(),
    };
    let ai = AiDriverRoster {
        drivers: vec![AiDriverProfile {
            name: "AI 1".into(),
            codriver: "Co".into(),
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
            nationality: 1,
        }],
        ..AiDriverRoster::default()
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
    let ret_msg = camp.record_player_retirement(VehicleDamageState::default(), None);
    assert!(ret_msg.contains("DNF") && camp.rally_finished);
    assert!(camp.standings.iter().find(|s| s.is_player).unwrap().retired);
    assert_eq!(camp.championship_points.get("Player").copied().unwrap_or(0), 0);

    // RG-7, RG-8, RG-10, RG-12, RG-13: StageSession gates, progressive false starts, Champion heli,
    // respawn_on_contact offstage, 1800 s total-time limit, 7.0 s countdown + GO-tick dt, StopControl.
    let dl = straight_driveline(100, 5.0);
    let markers = DlsStageMarkers {
        start_m: 10.0,
        split1_m: Some(150.0),
        split2_m: Some(300.0),
        finish_m: 400.0,
        stop_control_m: Some(450.0),
    };
    let make_s = |skip: bool| {
        StageSession::from_parts(
            "Wave4".into(),
            10,
            dl.clone(),
            markers,
            PaceNoteScheduler::new(Vec::new(), PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"))),
            Vec3::new(0.0, -10.0, 0.0),
            skip,
        )
    };

    // RG-8: progressive Championship false starts [10, 15, 30, 600] + 4th exclusion.
    for (prior, exp_pen, exp_excluded) in [
        (0u32, RALLY_FALSE_START_PENALTIES_S[0], false),
        (1, RALLY_FALSE_START_PENALTIES_S[1], false),
        (2, RALLY_FALSE_START_PENALTIES_S[2], false),
        (3, RALLY_FALSE_START_PENALTIES_S[3], true),
    ] {
        let mut s = make_s(false);
        s.set_championship_false_starts(true, prior);
        let jump_v = vehicle_at(Vec3::new(0.0, -11.0, 0.0), Vec3::new(0.0, -5.0, 0.0));
        let evs = s.update(&jump_v, &CarInputs::default(), 0.1);
        assert!((s.penalties_s - exp_pen).abs() < 1e-4, "prior={prior}: expected {exp_pen}, got {}", s.penalties_s);
        assert!(evs.iter().any(|e| matches!(e, StageEvent::FalseStart { penalty_s } if (*penalty_s - exp_pen).abs() < 1e-4)));
        if exp_excluded {
            assert!(matches!(
                s.phase,
                StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::FalseStartExclusion)
            ));
        } else {
            assert!(matches!(s.phase, StagePhase::Running));
        }
    }

    // RG-13: 7.0 s countdown accumulates `dt` on the GO crossing frame!
    let mut s_go = make_s(false);
    assert_eq!(DEFAULT_COUNTDOWN_S, 7.0);
    s_go.phase = StagePhase::Countdown { remaining_s: 0.02 };
    let ev_go = s_go.update(&vehicle_at(Vec3::new(0.0, -10.0, 0.0), Vec3::ZERO), &CarInputs::default(), 0.05);
    assert!(ev_go.iter().any(|e| matches!(e, StageEvent::CountdownBeep(0))));
    assert!(matches!(s_go.phase, StagePhase::Running));
    assert!((s_go.race_time_s - 0.05).abs() < 1e-6, "RG-13: GO tick must accumulate dt (0.05 s)");

    // RG-13: 1800 s stage limit checks `total_time_s()` INCLUDING penalties (`RBR!0x0057a3b9`).
    let mut s_lim = make_s(true);
    s_lim.race_time_s = 1792.0;
    s_lim.penalties_s = 10.0; // total = 1802 >= 1800
    let _ = s_lim.update(&vehicle_at(Vec3::new(0.0, -20.0, 0.0), Vec3::ZERO), &CarInputs::default(), 0.05);
    assert!(matches!(
        s_lim.phase,
        StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::TimeLimitExceeded)
    ));

    // RG-13: StopControl waits up to 20 s with frozen clock, finishing immediately when stopped inside sphere.
    let mut s_sc = make_s(true);
    s_sc.set_stop_control_sphere(
        Some(DlsSphere {
            center: [0.0, -440.0, 0.0],
            radius: 15.0,
        }),
        true,
    );
    s_sc.race_time_s = 50.0;
    for y in (20..=405).step_by(20) {
        let _ = s_sc.update(&vehicle_at(Vec3::new(0.0, -(y as f32), 0.0), Vec3::new(0.0, -20.0, 0.0)), &CarInputs::default(), 0.1);
    }
    let StagePhase::StopControl { result: sc_res, .. } = &s_sc.phase else {
        panic!("RG-13: crossing finish_m with StopControl enabled must enter StopControl, got {:?}", s_sc.phase);
    };
    let frozen_t = sc_res.total_time_s;
    // Driving past finish inside StopControl does NOT advance frozen race clock!
    let _ = s_sc.update(&vehicle_at(Vec3::new(0.0, -438.0, 0.0), Vec3::new(0.0, -10.0, 0.0)), &CarInputs::default(), 0.1);
    assert!(matches!(s_sc.phase, StagePhase::StopControl { .. }));
    // Coming to a stop (<= 1 km/h) inside StopControl sphere finishes immediately at frozen clock!
    let ev_fin = s_sc.update(&vehicle_at(Vec3::new(0.0, -440.0, 0.0), Vec3::ZERO), &CarInputs::default(), 0.1);
    assert!(ev_fin.iter().any(|e| matches!(e, StageEvent::StageFinished { total_time_s } if (*total_time_s - frozen_t).abs() < 1e-4)));
    assert!(matches!(s_sc.phase, StagePhase::Finished(ref r) if (r.total_time_s - frozen_t).abs() < 1e-4));

    // RG-10 & RG-7: Champion tier spectator incident summons 24 s rescue helicopter (blocks CFH)
    // and `brake_wall_respawn_hit` arms 1.0 s off-stage retirement!
    let mut s_champ = make_s(true);
    s_champ.set_outside_assistance_rule(OutsideAssistanceRule::SeasonTier(3));
    s_champ.race_time_s = 10.0;
    let out = s_champ.handle_spectator_incident();
    assert!(matches!(out, Some(SpectatorIncidentOutcome::RescueHelicopterArmed { .. })));
    assert_eq!(s_champ.can_call_for_help(Vec3::ZERO), Err(CallForHelpRejectReason::RetireArmed));
    for _ in 0..241 {
        let _ = s_champ.update(&vehicle_at(Vec3::new(0.0, -20.0, 0.0), Vec3::ZERO), &CarInputs::default(), 0.1);
    }
    assert!(matches!(
        s_champ.phase,
        StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::SpectatorIncident)
    ));
    assert_eq!(RESCUE_HELICOPTER_RETIRE_DELAY_S, 24.0);

    let mut s_bw = make_s(true);
    let mut bw_veh = vehicle_at(Vec3::new(0.0, -20.0, 0.0), Vec3::ZERO);
    bw_veh.brake_wall_respawn_hit = true;
    let _ = s_bw.update(&bw_veh, &CarInputs::default(), 0.1);
    assert!(s_bw.is_retire_armed(), "RG-10: brake_wall_respawn_hit must arm off-stage retirement");
    bw_veh.brake_wall_respawn_hit = false;
    for _ in 0..12 {
        let _ = s_bw.update(&bw_veh, &CarInputs::default(), 0.1);
    }
    assert!(matches!(
        s_bw.phase,
        StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::OffStage)
    ));

    // RG-12: TelemetryData::total_steps uses vehicle.physics_steps when non-zero!
    let veh_phys = VehicleState {
        physics_steps: 1500,
        ..VehicleState::default()
    };
    let pkt = NgpTelemetryPacket::from_live(&s_bw, &veh_phys, &CarInputs::default(), None, None, 0.016);
    assert_eq!(pkt.total_steps, 1500, "RG-12: total_steps must come from physics substep counter");
}

#[test]
fn def_s4_1_direct_api_nan_inf_negative_hardening() {
    use rbr_formats::season::RepairPartNode;
    use rbr_gameplay::ServiceParkSession;

    // 1. RepairPartNode: NaN damage must return 0.0 (not fall through `NaN <= 0.001 == false`)
    //    and non-finite unmount/mount durations must sanitize cleanly.
    let node = RepairPartNode {
        name: "Radiator".to_string(),
        physics_id: 10,
        importance: 9,
        unmount_time_s: 60.0,
        unmount_min_var_s: 0.0,
        unmount_max_var_s: 0.0,
        mount_time_s: 90.0,
        mount_min_var_s: 0.0,
        mount_max_var_s: 0.0,
        children: vec![],
    };
    assert_eq!(node.scaled_repair_time_s(f32::NAN, 2, 4), 0.0);
    assert_eq!(node.subtree_scaled_repair_time_s(f32::NAN, 2, 4), 0.0);
    assert_eq!(node.subtree_scaled_repair_time_s(f32::NEG_INFINITY, 2, 4), 0.0);
    let inf_node = RepairPartNode {
        unmount_time_s: f32::INFINITY,
        mount_time_s: f32::NAN,
        ..node.clone()
    };
    assert_eq!(inf_node.base_repair_time_s(), 0.0);

    // 2. VehicleDamageState::overall_damage_01: NaN channel must not poison aggregate.
    let poisoned_dmg = VehicleDamageState {
        radiator_damage: f32::NAN,
        engine_health: f32::NEG_INFINITY,
        ..VehicleDamageState::default()
    };
    let ov = poisoned_dmg.overall_damage_01();
    assert!(ov.is_finite() && (0.0..=1.0).contains(&ov), "got {ov}");

    // 3. ServiceParkSession: poisoned item durations & u32::MAX allowed_minutes.
    let dmg = VehicleDamageState {
        radiator_damage: 0.8,
        turbo_damage: 0.6,
        ..VehicleDamageState::default()
    };
    let mut sp = ServiceParkSession::from_damage("Test".to_string(), 0, None, &dmg, 20, 2, 4);
    sp.items[0].repair_time_s = f32::NAN;
    sp.items[1].repair_time_s = -500.0;
    assert_eq!(sp.selected_repair_time_s(), 0.0);
    assert_eq!(sp.overtime_seconds(), 0.0);
    assert_eq!(sp.overtime_penalty_s(), 0.0);
    sp.items[0].repair_time_s = f32::INFINITY;
    assert_eq!(sp.selected_repair_time_s(), 0.0);
    sp.allowed_minutes = u32::MAX;
    assert!(sp.allowed_seconds().is_finite() && sp.allowed_seconds() > 0.0);

    // 4. RallyCampaign: NaN / -NaN / ±Inf / negative stage times rejected as no-op (zero corruption,
    //    no bogus 1st-place win or WRC points), and poisoned StageParTimes sanitized.
    let season = SeasonData {
        rallies: vec![SeasonRally {
            name: "Test Rally".to_string(),
            setup: SeasonRallySetup {
                rain_chance: 0.0,
                ..SeasonRallySetup::default()
            },
            stages: vec![SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id: 10,
                time_of_day: 0,
                tint_set: 0,
                hour: 9,
                minute: 0,
            }],
        }],
    };
    let catalog = GameCatalog::default();
    let mut par_times = StageParTimes::default();
    par_times.entries.insert(
        10,
        rbr_formats::season::StageParTime {
            stage_id: 10,
            cp1_s: 60.0,
            cp2_s: 120.0,
            finish_s: f32::NAN,
        },
    );
    let ai_roster = AiDriverRoster {
        drivers: vec![AiDriverProfile {
            name: "AI One".to_string(),
            codriver: "Co".to_string(),
            photo_id: 0,
            technique: 80,
            temperament: 0,
            gravel_skill: 80,
            tarmac_skill: 80,
            snow_skill: 80,
            wet_skill: 80,
            speed: 80,
            endurance: 80,
            physical_condition: 80,
            history_string_id: 0,
            nationality: 0,
        }],
        ..AiDriverRoster::default()
    };
    let mut camp = RallyCampaign::from_season_rally(
        &season.rallies[0],
        0,
        1,
        1,
        &catalog,
        &par_times,
        ai_roster,
        "Player",
    );
    assert!(camp.itinerary[0].par_time_s.is_finite() && camp.itinerary[0].par_time_s > 0.0);
    for &(t, p) in &[
        (f32::NAN, 0.0),
        (-f32::NAN, 0.0),
        (f32::NEG_INFINITY, 0.0),
        (f32::INFINITY, 0.0),
        (-10.0, 0.0),
        (100.0, -5.0),
        (f32::MAX, f32::MAX),
    ] {
        camp.record_player_stage_finish(t, p, VehicleDamageState::default(), None);
        assert!(!camp.rally_finished, "invalid ({t}, {p}) must not advance/finish rally");
        let player = camp.standings.iter().find(|e| e.is_player).unwrap();
        assert_eq!(player.total_time_s, 0.0);
        assert_eq!(player.championship_points, 0);
    }
    // Valid finish after rejected calls still succeeds cleanly.
    camp.record_player_stage_finish(180.0, 10.0, VehicleDamageState::default(), None);
    assert!(camp.rally_finished);
    let player = camp.standings.iter().find(|e| e.is_player).unwrap();
    assert_eq!(player.total_time_s, 190.0);
    assert!(camp.standings.iter().all(|e| e.total_time_s.is_finite()));

    // 5. HotseatSession: poisoned rbc_target_s & non-finite/negative runs rejected cleanly.
    let mut hs = HotseatSession::new_rbc(
        "Maps/track-10_O".to_string(),
        "Harwood".to_string(),
        "dry".to_string(),
        "Driver A".to_string(),
        f32::NAN,
    );
    assert!(hs.rbc_target_s.unwrap().is_finite() && hs.rbc_target_s.unwrap() > 0.0);
    let _ = hs.record_active_driver_run(f32::NAN, 0.0);
    let _ = hs.record_active_driver_run(-5.0, 0.0);
    let _ = hs.record_active_driver_run(100.0, f32::INFINITY);
    assert!(!hs.round_complete && hs.active_driver_idx == 0);
    assert_eq!(hs.drivers[0].total_time_s, 0.0);
}

#[test]
fn def_s4_2_stage_a_exact_single_f32_chud_140_parity_and_external_mutation_resync() {
    let dl = straight_driveline(200, 10.0);
    let markers = DlsStageMarkers {
        start_m: 0.0,
        split1_m: Some(600.0),
        split2_m: Some(1200.0),
        finish_m: 1900.0,
        stop_control_m: Some(1950.0),
    };
    let mut sess = StageSession::from_parts(
        "Harwood".to_string(),
        10,
        dl.clone(),
        markers,
        PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        ),
        Vec3::ZERO,
        true,
    );
    sess.set_outside_assistance_rule(OutsideAssistanceRule::DamageRealistic); // +35 s
    let mut veh = VehicleState::default();
    veh.car_origin_phys = Vec3::new(0.0, -20.0, 0.0);
    veh.cog_pos_phys = veh.car_origin_phys;

    // Tick 120 frames (2.0 s) at 60 Hz, trigger Call-for-Help at frame 120 (+35 s charges on 1.0 s crossing),
    // then continue to 18,000 frames (300 s total), mirroring retail single-f32 CHUD+0x140 (`0x0048260d -> 0x00482619`).
    let dt = 1.0f32 / 60.0;
    let mut ref_hud_clock: f32 = 0.0;
    let mut ref_oa_age: f32 = 100.0;
    for frame in 0..18_000usize {
        if frame == 121 {
            assert!(
                sess.trigger_call_for_help().is_some(),
                "CFH must arm at 2.0 s"
            );
            ref_oa_age = 0.0;
        }
        // Standalone retail `0x0048260d -> 0x00576710 -> 0x00573d90` reference loop:
        if ref_oa_age < 8.5 {
            ref_oa_age += dt;
            if (1.0..4.5).contains(&ref_oa_age) && (ref_oa_age - dt) < 1.0 {
                ref_hud_clock += 35.0;
            }
        }
        ref_hud_clock += dt;

        let _ = sess.update(&veh, &CarInputs::default(), dt);
    }
    assert_eq!(
        sess.total_time_s().to_bits(),
        ref_hud_clock.to_bits(),
        "DEF-S4-2 Stage A must match single-f32 CHUD+0x140 bit-for-bit (0 ULP): got {} ({:#010x}) vs ref {} ({:#010x}), split sum would be {}",
        sess.total_time_s(),
        sess.total_time_s().to_bits(),
        ref_hud_clock,
        ref_hud_clock.to_bits(),
        sess.race_time_s + sess.penalties_s
    );
    // Confirm the test actually discriminates against split `race_time_s + penalties_s`!
    assert_ne!(
        (sess.race_time_s + sess.penalties_s).to_bits(),
        ref_hud_clock.to_bits(),
        "split race_time_s + penalties_s must differ from single-f32 CHUD+0x140 at 300 s + 35 s"
    );

    // Direct public field mutation resync check (existing test compatibility):
    let mut s_mut = StageSession::from_parts(
        "Harwood".to_string(),
        10,
        dl.clone(),
        markers,
        PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        ),
        Vec3::ZERO,
        true,
    );
    s_mut.race_time_s = 1792.0;
    s_mut.penalties_s = 10.0;
    assert_eq!(s_mut.total_time_s(), 1802.0);
    let evs = s_mut.update(&veh, &CarInputs::default(), dt);
    assert!(
        evs.iter()
            .any(|e| matches!(e, StageEvent::StageFinished { .. })),
        "direct field mutation past 1800 s must still trigger StageTimeLimit retirement"
    );

    // Stage B (`STAGE-B-S4-2`): drift-free `f64` stage clock stays within <0.1 ms of exact
    // 335.0 s wall-clock (18,000 * 1/60 + 35 s), whereas Stage A matches retail `334.96274 s`.
    let mut sess_b = StageSession::from_parts(
        "Harwood".to_string(),
        10,
        dl,
        markers,
        PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        ),
        Vec3::ZERO,
        true,
    );
    sess_b.set_outside_assistance_rule(OutsideAssistanceRule::DamageRealistic);
    sess_b.set_fidelity_mode(rbr_formats::FidelityMode::StageBEnhanced);
    for frame in 0..18_000usize {
        if frame == 121 {
            assert!(sess_b.trigger_call_for_help().is_some());
        }
        let _ = sess_b.update(&veh, &CarInputs::default(), dt);
    }
    let exact_wall_s = (18_000.0 * f64::from(dt) + 35.0) as f32;
    assert!(
        (sess_b.total_time_s() - exact_wall_s).abs() < 1e-4,
        "STAGE-B-S4-2 f64 clock must match exact wall-clock {exact_wall_s:.5} within 0.1 ms, got {:.5}",
        sess_b.total_time_s()
    );
    assert!(
        (sess_b.total_time_s() - sess.total_time_s()).abs() > 0.02,
        "Stage B f64 clock must diverge cleanly from retail single-f32 drift (~37 ms)"
    );
}
