//! Real-asset integration tests for `rbr-physics` against unpacked RSF stages and 102 NGP 7 cars.

use std::fs;
use std::path::PathBuf;

use glam::Vec3;
use rbr_formats::lbs::LbsFile;
use rbr_formats::vfs::RbrVfs;
use rbr_physics::{
    CarInputs, CarPhysicsConfig, DrivetrainType, StageCollision, StageSurface, SurfaceDatabase,
    SurfaceType, VehicleSim, list_physics_packs, render_to_phys, resolve_physics_for_car,
};

fn game_root() -> Option<PathBuf> {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir
        .parent()?
        .parent()?
        .join("out")
        .join("rbr_game");
    root.is_dir().then_some(root)
}

#[test]
fn load_all_102_custom_and_8_stock_car_physics_packs() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let packs = list_physics_packs(&root);
    assert!(
        packs.len() >= 108,
        "expected >= 108 physics packs (102 custom + 8 stock), got {}",
        packs.len()
    );

    let mut rwd_count = 0usize;
    let mut fwd_count = 0usize;
    let mut awd_count = 0usize;

    for pack in &packs {
        for surface in [StageSurface::Tarmac, StageSurface::Gravel, StageSurface::Snow] {
            let cfg = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, surface)
                .unwrap_or_else(|e| panic!("failed to load {} ({surface:?}): {e}", pack.name));

            assert!(
                (600.0..=2600.0).contains(&cfg.mass),
                "implausible mass {} kg for {}",
                cfg.mass,
                pack.name
            );
            assert!(
                cfg.inertia_diag.min_element() > 100.0 && cfg.inertia_diag.is_finite(),
                "invalid inertia {:?} for {}",
                cfg.inertia_diag,
                pack.name
            );
            let wheelbase = (cfg.wheels[2].hub_xy_vf[1] - cfg.wheels[0].hub_xy_vf[1]).abs();
            assert!(
                (1.5..=3.6).contains(&wheelbase),
                "implausible wheelbase {wheelbase:.3} m for {}",
                pack.name
            );
            let g1 = cfg.drive.total_ratio(2);
            let g_top = cfg
                .drive
                .gear_ratios
                .iter()
                .copied()
                .filter(|&r| r > 0.5)
                .fold(f32::INFINITY, f32::min);
            assert!(
                (5.0..=30.0).contains(&g1),
                "implausible 1st gear total ratio {g1:.2} for {} ({surface:?})",
                pack.name
            );
            assert!(
                (1.8..=12.0).contains(&g_top),
                "implausible top gear total ratio {g_top:.2} for {} ({surface:?})",
                pack.name
            );
            assert!(
                cfg.engine.max_torque_nm >= 100.0 && cfg.engine.rpm_limit >= 4500.0,
                "invalid engine for {}",
                pack.name
            );
        }
        let cfg = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Tarmac)
            .unwrap();
        match cfg.drive.drivetrain {
            DrivetrainType::Fwd => fwd_count += 1,
            DrivetrainType::Rwd => rwd_count += 1,
            DrivetrainType::Awd => awd_count += 1,
        }
    }

    assert!(rwd_count >= 15, "expected >= 15 RWD packs, got {rwd_count}");
    assert!(fwd_count >= 15, "expected >= 15 FWD packs, got {fwd_count}");
    assert!(awd_count >= 50, "expected >= 50 AWD packs, got {awd_count}");

    // Verify car-to-physics resolver matches both custom RSF cars and stock cars.
    let (abarth_name, _) = resolve_physics_for_car(
        &root,
        Some("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"),
        None,
    )
    .expect("resolve Abarth 124");
    assert!(
        abarth_name.to_ascii_lowercase().contains("abarth")
            && abarth_name.contains("124"),
        "expected Fiat 124 Abarth physics pack, got {abarth_name}"
    );
}

fn start_pose_phys_from_lbs(stage_base: &std::path::Path) -> (Vec3, Vec3) {
    let lbs = LbsFile::parse(&fs::read(stage_base.with_extension("lbs")).unwrap()).unwrap();
    if let Some(start) = lbs.start_location {
        // StartLocation is Y-up `(x, y_up, z_horiz)`; convert to physics RH Z-up `(x, z_horiz, y_up)`.
        let pos_phys = render_to_phys(Vec3::from(start.position));
        // Compute forward from driveline near start_location (same as StageLoader).
        let fwd_phys = if lbs.driveline.len() >= 2 {
            let p0 = Vec3::from(lbs.driveline[0].position);
            let mut best_i = 0usize;
            let mut best_d = f32::INFINITY;
            for (i, pt) in lbs.driveline.iter().enumerate() {
                let d = (Vec3::from(pt.position) - pos_phys).length_squared();
                if d < best_d {
                    best_d = d;
                    best_i = i;
                }
            }
            let next_i = (best_i + 1).min(lbs.driveline.len() - 1);
            let prev_i = best_i.saturating_sub(1);
            let tan = Vec3::from(lbs.driveline[next_i].position)
                - Vec3::from(lbs.driveline[prev_i].position);
            if tan.length_squared() > 1e-4 {
                tan.normalize()
            } else {
                (Vec3::from(lbs.driveline[1].position) - p0).normalize_or(Vec3::NEG_Y)
            }
        } else {
            Vec3::NEG_Y
        };
        (pos_phys, fwd_phys)
    } else {
        let p0 = Vec3::from(lbs.driveline[0].position);
        let p1 = Vec3::from(lbs.driveline[1].position);
        (p0, (p1 - p0).normalize_or(Vec3::NEG_Y))
    }
}

#[test]
fn stage_collision_and_vehicle_drive_on_loch_ard_and_kaihuavaara() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load SurfaceDatabase");
    assert!(
        surfaces.material_count() >= 140,
        "expected >= 140 surface materials from physics.lsp, got {}",
        surfaces.material_count()
    );
    assert!(
        surfaces.tyres.len() >= 7,
        "expected 7 tyre compounds from michelin/tyres.lsp, got {}",
        surfaces.tyres.len()
    );

    // 1. Test Loch Ard (RSF gravel stage) + Fiat 124 Abarth Rally RGT (RWD custom NGP 7 pack).
    let loch_base = root.join("Maps/127-Loch Ard/track-127_N");
    let loch_col = StageCollision::load_stage(&loch_base, "dry", "new", surfaces.clone())
        .expect("load Loch Ard collision");
    assert_eq!(loch_col.dominant_surface(), StageSurface::Gravel);

    let (loch_start, loch_fwd) = start_pose_phys_from_lbs(&loch_base);
    let loch_hit = loch_col
        .ground_below(loch_start.x, loch_start.y, loch_start.z)
        .expect("ground hit under Loch Ard start");
    assert!(
        matches!(
            loch_hit.material.surface_type,
            SurfaceType::Gravel | SurfaceType::Dirt | SurfaceType::Tarmac
        ),
        "unexpected road surface at Loch Ard start: {:?}",
        loch_hit.material
    );

    let (abarth_name, abarth_src) =
        resolve_physics_for_car(&root, None, Some("Fiat 124 Abarth Rally RGT (b)")).unwrap();
    let abarth_cfg = CarPhysicsConfig::load(&vfs, abarth_name, &abarth_src, StageSurface::Gravel)
        .expect("load Abarth gravel physics");
    assert_eq!(abarth_cfg.drive.drivetrain, DrivetrainType::Rwd);
    let gravel_tyre = surfaces.tyre_for_surface(StageSurface::Gravel);

    let mut sim = VehicleSim::new(abarth_cfg, gravel_tyre, &loch_col, loch_start, loch_fwd);

    // Phase A: 1.5s static settling with foot brake held.
    let brake_hold = CarInputs {
        brake: 0.8,
        clutch: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    for _ in 0..450 {
        sim.step_fixed(&loch_col, brake_hold, rbr_physics::vehicle::FIXED_DT);
    }
    assert!(sim.state.cog_pos_phys.is_finite());
    assert!(
        sim.state.wheels.iter().all(|w| w.grounded),
        "all 4 wheels should be grounded after settling: {:?}",
        sim.state.wheels.iter().map(|w| w.grounded).collect::<Vec<_>>()
    );
    let total_load: f32 = sim.state.wheels.iter().map(|w| w.normal_load).sum();
    let expected_weight = sim.config.mass * 9.81;
    assert!(
        (total_load - expected_weight).abs() < expected_weight * 0.20,
        "total normal load {total_load:.1} N diverged from weight {expected_weight:.1} N"
    );
    let settled_pos = sim.state.cog_pos_phys;

    // Phase B: 3.5s full-throttle acceleration launch on Loch Ard gravel (RWD traction-limited,
    // staying squarely on the gravel straight before the first embankment bend).
    // On NGP 7.5 1000-RPM-idle cars (`RBR!0x005375b0` + `NGP!0x1004bd83`), a realistic standstill
    // launch revs briefly with clutch depressed (`0.20 s`) before releasing clutch into 1st gear.
    let launch_rev = CarInputs {
        throttle: 1.0,
        clutch: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    let accel = CarInputs {
        throttle: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    let mut peak_speed_kmh = 0.0f32;
    let mut max_gear = 0usize;
    for step in 0..1050 {
        let inp = if step < 90 { launch_rev } else { accel };
        sim.step_fixed(&loch_col, inp, rbr_physics::vehicle::FIXED_DT);
        peak_speed_kmh = peak_speed_kmh.max(sim.state.speed_kmh);
        max_gear = max_gear.max(sim.state.gear_idx);
    }
    let dist_moved = (sim.state.cog_pos_phys - settled_pos).length();
    assert!(
        peak_speed_kmh > 42.0 && peak_speed_kmh < 140.0,
        "expected realistic RWD gravel launch speed (42..140 km/h), got {peak_speed_kmh:.1} km/h"
    );
    assert!(
        dist_moved > 20.0,
        "expected > 20 m forward travel in 3.5 s, got {dist_moved:.1} m"
    );
    assert!(
        max_gear >= 3,
        "expected auto-shift into 2nd gear during launch, stayed in gear_idx={max_gear}"
    );
    assert!(sim.state.cog_pos_phys.is_finite());

    // Phase C: 2.0s hard braking brings speed cleanly down on Loch Ard loose gravel / verge.
    let speed_before_brake = sim.state.speed_kmh;
    for _ in 0..600 {
        sim.step_fixed(&loch_col, brake_hold, rbr_physics::vehicle::FIXED_DT);
    }
    assert!(
        sim.state.speed_kmh < speed_before_brake * 0.45,
        "braking failed to decelerate: before={speed_before_brake:.1} after={:.1} fwd={:.2} grounded={:?}",
        sim.state.speed_kmh,
        sim.state.forward_speed_mps,
        sim.state.wheels.iter().map(|w| w.grounded).collect::<Vec<_>>(),
    );

    // Phase D: AWD rally car (Citroen C3 R5) launches significantly harder than RWD on same gravel.
    let (c3_name, c3_src) =
        resolve_physics_for_car(&root, None, Some("Citroen C3 R5")).unwrap();
    let c3_cfg = CarPhysicsConfig::load(&vfs, c3_name, &c3_src, StageSurface::Gravel)
        .expect("load C3 R5 gravel physics");
    assert_eq!(c3_cfg.drive.drivetrain, DrivetrainType::Awd);
    let mut sim_awd = VehicleSim::new(
        c3_cfg,
        surfaces.tyre_for_surface(StageSurface::Gravel),
        &loch_col,
        loch_start,
        loch_fwd,
    );
    let mut awd_peak_kmh = 0.0f32;
    for _ in 0..1050 {
        sim_awd.step_fixed(&loch_col, accel, rbr_physics::vehicle::FIXED_DT);
        awd_peak_kmh = awd_peak_kmh.max(sim_awd.state.speed_kmh);
    }
    assert!(
        awd_peak_kmh > peak_speed_kmh * 1.25 && awd_peak_kmh > 60.0,
        "expected AWD C3 R5 ({awd_peak_kmh:.1} km/h in 3.5s) to out-accelerate RWD Abarth ({peak_speed_kmh:.1} km/h in 4.5s)"
    );

    // Verify NGP aero downforce loads cleanly on WRC aero cars (`Citroen C3 WRC 2017`).
    let (wrc_name, wrc_src) =
        resolve_physics_for_car(&root, None, Some("Citroen C3 WRC 2017")).unwrap();
    let wrc_cfg = CarPhysicsConfig::load(&vfs, wrc_name, &wrc_src, StageSurface::Tarmac).unwrap();
    assert!(
        wrc_cfg.front_downforce_150kmh >= 1000.0 && wrc_cfg.rear_downforce_150kmh >= 1000.0,
        "expected WRC aero downforce, got ({}, {})",
        wrc_cfg.front_downforce_150kmh,
        wrc_cfg.rear_downforce_150kmh
    );

    // 2. Test Kaihuavaara (vanilla Snow stage) + Citroen Xsara WRC (AWD) + Steering direction check.
    let kai_base = root.join("Maps/track-10_O");
    let kai_col = StageCollision::load_stage(&kai_base, "dry", "new", surfaces.clone())
        .expect("load track-10_O collision");
    assert_eq!(kai_col.dominant_surface(), StageSurface::Snow);
    let (kai_start, kai_fwd) = start_pose_phys_from_lbs(&kai_base);
    let kai_hit = kai_col
        .ground_below(kai_start.x, kai_start.y, kai_start.z)
        .expect("ground hit under Kaihuavaara start");
    assert_eq!(kai_hit.material.surface_type, SurfaceType::Snow);

    let (xsara_name, xsara_src) =
        resolve_physics_for_car(&root, None, Some("Citroen Xsara WRC 2006")).unwrap();
    let xsara_cfg = CarPhysicsConfig::load(&vfs, xsara_name, &xsara_src, StageSurface::Snow)
        .expect("load Xsara snow physics");
    assert_eq!(xsara_cfg.drive.drivetrain, DrivetrainType::Awd);
    let snow_tyre = surfaces.tyre_for_surface(StageSurface::Snow);

    let mut sim_left = VehicleSim::new(
        xsara_cfg.clone(),
        snow_tyre.clone(),
        &kai_col,
        kai_start,
        kai_fwd,
    );
    let mut sim_right = VehicleSim::new(xsara_cfg, snow_tyre, &kai_col, kai_start, kai_fwd);

    // Engage 1st gear explicitly from Neutral spawn before partial-throttle steering check.
    sim_left.powertrain.current_gear = 2;
    sim_left.powertrain.target_gear = 2;
    sim_right.powertrain.current_gear = 2;
    sim_right.powertrain.target_gear = 2;

    // Roll straight for 0.6 s to clear the real `STARTFENCE_COL.KSH` start-gate barrier on the
    // left edge of Kaihuavaara, then steer left (+0.45) vs right (-0.45) under moderate throttle.
    let launch_straight = CarInputs {
        throttle: 0.55,
        auto_shift: true,
        ..CarInputs::default()
    };
    let drive_left = CarInputs {
        throttle: 0.55,
        steer: 0.45,
        auto_shift: true,
        ..CarInputs::default()
    };
    let drive_right = CarInputs {
        throttle: 0.55,
        steer: -0.45,
        auto_shift: true,
        ..CarInputs::default()
    };
    for _ in 0..180 {
        sim_left.step_fixed(&kai_col, launch_straight, rbr_physics::vehicle::FIXED_DT);
        sim_right.step_fixed(&kai_col, launch_straight, rbr_physics::vehicle::FIXED_DT);
    }
    let gate_clear_pos = sim_left.state.cog_pos_phys;
    for _ in 0..540 {
        sim_left.step_fixed(&kai_col, drive_left, rbr_physics::vehicle::FIXED_DT);
        sim_right.step_fixed(&kai_col, drive_right, rbr_physics::vehicle::FIXED_DT);
    }
    let init_left = Vec3::Z.cross(kai_fwd).normalize();
    let lateral_left = (sim_left.state.cog_pos_phys - gate_clear_pos).dot(init_left);
    let lateral_right = (sim_right.state.cog_pos_phys - gate_clear_pos).dot(init_left);
    assert!(
        lateral_left > 1.5 && lateral_right < -1.5,
        "steering direction check failed: lateral_left={lateral_left:.2} m (imp={:.0}, contacts={}, bw={}, broken={}, speed={:.1}), lateral_right={lateral_right:.2} m (imp={:.0}, contacts={}, bw={}, broken={}, speed={:.1})",
        sim_left.state.total_impact_impulse_ns,
        sim_left.state.body_contact_count,
        sim_left.state.brake_wall_active,
        sim_left.state.broken_props_count,
        sim_left.state.speed_kmh,
        sim_right.state.total_impact_impulse_ns,
        sim_right.state.body_contact_count,
        sim_right.state.brake_wall_active,
        sim_right.state.broken_props_count,
        sim_right.state.speed_kmh,
    );
}

#[test]
fn btb_stage_collision_and_drive_on_bareyo() {
    let Some(root) = game_root() else {
        return;
    };
    let bareyo_dir = root.join("RX_CONTENT/Tracks/Bareyo");
    if !rbr_formats::btb::is_btb_stage_dir(&bareyo_dir) {
        return;
    }

    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let col = StageCollision::load_stage(&bareyo_dir, "dry", "new", surfaces.clone())
        .expect("load Bareyo BTB collision");
    assert_eq!(col.dominant_surface(), StageSurface::Tarmac);
    assert!(col.total_triangles() > 50_000);

    let btb = rbr_formats::btb::BtbStage::load_metadata(&bareyo_dir).unwrap();
    let start_pos = render_to_phys(Vec3::from(btb.spawn.position_render));
    let start_fwd = render_to_phys(Vec3::new(
        btb.spawn.yaw_rad.sin(),
        0.0,
        btb.spawn.yaw_rad.cos(),
    ));

    let (pack_name, pack_src) =
        resolve_physics_for_car(&root, Some("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"), None)
            .unwrap();
    let car_cfg =
        CarPhysicsConfig::load(&vfs, &pack_name, &pack_src, StageSurface::Tarmac).unwrap();
    let tyre = surfaces.tyre_for_surface(StageSurface::Tarmac);
    let mut sim = VehicleSim::new(car_cfg, tyre, &col, start_pos, start_fwd);

    // Settle then accelerate for 3 seconds on Bareyo tarmac.
    for _ in 0..120 {
        sim.step_fixed(
            &col,
            CarInputs {
                brake: 0.8,
                clutch: 1.0,
                auto_shift: true,
                ..CarInputs::default()
            },
            rbr_physics::vehicle::FIXED_DT,
        );
    }
    let settled = sim.state.cog_pos_phys;
    for _ in 0..900 {
        sim.step_fixed(
            &col,
            CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..CarInputs::default()
            },
            rbr_physics::vehicle::FIXED_DT,
        );
    }
    let dist = (sim.state.cog_pos_phys - settled).length();
    let grounded = sim.state.wheels.iter().filter(|w| w.grounded).count();
    assert!(
        dist > 15.0 && sim.state.speed_kmh > 30.0 && grounded >= 3,
        "Bareyo drive check failed: dist={dist:.1}m speed={:.1} km/h grounded={grounded}/4",
        sim.state.speed_kmh
    );
}

#[test]
fn ngp75_dll_materials_exact_rev779_values() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load SurfaceDatabase");
    assert_eq!(
        surfaces.ngp_material_count(),
        144,
        "expected exact 144 NGP 7.5 rev 779 surface materials extracted from Plugins/NGP.dll"
    );

    let tarmac_dry = surfaces.material(37);
    assert!(tarmac_dry.from_ngp_dll);
    assert!((tarmac_dry.grip_static - 1.30).abs() < 1e-4, "id 37 myStatic={}", tarmac_dry.grip_static);
    assert!((tarmac_dry.grip_kinetic - 1.04).abs() < 1e-4, "id 37 myKinetic={}", tarmac_dry.grip_kinetic);
    assert!((tarmac_dry.rolling_resistance - 0.04).abs() < 1e-4);
    assert_eq!(tarmac_dry.soil_thickness, 0.0);

    let tarmac_wet = surfaces.material(39);
    assert!(tarmac_wet.from_ngp_dll);
    assert!((tarmac_wet.grip_static - 1.105).abs() < 1e-3);
    assert!((tarmac_wet.wetness - 1.0).abs() < 1e-4);

    let gravel = surfaces.material(17);
    assert!(gravel.from_ngp_dll);
    assert!((gravel.grip_static - 0.90).abs() < 1e-4);
    assert!((gravel.grip_kinetic - 0.756).abs() < 1e-4);
    assert!((gravel.grip_static_soil - 0.855).abs() < 1e-4);
    assert!((gravel.sink_factor - 2.0e-7).abs() < 1e-9);
    assert!((gravel.soil_thickness - 0.009).abs() < 1e-4);
    assert!((gravel.soil_density - 1300.0).abs() < 1.0);

    let snow = surfaces.material(101);
    assert!(snow.from_ngp_dll);
    assert!((snow.grip_static - 0.86).abs() < 1e-4);
    assert!((snow.grip_kinetic - 0.7525).abs() < 1e-4);
    assert!((snow.soil_thickness - 0.013).abs() < 1e-4);
    assert!((snow.soil_density - 1100.0).abs() < 1.0);
}

#[test]
fn strut_3d_kinematics_symmetric_and_ackermann_across_all_cars() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let packs = list_physics_packs(&root);
    let mut checked = 0usize;
    let mut symmetric_failures = Vec::new();
    for pack in &packs {
        let Ok(cfg) = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Gravel) else {
            continue;
        };
        if !cfg.wheels.iter().all(|w| w.strut.valid) {
            continue;
        }
        checked += 1;
        let t_f = 0.5 * (cfg.wheels[0].inner_bump_pos + cfg.wheels[0].outer_droop_pos);
        let t_r = 0.5 * (cfg.wheels[2].inner_bump_pos + cfg.wheels[2].outer_droop_pos);
        let lf0 = cfg.wheels[0].strut.solve(t_f, 0.0);
        let rf0 = cfg.wheels[1].strut.solve(t_f, 0.0);
        let lb0 = cfg.wheels[2].strut.solve(t_r, 0.0);
        let rb0 = cfg.wheels[3].strut.solve(t_r, 0.0);

        let f_toe_asym = (lf0.steer_angle_rad + rf0.steer_angle_rad).to_degrees().abs();
        let r_toe_asym = (lb0.steer_angle_rad + rb0.steer_angle_rad).to_degrees().abs();
        let f_cam_asym = (lf0.camber_rad - rf0.camber_rad).to_degrees().abs();
        let r_cam_asym = (lb0.camber_rad - rb0.camber_rad).to_degrees().abs();

        let rack_left = cfg.rack_sign_for_left * cfg.max_steering_lock * cfg.steering_rack_ratio.abs();
        let lf_l = cfg.wheels[0].strut.solve(t_f, rack_left);
        let rf_l = cfg.wheels[1].strut.solve(t_f, rack_left);

        if f_toe_asym > 1.5
            || r_toe_asym > 1.5
            || f_cam_asym > 1.0
            || r_cam_asym > 1.0
            || lf_l.steer_angle_rad.to_degrees() < 12.0
            || rf_l.steer_angle_rad.to_degrees() < 12.0
        {
            symmetric_failures.push(format!(
                "{}: f_toe_asym={:.2}deg r_toe_asym={:.2}deg f_cam=({:.2},{:.2}) r_cam=({:.2},{:.2}) full_left=({:.2},{:.2})deg",
                pack.name,
                f_toe_asym,
                r_toe_asym,
                lf0.camber_rad.to_degrees(),
                rf0.camber_rad.to_degrees(),
                lb0.camber_rad.to_degrees(),
                rb0.camber_rad.to_degrees(),
                lf_l.steer_angle_rad.to_degrees(),
                rf_l.steer_angle_rad.to_degrees(),
            ));
        }
    }
    assert!(checked >= 90, "expected >= 90 cars with full 3D strut kinematics, got {checked}");
    assert!(
        symmetric_failures.is_empty(),
        "3D strut kinematics symmetry/steering failures ({}/{}):\n{}",
        symmetric_failures.len(),
        checked,
        symmetric_failures.iter().take(15).cloned().collect::<Vec<_>>().join("\n")
    );
}

#[test]
fn discriminating_ngp_tyre_braking_cornering_and_sat_across_surfaces() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load SurfaceDatabase");
    let (car_name, car_src) =
        resolve_physics_for_car(&root, None, Some("Abarth Grande Punto S2000")).unwrap();

    let run_surface_suite = |surface_id: u8, stage_surf: StageSurface| -> (f32, f32, f32, f32, f32) {
        let cfg = CarPhysicsConfig::load(&vfs, &car_name, &car_src, stage_surf).unwrap();
        let tyre = surfaces.tyre_for_surface(stage_surf);
        let stage = rbr_physics::flat_test_stage_with_surfaces(surface_id, surfaces.clone());

        // 1. Static settling stability check (zero low-speed chatter).
        let mut sim = VehicleSim::new(cfg.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
        let hold = CarInputs {
            brake: 0.5,
            auto_shift: true,
            ..CarInputs::default()
        };
        for _ in 0..600 {
            sim.step_fixed(&stage, hold, rbr_physics::vehicle::FIXED_DT);
        }
        let settled_speed = sim.state.linear_vel_phys.length();
        assert!(
            settled_speed < 0.05,
            "{stage_surf:?} parked car drifted/jittered at {settled_speed:.4} m/s"
        );

        // 2. Hard braking from 25 m/s (90 km/h) -> measure average deceleration (g) & stopping distance (m).
        sim.state.linear_vel_phys = Vec3::new(0.0, -25.0, 0.0);
        for (i, w) in sim.state.wheels.iter_mut().enumerate() {
            w.angular_velocity = 25.0 / sim.config.wheels[i].radius;
        }
        let start_y = sim.state.cog_pos_phys.y;
        let brake_in = CarInputs {
            brake: 1.0,
            clutch: 1.0,
            auto_shift: false,
            ..CarInputs::default()
        };
        let mut t_stop = 0.0f32;
        for step in 1..=2400 {
            sim.step_fixed(&stage, brake_in, rbr_physics::vehicle::FIXED_DT);
            if sim.state.forward_speed_mps <= 0.5 {
                t_stop = step as f32 * rbr_physics::vehicle::FIXED_DT;
                break;
            }
        }
        let stop_dist = (start_y - sim.state.cog_pos_phys.y).abs();
        let avg_decel_g = if t_stop > 0.1 {
            (24.5 / t_stop) / 9.81
        } else {
            0.0
        };

        // 3. Steady-state cornering skidpad at ~20 m/s -> measure peak lateral g, self-aligning torque M_z, and soil sinkage.
        let mut sim_turn = VehicleSim::new(cfg, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
        for _ in 0..180 {
            sim_turn.step_fixed(&stage, hold, rbr_physics::vehicle::FIXED_DT);
        }
        sim_turn.state.linear_vel_phys = Vec3::new(0.0, -22.0, 0.0);
        for (i, w) in sim_turn.state.wheels.iter_mut().enumerate() {
            w.angular_velocity = 22.0 / sim_turn.config.wheels[i].radius;
        }
        let turn_in = CarInputs {
            throttle: 0.45,
            steer: 0.55, // turn left
            auto_shift: true,
            ..CarInputs::default()
        };
        let mut peak_lat_g = 0.0f32;
        let mut peak_sat_mz = 0.0f32;
        let mut max_sink = 0.0f32;
        let mut prev_v = sim_turn.state.linear_vel_phys;
        for step in 0..450 {
            sim_turn.step_fixed(&stage, turn_in, rbr_physics::vehicle::FIXED_DT);
            if step > 40 {
                let dv = (sim_turn.state.linear_vel_phys - prev_v) / rbr_physics::vehicle::FIXED_DT;
                let left_vec = sim_turn.state.orientation_phys * Vec3::X;
                let lat_g = dv.dot(left_vec).abs() / 9.81;
                if lat_g < 3.0 {
                    peak_lat_g = peak_lat_g.max(lat_g);
                }
                peak_sat_mz = peak_sat_mz.max(sim_turn.state.front_aligning_torque_mz().abs());
                for w in &sim_turn.state.wheels {
                    max_sink = max_sink.max(w.sink_depth_m);
                }
            }
            prev_v = sim_turn.state.linear_vel_phys;
        }
        eprintln!(
            "NGP 7.5 [{stage_surf:?} id={surface_id}]: 90->0 stop={stop_dist:.1}m ({avg_decel_g:.2}g), peak_lat={peak_lat_g:.2}g, SAT_Mz={peak_sat_mz:.1} Nm, sink={:.1} mm",
            max_sink * 1000.0
        );
        (avg_decel_g, stop_dist, peak_lat_g, peak_sat_mz, max_sink)
    };

    let (tarmac_g_brk, tarmac_dist, tarmac_lat, tarmac_mz, tarmac_sink) =
        run_surface_suite(37, StageSurface::Tarmac);
    let (gravel_g_brk, gravel_dist, gravel_lat, gravel_mz, gravel_sink) =
        run_surface_suite(17, StageSurface::Gravel);
    let (snow_g_brk, snow_dist, snow_lat, snow_mz, snow_sink) =
        run_surface_suite(101, StageSurface::Snow);
    let (wet_gravel_g_brk, wet_gravel_dist, wet_gravel_lat, wet_gravel_mz, wet_gravel_sink) =
        run_surface_suite(19, StageSurface::Gravel);

    // Discriminating physical ordering across NGP 7.5 rev 779 surfaces:
    // Dry Tarmac (37) > Dry Gravel (17) > Compacted Snow (101) > Wet Gravel (19) in braking & stopping distance,
    // and Dry Tarmac > Dry Gravel > Compacted Snow & Wet Gravel in lateral cornering g!
    assert!(
        tarmac_g_brk > gravel_g_brk && gravel_g_brk > snow_g_brk && snow_g_brk > wet_gravel_g_brk,
        "expected braking decel tarmac ({tarmac_g_brk:.2}g) > gravel ({gravel_g_brk:.2}g) > snow ({snow_g_brk:.2}g) > wet gravel ({wet_gravel_g_brk:.2}g)"
    );
    assert!(
        tarmac_dist < gravel_dist && gravel_dist < snow_dist && snow_dist < wet_gravel_dist,
        "expected stopping dist tarmac ({tarmac_dist:.1}m) < gravel ({gravel_dist:.1}m) < snow ({snow_dist:.1}m) < wet gravel ({wet_gravel_dist:.1}m)"
    );
    assert!(
        tarmac_lat > gravel_lat && gravel_lat > snow_lat && gravel_lat > wet_gravel_lat,
        "expected lateral g tarmac ({tarmac_lat:.2}g) > gravel ({gravel_lat:.2}g) > snow ({snow_lat:.2}g) & wet gravel ({wet_gravel_lat:.2}g)"
    );
    assert!(tarmac_g_brk > 0.95 && tarmac_g_brk < 1.60, "tarmac decel out of rally range: {tarmac_g_brk:.2}g");
    assert!(gravel_g_brk > 0.55 && gravel_g_brk < 1.05, "gravel decel out of rally range: {gravel_g_brk:.2}g");
    assert!(snow_g_brk > 0.50 && snow_g_brk < 1.00, "studded snow decel out of rally range: {snow_g_brk:.2}g");
    assert!(wet_gravel_g_brk > 0.35 && wet_gravel_g_brk < 0.75, "wet gravel decel out of rally range: {wet_gravel_g_brk:.2}g");
    assert!(
        tarmac_mz > 15.0 && gravel_mz > 8.0 && snow_mz > 5.0 && wet_gravel_mz > 5.0,
        "expected nonzero self-aligning torque Mz across all surfaces"
    );
    assert_eq!(tarmac_sink, 0.0, "solid tarmac should have zero soil sinkage");
    assert!(
        gravel_sink > 0.002 && snow_sink > 0.002 && wet_gravel_sink > 0.002,
        "gravel ({gravel_sink}), snow ({snow_sink}), and wet gravel ({wet_gravel_sink}) should sink into loose soil"
    );
}

#[test]
fn ngp_camber_soil_blend_rolling_resistance_and_trail_braking_sat_invariants() {
    use rbr_physics::{
        SurfaceMaterial, TyreCompound, TyreDynamicState, TyreStepInput, ngp_inclination_grip_scale,
        step_tyre_forces,
    };

    // 1. NGP inclination grip curve exact knots (`-10..+10 deg`).
    assert!((ngp_inclination_grip_scale(0.0).0 - 1.0).abs() < 1e-6);
    assert!((ngp_inclination_grip_scale(-5.0).0 - 1.05).abs() < 1e-6);
    assert!((ngp_inclination_grip_scale(-10.0).0 - 1.05).abs() < 1e-6);
    assert!((ngp_inclination_grip_scale(5.0).0 - 0.95).abs() < 1e-6);
    assert!((ngp_inclination_grip_scale(10.0).0 - 0.8875).abs() < 1e-5);

    let tarmac = SurfaceMaterial::synthetic_tarmac();
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let r = tyre.outer_radius();

    // 2. Negative camber (-4 deg) beats positive camber (+4 deg) in steady cornering lateral force.
    let eval_corner = |inc_deg: f32, v_lat: f32, brake_nm: f32| {
        let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
        let inc_sin = inc_deg.to_radians().sin();
        let mut omega = 20.0 / r;
        let mut out = rbr_physics::TyreForces::default();
        for _ in 0..120 {
            out = step_tyre_forces(
                &TyreStepInput {
                    tyre: &tyre,
                    surface: &tarmac,
                    normal_load_n: 4_000.0,
                    v_long: 20.0,
                    v_lat,
                    wheel_omega: omega,
                    spin_angle: 0.0,
                    spin_inertia: 1.5,
                    drive_torque_nm: 0.0,
                    brake_torque_max_nm: brake_nm,
                    radius: r,
                    pressure_pa: 200_000.0,
                    ambient_temp_k: 293.15,
                    weather_wetness: 0.0,
                    tyre_heat_scale: 1.0,
                    camber_sin_left: 0.0,
                    inclination_sin_outward: inc_sin,
                    dt: rbr_physics::vehicle::FIXED_DT,
                },
                &mut st,
            );
            omega = out.next_wheel_omega;
        }
        out
    };
    let lat_neg_cam = eval_corner(-4.0, -3.5, 0.0).force_lat;
    let lat_pos_cam = eval_corner(4.0, -3.5, 0.0).force_lat;
    assert!(
        lat_neg_cam > lat_pos_cam * 1.05,
        "NGP negative camber (-4deg: {lat_neg_cam:.1} N) should significantly beat positive (+4deg: {lat_pos_cam:.1} N)"
    );

    // 3. Mechanical rolling resistance must NOT jump during a 10° drift (`0x1005bcd0` is thermal-only).
    let rr_straight = eval_corner(0.0, 0.0, 0.0).rolling_resistance.abs();
    let rr_drift = eval_corner(0.0, -3.5, 0.0).rolling_resistance.abs();
    assert!(
        rr_straight > 15.0 && rr_straight < 65.0 && (rr_drift - rr_straight).abs() < 3.0,
        "rolling resistance must stay physical during drift: straight={rr_straight:.1} N, drift={rr_drift:.1} N"
    );

    // 4. Trail-braking SAT sign: when steering left (F_lat > 0, Mz < 0 centering), braking (F_long < 0)
    // shifts the contact-patch deflection moment in the +normal direction, reducing centering |Mz|.
    let free_roll = eval_corner(0.0, -1.6, 0.0);
    let trail_brake = eval_corner(0.0, -1.6, 650.0);
    assert!(
        free_roll.force_lat > 1000.0 && free_roll.aligning_torque_mz < -5.0,
        "free-rolling left steer should produce negative centering Mz: {:?}",
        free_roll
    );
    assert!(
        trail_brake.force_long < -1000.0 && trail_brake.aligning_torque_mz > free_roll.aligning_torque_mz,
        "trail-braking should reduce centering |Mz| (more positive Mz): free={:.2} Nm, brake={:.2} Nm",
        free_roll.aligning_torque_mz,
        trail_brake.aligning_torque_mz
    );

    // 5. Loose-soil sinkage blend (`0x005351a0`): shallow 9 mm gravel punches through to firmer
    // hard base (`grip_static = 0.90`), while deep 50 mm loose gravel floats partly on softer soil (`0.72`).
    let gravel_tyre = TyreCompound::default_for(StageSurface::Gravel);
    let mut shallow = SurfaceMaterial::synthetic_gravel();
    shallow.soil_thickness = 0.009;
    shallow.grip_static = 0.90;
    shallow.grip_static_soil = 0.72;
    let mut deep = shallow.clone();
    deep.soil_thickness = 0.060;
    let f_shallow = rbr_physics::evaluate_tyre_forces(&gravel_tyre, &shallow, 4_000.0, 15.0, -3.5, 15.0 / r, r);
    let f_deep = rbr_physics::evaluate_tyre_forces(&gravel_tyre, &deep, 4_000.0, 15.0, -3.5, 15.0 / r, r);
    assert!(
        f_shallow.effective_mu > f_deep.effective_mu + 0.08,
        "punched-through shallow gravel ({:.3}) should grip stronger than floating deep gravel ({:.3})",
        f_shallow.effective_mu,
        f_deep.effective_mu
    );
}

fn load_named_pack(name_substr: &str, surface: StageSurface) -> Option<CarPhysicsConfig> {
    let root = game_root()?;
    let vfs = RbrVfs::open_game_root(&root).ok()?;
    let packs = list_physics_packs(&root);
    let pack = packs
        .iter()
        .find(|p| p.name.to_ascii_lowercase().contains(&name_substr.to_ascii_lowercase()))?;
    CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, surface).ok()
}

#[test]
fn ngp_turbo_spool_als_and_na_response() {
    let Some(mut wrc_als) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Gravel) else {
        return;
    };
    let Some(s2000_na) = load_named_pack("Abarth Grande Punto S2000", StageSurface::Gravel) else {
        return;
    };

    assert!(
        wrc_als.engine.is_turbo && wrc_als.engine.als_enabled,
        "Citroen C3 WRC 2017 must parse as turbo + ALS enabled (got turbo={}, als={})",
        wrc_als.engine.is_turbo,
        wrc_als.engine.als_enabled
    );
    assert!(
        !s2000_na.engine.is_turbo && !s2000_na.engine.als_enabled,
        "Abarth Grande Punto S2000 must parse as naturally aspirated without ALS"
    );

    let dt = rbr_physics::vehicle::FIXED_DT;
    let test_omega = 4_200.0 * rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM;
    let wheel_w = test_omega / wrc_als.drive.total_ratio(4).max(1.0);

    // 1. Turbo spool lag under WOT vs instant NA response.
    let mut pt_turbo = rbr_physics::PowertrainState::new(&wrc_als);
    pt_turbo.current_gear = 4;
    pt_turbo.target_gear = 4;
    pt_turbo.engine_omega = test_omega;
    pt_turbo.turbo_spool = 0.05;
    let mut dmg_turbo = rbr_physics::VehicleDamageState::default();

    let mut early_tq = 0.0f32;
    let mut late_tq = 0.0f32;
    for step in 0..240 {
        pt_turbo.engine_omega = test_omega;
        let out = rbr_physics::step_powertrain(
            &wrc_als,
            &mut pt_turbo,
            &mut dmg_turbo,
            rbr_physics::PowertrainStepInput {
                wheel_omega: [wheel_w; 4],
                car_speed_mps: 25.0,
                altitude_m: 0.0,
                throttle: 1.0,
                brake: 0.0,
                handbrake: 0.0,
                clutch: 0.0,
                auto_clutch: true,
                dt,
                ..rbr_physics::PowertrainStepInput::default()
            },
        );
        if step == 10 {
            early_tq = out.engine_torque_nm;
        }
        if step == 239 {
            late_tq = out.engine_torque_nm;
        }
    }
    // Exact `NGP.dll!0x1004bcf7`: when `EngineType_NGP & 8 != 0` (all 102 shipped NGP packs),
    // `Tq_xx_NGP` already incorporates full turbo torque without an extra `boost_mult`, while
    // `step_turbocharger` continues spooling `boost_bar` / `turbo_spool` for telemetry/audio/ALS.
    assert!(
        (late_tq - early_tq).abs() < 1.0 && early_tq > 350.0 && pt_turbo.boost_bar > 0.8,
        "NGP bit-3 turbo WOT must deliver direct Tq_xx_NGP torque without boost_mult lag while spooling boost ({early_tq:.1} Nm -> {late_tq:.1} Nm, boost={:.2} bar)",
        pt_turbo.boost_bar
    );

    // NA car delivers immediate steady torque with zero boost.
    let mut pt_na = rbr_physics::PowertrainState::new(&s2000_na);
    pt_na.current_gear = 4;
    pt_na.target_gear = 4;
    let mut dmg_na = rbr_physics::VehicleDamageState::default();
    let na_w = test_omega / s2000_na.drive.total_ratio(4).max(1.0);
    let mut na_early = 0.0f32;
    let mut na_late = 0.0f32;
    for step in 0..180 {
        pt_na.engine_omega = test_omega;
        let out = rbr_physics::step_powertrain(
            &s2000_na,
            &mut pt_na,
            &mut dmg_na,
            rbr_physics::PowertrainStepInput {
                wheel_omega: [na_w; 4],
                car_speed_mps: 25.0,
                altitude_m: 0.0,
                throttle: 1.0,
                brake: 0.0,
                handbrake: 0.0,
                clutch: 0.0,
                auto_clutch: true,
                dt,
                ..rbr_physics::PowertrainStepInput::default()
            },
        );
        if step == 10 {
            na_early = out.engine_torque_nm;
        }
        if step == 179 {
            na_late = out.engine_torque_nm;
        }
    }
    assert!(
        (na_late - na_early).abs() < 2.0 && pt_na.boost_bar == 0.0 && pt_na.turbo_spool == 0.0,
        "NA engine must deliver immediate torque without boost lag (early={na_early:.1}, late={na_late:.1})"
    );

    // 2. Off-throttle lift response (`RBR!0x0050e470`/`0x0051845e`/`0x0050e520` + `0x00517d30`):
    //    retail/NGP ALS injects unburned exhaust fuel above `(3500 + 0.4 * 4500) * rpm_limit / 8000`
    //    driving stochastic backfire pops (`[state+0x3c]`) while the BOV vents intake pressure.
    let mut pt_no_als = pt_turbo;
    wrc_als.engine.als_enabled = false;
    let mut wrc_with_als = wrc_als.clone();
    wrc_with_als.engine.als_enabled = true;
    let mut dmg_a = rbr_physics::VehicleDamageState::default();
    let mut dmg_b = rbr_physics::VehicleDamageState::default();
    let boost_at_lift = pt_turbo.boost_bar;
    let lift_omega = 6_200.0 * rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM;
    let lift_wheel_w = lift_omega / wrc_als.drive.total_ratio(4).max(1.0);
    let mut als_pops = 0u32;
    let mut no_als_pops = 0u32;
    let mut peak_bov = 0.0f32;
    for _ in 0..180 {
        pt_turbo.engine_omega = lift_omega;
        pt_no_als.engine_omega = lift_omega;
        let inp = rbr_physics::PowertrainStepInput {
            wheel_omega: [lift_wheel_w; 4],
            car_speed_mps: 25.0,
            altitude_m: 0.0,
            throttle: 0.0,
            brake: 0.0,
            handbrake: 0.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..rbr_physics::PowertrainStepInput::default()
        };
        let _ = rbr_physics::step_powertrain(&wrc_with_als, &mut pt_turbo, &mut dmg_a, inp);
        let _ = rbr_physics::step_powertrain(&wrc_als, &mut pt_no_als, &mut dmg_b, inp);
        if pt_turbo.als_backfire_active {
            als_pops += 1;
        }
        if pt_no_als.als_backfire_active {
            no_als_pops += 1;
        }
        peak_bov = peak_bov.max(pt_turbo.turbo_bov_flow);
    }
    assert!(
        peak_bov > 0.20 && pt_turbo.boost_bar < boost_at_lift * 0.35,
        "throttle lift must trigger BOV discharge (peak_bov={peak_bov:.3} kg/s) and vent boost ({boost_at_lift:.2} -> {:.2} bar)",
        pt_turbo.boost_bar
    );
    assert!(
        als_pops > no_als_pops,
        "retail ALS must produce exhaust backfire pops on throttle lift (als_pops={als_pops}, no_als_pops={no_als_pops})"
    );
}

#[test]
fn ngp_active_vcu_diff_maps_torque_split_and_handbrake_release() {
    let Some(wrc) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Gravel) else {
        return;
    };

    assert_eq!(wrc.drive.drivetrain, DrivetrainType::Awd);
    assert_eq!(wrc.drive.center_diff.kind, rbr_physics::DiffType::Active);
    assert!(
        (wrc.drive.center_torque_split_rear - 0.60).abs() < 0.02,
        "Citroen C3 WRC 2017 TorqueSplit_NGP must parse as 60% rear (got {:.3})",
        wrc.drive.center_torque_split_rear
    );
    assert!(
        wrc.drive.center_diff.lf_active_map.is_some(),
        "Citroen C3 WRC 2017 must parse LFCenterDiff left-foot-brake active map"
    );

    let dt = rbr_physics::vehicle::FIXED_DT;
    let ratio = wrc.drive.total_ratio(3);
    let wheel_w = 45.0f32;
    let mut pt = rbr_physics::PowertrainState::new(&wrc);
    pt.current_gear = 3;
    pt.target_gear = 3;
    pt.engine_omega = wheel_w * ratio;
    pt.turbo_spool = 0.9;
    let mut dmg = rbr_physics::VehicleDamageState::default();

    // 1. Equal wheel speeds: exact 40% front / 60% rear torque split (`NGP!0x10045920`).
    let out_wot = rbr_physics::step_powertrain(
        &wrc,
        &mut pt,
        &mut dmg,
        rbr_physics::PowertrainStepInput {
            wheel_omega: [wheel_w; 4],
            car_speed_mps: 18.0,
            altitude_m: 0.0,
            throttle: 1.0,
            brake: 0.0,
            handbrake: 0.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..rbr_physics::PowertrainStepInput::default()
        },
    );
    let front_sum = out_wot.wheel_drive_torque[0] + out_wot.wheel_drive_torque[1];
    let rear_sum = out_wot.wheel_drive_torque[2] + out_wot.wheel_drive_torque[3];
    let rear_frac = rear_sum / (front_sum + rear_sum).max(1.0);
    assert!(
        (rear_frac - 0.60).abs() < 0.02,
        "AWD torque split must deliver 60% to rear axle (front={front_sum:.1}, rear={rear_sum:.1}, frac={rear_frac:.3})"
    );
    let wot_center_lock = pt.center_diff_lock_nm;
    assert!(
        wot_center_lock > 50.0,
        "active center VCU map must produce positive locking torque under WOT (got {wot_center_lock:.1} Nm)"
    );

    // 2. Left-foot braking switches center map to `LFCenterDiff*` (`RBR!0x005376e0`).
    pt.engine_omega = wheel_w * ratio;
    let _ = rbr_physics::step_powertrain(
        &wrc,
        &mut pt,
        &mut dmg,
        rbr_physics::PowertrainStepInput {
            wheel_omega: [wheel_w; 4],
            car_speed_mps: 18.0,
            altitude_m: 0.0,
            throttle: 0.6,
            brake: 0.8,
            handbrake: 0.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..rbr_physics::PowertrainStepInput::default()
        },
    );
    let lfb_center_lock = pt.center_diff_lock_nm;
    assert!(
        lfb_center_lock > 0.0 && (lfb_center_lock - wot_center_lock).abs() > 1.0,
        "LFB map lock ({lfb_center_lock:.1} Nm) should differ cleanly from WOT center lock ({wot_center_lock:.1} Nm)"
    );

    // 3. Handbrake above `CenterDiffHandbrakeRelease` opens ONLY the center differential
    //    (`NGP!0x10049572..0x1004958b`): zeros center lock while keeping `(1 - split) / split`
    //    front/rear open-diff torque split (no 2x front torque surge).
    pt.engine_omega = wheel_w * ratio;
    let out_hb = rbr_physics::step_powertrain(
        &wrc,
        &mut pt,
        &mut dmg,
        rbr_physics::PowertrainStepInput {
            wheel_omega: [wheel_w, wheel_w, 5.0, 5.0],
            car_speed_mps: 18.0,
            altitude_m: 0.0,
            throttle: 0.8,
            brake: 0.0,
            handbrake: 1.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..rbr_physics::PowertrainStepInput::default()
        },
    );
    assert_eq!(pt.center_diff_lock_nm, 0.0, "handbrake must release center diff lock");
    let hb_front = out_hb.wheel_drive_torque[0] + out_hb.wheel_drive_torque[1];
    let hb_rear = out_hb.wheel_drive_torque[2] + out_hb.wheel_drive_torque[3];
    let hb_rear_frac = hb_rear / (hb_front + hb_rear).max(1.0);
    assert!(
        hb_front > 100.0 && hb_rear > 100.0 && (hb_rear_frac - wrc.drive.center_torque_split_rear).abs() < 0.01,
        "handbrake center release must open center diff preserving {:.2} rear split (front={hb_front:.1}, rear={hb_rear:.1}, frac={hb_rear_frac:.3})",
        wrc.drive.center_torque_split_rear
    );

    // 4. Spool center diff with handbrake below release threshold transfers 50% of rear handbrake
    //    torque to front axle (`NGP!0x10046930`).
    let mut spool_car = wrc.clone();
    spool_car.drive.center_diff.kind = rbr_physics::DiffType::Spool;
    spool_car.drive.center_diff_handbrake_release = 0.80;
    let mut pt_spool = rbr_physics::PowertrainState::new(&spool_car);
    let brk_spool = rbr_physics::step_brakes_and_thermal(
        &spool_car,
        &mut pt_spool,
        [40.0; 4],
        15.0,
        293.15,
        0.0,
        0.50,
        dt,
    );
    assert!(
        brk_spool[0] > 100.0 && (brk_spool[0] - brk_spool[2]).abs() < 20.0,
        "Spool center diff with handbrake <= release must split handbrake 50/50 front/rear (got {brk_spool:?})"
    );
}

#[test]
fn ngp_two_layer_brake_thermal_fade_wear_and_cooling() {
    let Some(wrc) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Tarmac) else {
        return;
    };
    let bf = &wrc.drive.brake_fade;
    assert!(
        bf.temp_low_k < bf.temp_mid_k && bf.temp_mid_k < bf.temp_high_k,
        "brake temperature knots must be strictly ordered: {:?}",
        bf
    );

    // 1. Exact COF curve shape: cold < peak(mid) > faded(high) > worn.
    let cof_cold = rbr_physics::evaluate_brake_temp_cof(bf, bf.temp_low_k, 0.0);
    let cof_peak = rbr_physics::evaluate_brake_temp_cof(bf, bf.temp_mid_k, 0.0);
    let cof_hot = rbr_physics::evaluate_brake_temp_cof(bf, bf.temp_high_k + 50.0, 0.0);
    let cof_worn = rbr_physics::evaluate_brake_temp_cof(bf, bf.temp_mid_k, bf.wear_limit + 1.0);
    assert!(
        cof_cold < cof_peak && cof_hot < cof_peak && cof_worn < cof_peak,
        "expected cold ({cof_cold:.3}) < peak ({cof_peak:.3}) > hot ({cof_hot:.3}) & worn ({cof_worn:.3})"
    );

    // 2. Sustained heavy braking heats surface above core, accumulates wear, and triggers real fade.
    let dt = rbr_physics::vehicle::FIXED_DT;
    let mut pt = rbr_physics::PowertrainState::new(&wrc);
    let init_surf = pt.brake_surf_temp_k[0];
    let init_core = pt.brake_core_temp_k[0];

    let mut peak_torque = 0.0f32;
    let mut faded_torque = 0.0f32;
    for step in 0..1_800 {
        let brk = rbr_physics::step_brakes_and_thermal(
            &wrc,
            &mut pt,
            [115.0; 4],
            38.0,
            293.15,
            1.0,
            0.0,
            dt,
        );
        if step == 5 {
            peak_torque = brk[0];
        }
        if step == 1_799 {
            faded_torque = brk[0];
        }
    }
    let hot_surf = pt.brake_surf_temp_k[0];
    let hot_core = pt.brake_core_temp_k[0];
    assert!(
        hot_surf > init_surf + 200.0 && hot_surf > hot_core && hot_core > init_core + 3.0,
        "heavy braking must heat rotor surface ({hot_surf:.1} K) above core ({hot_core:.1} K) from init ({init_surf:.1} K)"
    );
    assert!(
        pt.brake_wear[0] > 0.0,
        "heavy braking must accumulate positive pad wear"
    );
    assert!(
        faded_torque < peak_torque * 0.90,
        "overheated brakes ({hot_surf:.1} K) must fade braking torque ({peak_torque:.1} Nm -> {faded_torque:.1} Nm)"
    );

    // 3. Releasing brakes at speed cools surface via v^0.78 convection + radiation faster than core.
    for _ in 0..1_200 {
        let _ = rbr_physics::step_brakes_and_thermal(
            &wrc,
            &mut pt,
            [110.0; 4],
            36.0,
            293.15,
            0.0,
            0.0,
            dt,
        );
    }
    assert!(
        pt.brake_surf_temp_k[0] < hot_surf - 80.0,
        "airflow cooling must substantially drop rotor surface temp ({hot_surf:.1} K -> {:.1} K)",
        pt.brake_surf_temp_k[0]
    );
}

#[test]
fn ngp_dogbox_shift_actuator_torque_cut_cooling_damage_and_tyre_thermal() {
    let Some(wrc) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Tarmac) else {
        return;
    };
    let stage = rbr_physics::flat_test_stage(1);
    let tyre = rbr_physics::TyreCompound::default_for(StageSurface::Tarmac);
    let dt = rbr_physics::vehicle::FIXED_DT;

    // 1. Dog-box shift actuator + 50 ms TorqueCut_NGP.
    let mut sim = VehicleSim::new(wrc.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    // Settle and roll at 15 m/s in 1st gear.
    sim.state.linear_vel_phys = Vec3::new(0.0, -15.0, 0.0);
    for w in &mut sim.state.wheels {
        w.angular_velocity = 15.0 / wrc.eff_wheel_radius;
    }
    sim.powertrain.current_gear = 2;
    sim.powertrain.target_gear = 2;
    sim.powertrain.engine_omega = (15.0 / wrc.eff_wheel_radius) * wrc.drive.total_ratio(2);
    sim.powertrain.turbo_spool = 0.85;
    let wot = CarInputs {
        throttle: 1.0,
        auto_shift: false,
        ..CarInputs::default()
    };
    for _ in 0..15 {
        sim.step_fixed(&stage, wot, dt);
    }
    let pre_shift_tq = sim.state.engine_torque_nm;

    sim.shift_up();
    let mut saw_torque_cut = false;
    let mut saw_disengaged = false;
    let mut cut_min_tq = pre_shift_tq;
    for _ in 0..90 {
        sim.step_fixed(&stage, wot, dt);
        if sim.state.torque_cut_active {
            saw_torque_cut = true;
            cut_min_tq = cut_min_tq.min(sim.state.engine_torque_nm);
        }
        if !sim.state.gear_engaged {
            saw_disengaged = true;
        }
    }
    assert!(saw_torque_cut, "upshift must activate 50 ms TorqueCut_NGP");
    assert!(
        cut_min_tq < pre_shift_tq * 0.65,
        "TorqueCut_NGP must sharply reduce flywheel torque during shift ({pre_shift_tq:.1} -> {cut_min_tq:.1} Nm)"
    );
    assert!(saw_disengaged, "dog-box actuator must pass through disengaged neutral window");
    assert_eq!(sim.state.gear_idx, 3, "upshift must complete into 2nd gear (idx=3)");
    assert!(sim.state.gear_engaged, "gear must be re-engaged after actuator duration");

    // 2. NGP!0x1004c830 cylinder/engine health damage + over-rev degradation + aero wing stages.
    let mut dmg = rbr_physics::VehicleDamageState::default();
    assert!((dmg.engine_power_multiplier() - 1.0).abs() < 1e-6);
    dmg.cylinder_damage[0] = 0.80; // dead cylinder #1
    assert!(
        (dmg.engine_power_multiplier() - 0.75).abs() < 1e-4,
        "1 dead cylinder must drop multiplier to 0.75 (got {:.4})",
        dmg.engine_power_multiplier()
    );
    assert_eq!(rbr_physics::VehicleDamageState::aero_scale(0), 1.0);
    assert_eq!(rbr_physics::VehicleDamageState::aero_scale(1), 0.5);
    assert_eq!(rbr_physics::VehicleDamageState::aero_scale(2), 0.0);

    let mut pt_ov = rbr_physics::PowertrainState::new(&wrc);
    let mut dmg_ov = rbr_physics::VehicleDamageState::default();
    let overrev_omega = wrc.engine.rpm_limit * rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM * 1.10;
    for _ in 0..60 {
        pt_ov.engine_omega = overrev_omega;
        let _ = rbr_physics::step_powertrain(
            &wrc,
            &mut pt_ov,
            &mut dmg_ov,
            rbr_physics::PowertrainStepInput {
                wheel_omega: [0.0; 4],
                car_speed_mps: 20.0,
                altitude_m: 0.0,
                throttle: 0.0,
                brake: 0.0,
                handbrake: 0.0,
                clutch: 1.0,
                auto_clutch: false,
                dt,
                ..rbr_physics::PowertrainStepInput::default()
            },
        );
    }
    assert!(
        dmg_ov.oil_level < 0.995,
        "sustained over-rev > 1.05*rpm_limit must drain oil_level per NGP!0x1004ba6a (got {:.4})",
        dmg_ov.oil_level
    );

    // 3. Two-parcel thermostat & radiator ODE (`RBR!0x00518890`, `0x00518610`): damaged radiator
    //    leaks returning coolant mass and runs hotter than an intact radiator over a 20 s soak.
    let mut pt_cool_ok = rbr_physics::PowertrainState::new(&wrc);
    let mut pt_cool_bad = rbr_physics::PowertrainState::new(&wrc);
    let mut dmg_ok = rbr_physics::VehicleDamageState::default();
    let mut dmg_bad = rbr_physics::VehicleDamageState {
        radiator_damage: 0.90,
        ..Default::default()
    };
    let cruise_omega = 5_500.0 * rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM;
    let wheel_w = cruise_omega / wrc.drive.total_ratio(4).max(1.0);
    for _ in 0..6_000 {
        pt_cool_ok.engine_omega = cruise_omega;
        pt_cool_bad.engine_omega = cruise_omega;
        let inp = rbr_physics::PowertrainStepInput {
            wheel_omega: [wheel_w; 4],
            car_speed_mps: 25.0,
            altitude_m: 0.0,
            throttle: 1.0,
            brake: 0.0,
            handbrake: 0.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..rbr_physics::PowertrainStepInput::default()
        };
        let _ = rbr_physics::step_powertrain(&wrc, &mut pt_cool_ok, &mut dmg_ok, inp);
        let _ = rbr_physics::step_powertrain(&wrc, &mut pt_cool_bad, &mut dmg_bad, inp);
    }
    assert!(
        pt_cool_ok.engine_temp_k > pt_cool_ok.engine_coolant_temp_k
            && pt_cool_bad.radiator_coolant_temp_k > pt_cool_ok.radiator_coolant_temp_k + 3.0
            && pt_cool_bad.radiator_coolant_mass_kg < pt_cool_ok.radiator_coolant_mass_kg - 1.5,
        "damaged radiator ({:.1} K, {:.2} kg) must leak coolant and run hotter than intact radiator ({:.1} K, {:.2} kg), engine_temp={:.1} K",
        pt_cool_bad.radiator_coolant_temp_k,
        pt_cool_bad.radiator_coolant_mass_kg,
        pt_cool_ok.radiator_coolant_temp_k,
        pt_cool_ok.radiator_coolant_mass_kg,
        pt_cool_ok.engine_temp_k
    );

    // 4. 8-sector tyre thermal & ideal-gas pressure rise under sustained cornering slide.
    let mut sim_t = VehicleSim::new(wrc, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
    sim_t.state.linear_vel_phys = Vec3::new(0.0, -32.0, 0.0);
    sim_t.powertrain.current_gear = 4;
    sim_t.powertrain.target_gear = 4;
    sim_t.state.gear_idx = 4;
    sim_t.state.target_gear = 4;
    for w in &mut sim_t.state.wheels {
        w.angular_velocity = 32.0 / sim_t.config.eff_wheel_radius;
    }
    sim_t.powertrain.engine_omega =
        (32.0 / sim_t.config.eff_wheel_radius) * sim_t.config.drive.total_ratio(4);
    sim_t.powertrain.turbo_spool = 0.90;
    let init_tread = sim_t.state.wheels[0].tyre_tread_temp_k;
    let init_press = sim_t.state.wheels[0].tyre_pressure_pa;
    let slide_in = CarInputs {
        throttle: 1.0,
        steer: 0.80,
        auto_shift: false,
        ..CarInputs::default()
    };
    for _ in 0..1_800 {
        sim_t.step_fixed(&stage, slide_in, dt);
    }
    let fl = &sim_t.state.wheels[0];
    let max_sec_t = fl.tyre_sector_temps_k.iter().copied().fold(0.0f32, f32::max);
    let total_wear: f32 = fl.tyre_sector_wear.iter().sum();
    // With native `RBR!0x0053425f` road cooling (no `0.12` attenuation), the 303 K road cools
    // the thin skin layer (`~+4 K`) while bulk tread heats strongly (`~+17 K`).
    assert!(
        max_sec_t > init_tread + 2.0 && fl.tyre_tread_temp_k > init_tread + 2.0,
        "sustained cornering slide must heat tyre surface ({max_sec_t:.1} K) and tread ({:.1} K) above init ({init_tread:.1} K)",
        fl.tyre_tread_temp_k
    );
    assert!(
        total_wear > 0.0 && fl.tyre_pressure_pa > init_press,
        "sustained slide must accumulate wear ({total_wear:.6}) and raise live gas pressure ({init_press:.0} -> {:.0} Pa)",
        fl.tyre_pressure_pa
    );

    // 5. Oracle cross-check regressions:
    //    (a) Exact NGP 7.5 immediate hard rev-limiter cut above `rpm_limit` (`NGP.dll!0x1004bde3..0x1004bdec`).
    let rpm_lim = sim_t.config.engine.rpm_limit;
    let rad = rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM;
    let tq_under = rbr_physics::evaluate_engine_torque(&sim_t.config, (rpm_lim - 20.0) * rad, 1.0);
    let tq_over_10 = rbr_physics::evaluate_engine_torque(&sim_t.config, (rpm_lim + 10.0) * rad, 1.0);
    let tq_over_40 = rbr_physics::evaluate_engine_torque(&sim_t.config, (rpm_lim + 40.0) * rad, 1.0);
    assert!(
        tq_under > 150.0 && tq_over_10 <= 0.0 && tq_over_40 <= 0.0,
        "NGP 7.5 rev limiter must hard-cut torque immediately above rpm_limit (under={tq_under:.1}, +10={tq_over_10:.1}, +40={tq_over_40:.1})"
    );

    //    (b) Active VCU diff lock low-speed gate (`<= 1.0 m/s` -> 0 Nm) and `LeftFootBrakeThreshold == 0` disables LFB.
    let mut pt_park = rbr_physics::PowertrainState::new(&sim_t.config);
    let mut dmg_park = rbr_physics::VehicleDamageState::default();
    let _ = rbr_physics::step_powertrain(
        &sim_t.config,
        &mut pt_park,
        &mut dmg_park,
        rbr_physics::PowertrainStepInput {
            wheel_omega: [0.0; 4],
            car_speed_mps: 0.5,
            altitude_m: 0.0,
            throttle: 1.0,
            brake: 0.0,
            handbrake: 0.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..rbr_physics::PowertrainStepInput::default()
        },
    );
    assert_eq!(
        pt_park.center_diff_lock_nm, 0.0,
        "active VCU center diff must fade to 0 Nm below 1.0 m/s"
    );

    //    (c) Wet surface (`wetness = 0.8`) suppresses tyre overheating vs dry tarmac under equal slip power.
    let tyre_cmp = rbr_physics::TyreCompound::default_for(StageSurface::Tarmac);
    let mut st_dry = rbr_physics::TyreDynamicState::new(330.0);
    let mut st_wet = rbr_physics::TyreDynamicState::new(330.0);
    for _ in 0..900 {
        rbr_physics::step_tyre_thermal(
            &tyre_cmp, &mut st_dry, 0, 0.32, 0.025, 0.0, 20.0, 62.5, 18_000.0, 400.0, 293.15, 1.0, dt,
        );
        rbr_physics::step_tyre_thermal(
            &tyre_cmp, &mut st_wet, 0, 0.32, 0.025, 0.8, 20.0, 62.5, 18_000.0, 400.0, 293.15, 1.0, dt,
        );
    }
    assert!(
        st_dry.sector_temps_k[0] > st_wet.sector_temps_k[0] + 5.0,
        "dry surface ({:.1} K) must heat tyre skin hotter than wet surface ({:.1} K)",
        st_dry.sector_temps_k[0],
        st_wet.sector_temps_k[0]
    );
}

#[test]
fn rigid_body_wall_impulse_restitution_scraping_and_angular_damping() {
    use glam::{Quat, Vec3};
    use rbr_physics::{
        CollisionObjectKind, SurfaceDatabase, TyreCompound, flat_test_stage_with_surfaces,
        solve_hard_contact_impulse,
    };

    // 1. Direct `RBR!0x004fc1a0` + `0x0052a0e0` solver invariant: speed-blended restitution &
    //    coupled Coulomb tangential friction + `0.6` angular impulse damping.
    let mut lin_v = Vec3::new(10.0, -20.0, 0.0); // hitting wall normal +Y at v_n = -20 m/s, v_t = +10 m/s
    let mut ang_v = Vec3::ZERO;
    let inv_m = 1.0 / 1200.0;
    let inv_i = Vec3::new(1.0 / 1800.0, 1.0 / 500.0, 1.0 / 2000.0);
    let r_hit = Vec3::new(0.8, -2.0, 0.0);
    let (j_n, impulse) = solve_hard_contact_impulse(
        r_hit, // off-center front-left hit
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        inv_m,
        inv_i,
        0.3,  // coll_my_low
        0.8,  // coll_my_high (selected at v_n = -20 -> alpha = 1.0)
        0.02, // restitution_low
        0.10, // restitution_high
        &mut lin_v,
        &mut ang_v,
    );
    assert!(j_n > 15_000.0, "expected substantial head-on normal impulse, got {j_n:.1} N·s");
    // Off-center hit with sticky friction (mu=0.8) at front-left nose (r_y=-2.0):
    // CoG loses >14 m/s inward speed, coupled Coulomb friction scrubs >7 m/s of +X slip,
    // and the large nose friction lever arm produces real clockwise yaw coupling.
    assert!(
        lin_v.y > -6.0 && lin_v.x < 4.0 && lin_v.x >= -0.1,
        "off-center wall hit must arrest inward motion & scrub +X slip via Coulomb friction: lin_v={lin_v:?}"
    );
    assert!(
        ang_v.z.abs() > 0.5 && ang_v.z.abs() < 15.0,
        "off-center wall hit must impart bounded 0.6-damped yaw rate: ang_v={ang_v:?}"
    );
    let expected_domega_z = (r_hit.cross(impulse).z * inv_i.z) * 0.6;
    assert!(
        (ang_v.z - expected_domega_z).abs() < 1e-4,
        "angular impulse must match exact RBR 0.6 scaling ({:.4} vs {:.4})",
        ang_v.z,
        expected_domega_z
    );
    // Second CollisionSolver pass (`nSteps = 2` in `physics.lsp`) clears any residual inward
    // closing velocity caused by nose-friction torque coupling.
    let _ = solve_hard_contact_impulse(
        r_hit,
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        inv_m,
        inv_i,
        0.3,
        0.8,
        0.02,
        0.10,
        &mut lin_v,
        &mut ang_v,
    );
    let v_contact_pass2 = lin_v + ang_v.cross(r_hit);
    assert!(
        v_contact_pass2.y > -1.5 && lin_v.y > -1.0,
        "second solver pass must clear >94% of inward velocity: lin_v={lin_v:?}, v_c={v_contact_pass2:?}"
    );
    // Centerline head-on hit (`r.x = 0`): CoG itself rebounds strictly `+e_high * 20 = +2.0 m/s`.
    let mut lin_c = Vec3::new(0.0, -20.0, 0.0);
    let mut ang_c = Vec3::ZERO;
    let _ = solve_hard_contact_impulse(
        Vec3::new(0.0, -2.0, 0.0),
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        inv_m,
        inv_i,
        0.3,
        0.8,
        0.02,
        0.10,
        &mut lin_c,
        &mut ang_c,
    );
    assert!(
        (lin_c.y - 2.0).abs() < 1e-3,
        "centerline 20 m/s hit with e_high=0.10 must rebound CoG at +2.0 m/s, got {:.4}",
        lin_c.y
    );

    // 2. Full 6-DOF vehicle simulation: head-on wall vs 25°-angled grazing bank at 18 m/s.
    let Some(cfg) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Tarmac) else {
        return;
    };
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let dt = rbr_physics::vehicle::FIXED_DT;

    // Head-on concrete wall at y = -12.0 m (car drives along -Y).
    let mut stage_headon = flat_test_stage_with_surfaces(37, surfaces.clone());
    stage_headon.add_synthetic_prop_box(
        Vec3::new(-10.0, -14.0, -0.5),
        Vec3::new(10.0, -12.0, 3.0),
        58, // Rock_Large (solid, hard)
        CollisionObjectKind::RigidProp,
    );
    let mut sim_headon = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_headon,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_headon.step_fixed(&stage_headon, CarInputs::default(), dt);
    }
    sim_headon.state.linear_vel_phys = Vec3::new(0.0, -18.0, 0.0);

    let mut peak_headon = 0.0f32;
    let mut min_y_headon = 0.0f32;
    for _ in 0..450 {
        sim_headon.step_fixed(&stage_headon, CarInputs::default(), dt);
        peak_headon = peak_headon.max(sim_headon.state.last_impact_impulse_ns);
        min_y_headon = min_y_headon.min(sim_headon.state.cog_pos_phys.y);
    }
    assert!(
        min_y_headon > -12.2,
        "car must NOT tunnel past solid wall at y=-12.0 m (reached min_y={min_y_headon:.2} m)"
    );
    assert!(
        peak_headon > 4_000.0 && sim_headon.state.linear_vel_phys.y > -3.0,
        "head-on 18 m/s wall impact must register strong impulse ({peak_headon:.0} N·s) and arrest forward motion (v_y={:.2})",
        sim_headon.state.linear_vel_phys.y
    );

    // Shallow 25°-angled bank tapering from +X toward -X as car drives along -Y:
    // car grazes, deflects right (-X), slows cleanly without spinning out.
    let mut stage_angled = flat_test_stage_with_surfaces(37, surfaces);
    stage_angled.add_synthetic_oriented_box(
        Vec3::new(3.5, -14.0, 1.0),
        Vec3::new(1.0, 14.0, 1.5),
        -25.0f32.to_radians(),
        58,
        CollisionObjectKind::RigidProp,
    );
    let mut sim_angled = VehicleSim::new(
        cfg,
        tyre,
        &stage_angled,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_angled.step_fixed(&stage_angled, CarInputs::default(), dt);
    }
    sim_angled.state.linear_vel_phys = Vec3::new(0.0, -18.0, 0.0);

    let mut peak_angled = 0.0f32;
    let mut max_yaw_rate = 0.0f32;
    for _ in 0..450 {
        sim_angled.step_fixed(&stage_angled, CarInputs::default(), dt);
        peak_angled = peak_angled.max(sim_angled.state.last_impact_impulse_ns);
        max_yaw_rate = max_yaw_rate.max(sim_angled.state.angular_vel_phys.z.abs());
    }
    assert!(
        peak_angled > 500.0 && peak_headon > peak_angled * 1.3,
        "head-on impact ({peak_headon:.0} N·s) must significantly exceed 25° grazing impact ({peak_angled:.0} N·s)"
    );
    assert!(
        sim_angled.state.cog_pos_phys.x < -0.5 && max_yaw_rate < 10.0,
        "angled bank must deflect car toward -X ({:.2} m) without violent helicopter spin (max_wz={max_yaw_rate:.2} rad/s)",
        sim_angled.state.cog_pos_phys.x
    );
}

#[test]
fn zone_routed_impact_damage_frontal_vs_rear_vs_corner_and_thin_pole_sweep() {
    use glam::Vec3;
    use rbr_physics::{
        CollisionObjectKind, SurfaceDatabase, TyreCompound, flat_test_stage_with_surfaces,
    };

    let Some(cfg) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Tarmac) else {
        return;
    };
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let dt = rbr_physics::vehicle::FIXED_DT;

    // A. Frontal center hit: damages radiator, engine health, and front aero wing — NOT rear wing!
    let mut stage_front = flat_test_stage_with_surfaces(37, surfaces.clone());
    stage_front.add_synthetic_prop_box(
        Vec3::new(-6.0, -10.0, -0.5),
        Vec3::new(6.0, -8.0, 3.0),
        32, // Tree_Large
        CollisionObjectKind::RigidProp,
    );
    let mut sim_front = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_front,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_front.step_fixed(&stage_front, CarInputs::default(), dt);
    }
    sim_front.state.linear_vel_phys = Vec3::new(0.0, -18.0, 0.0);
    for _ in 0..300 {
        sim_front.step_fixed(&stage_front, CarInputs::default(), dt);
    }
    assert!(
        sim_front.state.damage.radiator_damage > 0.25
            && sim_front.state.damage.engine_health < 0.85
            && sim_front.state.damage.aero_front_damage >= 1
            && sim_front.state.damage.aero_rear_damage == 0,
        "frontal hit must damage radiator ({:.2}), engine ({:.2}), front wing ({}) but not rear wing ({})",
        sim_front.state.damage.radiator_damage,
        sim_front.state.damage.engine_health,
        sim_front.state.damage.aero_front_damage,
        sim_front.state.damage.aero_rear_damage
    );

    // B. Rear center hit (reversing into wall at +16 m/s along +Y): damages rear wing, ZERO radiator/engine damage!
    let mut stage_rear = flat_test_stage_with_surfaces(37, surfaces.clone());
    stage_rear.add_synthetic_prop_box(
        Vec3::new(-6.0, 7.0, -0.5),
        Vec3::new(6.0, 9.0, 3.0),
        32,
        CollisionObjectKind::RigidProp,
    );
    let mut sim_rear = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_rear,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_rear.step_fixed(&stage_rear, CarInputs::default(), dt);
    }
    sim_rear.state.linear_vel_phys = Vec3::new(0.0, 16.0, 0.0);
    for _ in 0..300 {
        sim_rear.step_fixed(&stage_rear, CarInputs::default(), dt);
    }
    assert!(
        sim_rear.state.damage.aero_rear_damage >= 1
            && sim_rear.state.damage.radiator_damage == 0.0
            && (sim_rear.state.damage.engine_health - 1.0).abs() < 1e-6
            && sim_rear.state.damage.aero_front_damage == 0,
        "rear hit must damage rear wing ({}) with zero radiator ({:.2})/engine ({:.2})/front wing ({}) damage",
        sim_rear.state.damage.aero_rear_damage,
        sim_rear.state.damage.radiator_damage,
        sim_rear.state.damage.engine_health,
        sim_rear.state.damage.aero_front_damage
    );

    // C. Offset front-left corner pole hit (`x = +0.50 m`, `0.10 m` wide — right between center and
    //    FL corner probes!): tests BOTH bumper-edge sweep catching thin poles AND asymmetric FL damper fade!
    let mut stage_pole = flat_test_stage_with_surfaces(37, surfaces);
    stage_pole.add_synthetic_prop_box(
        Vec3::new(0.45, -8.10, -0.2),
        Vec3::new(0.55, -8.00, 3.0),
        31, // Tree_Medium
        CollisionObjectKind::RigidProp,
    );
    let mut sim_pole = VehicleSim::new(
        cfg,
        tyre,
        &stage_pole,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_pole.step_fixed(&stage_pole, CarInputs::default(), dt);
    }
    sim_pole.state.linear_vel_phys = Vec3::new(0.0, -16.0, 0.0);
    for _ in 0..300 {
        sim_pole.step_fixed(&stage_pole, CarInputs::default(), dt);
    }
    assert!(
        sim_pole.state.total_impact_impulse_ns > 2_000.0
            && sim_pole.state.damage.damper_fade[0] > sim_pole.state.damage.damper_fade[1] + 0.05,
        "thin 10cm FL pole must be caught by bumper sweep (imp={:.0} N·s) and damage FL damper ({:.2}) > FR ({:.2})",
        sim_pole.state.total_impact_impulse_ns,
        sim_pole.state.damage.damper_fade[0],
        sim_pole.state.damage.damper_fade[1]
    );
}

#[test]
fn bendable_foliage_breakable_fence_brake_wall_and_water_drag() {
    use glam::{Vec2, Vec3};
    use rbr_physics::{
        CollisionObjectKind, SurfaceDatabase, TyreCompound, flat_test_stage_with_surfaces,
    };

    let Some(cfg) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Gravel) else {
        return;
    };
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let tyre = TyreCompound::default_for(StageSurface::Gravel);
    let dt = rbr_physics::vehicle::FIXED_DT;

    // A. `+BENDABLE` sapling/bush (`surface_id = 121`, `eHigh = 1000 N` cap) vs rigid tree:
    //    car bends right through the bush with modest drag & zero engine/radiator damage!
    let mut stage_bush = flat_test_stage_with_surfaces(17, surfaces.clone());
    stage_bush.add_synthetic_prop_box(
        Vec3::new(-2.0, -8.5, -0.2),
        Vec3::new(2.0, -7.5, 2.5),
        121, // Bendable_Tree
        CollisionObjectKind::BendableProp,
    );
    let mut sim_bush = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_bush,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_bush.step_fixed(&stage_bush, CarInputs::default(), dt);
    }
    sim_bush.state.linear_vel_phys = Vec3::new(0.0, -15.0, 0.0);
    for _ in 0..360 {
        sim_bush.step_fixed(&stage_bush, CarInputs::default(), dt);
    }
    assert!(
        sim_bush.state.cog_pos_phys.y < -12.0 && sim_bush.state.damage.radiator_damage == 0.0,
        "car must drive smoothly through +BENDABLE bush (y={:.1} m, rad_dmg={:.2})",
        sim_bush.state.cog_pos_phys.y,
        sim_bush.state.damage.radiator_damage
    );

    // B. Breakable `.fnc` wooden fence (`mass_kg = 35.0`): imparts measurable impulse, breaks once,
    //    and lets the car continue cleanly through the knocked-down panel.
    let mut stage_fence = flat_test_stage_with_surfaces(17, surfaces.clone());
    stage_fence.add_synthetic_prop_box(
        Vec3::new(-4.0, -8.2, 0.0),
        Vec3::new(4.0, -8.0, 1.2),
        59,
        CollisionObjectKind::BreakableProp {
            prop_id: 777,
            mass_kg: 35.0,
            very_soft: false,
        },
    );
    let mut sim_fence = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_fence,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_fence.step_fixed(&stage_fence, CarInputs::default(), dt);
    }
    sim_fence.state.linear_vel_phys = Vec3::new(0.0, -14.0, 0.0);
    for _ in 0..360 {
        sim_fence.step_fixed(&stage_fence, CarInputs::default(), dt);
    }
    assert!(
        sim_fence.state.broken_props_count == 1
            && sim_fence.state.total_impact_impulse_ns > 180.0
            && sim_fence.state.cog_pos_phys.y < -12.0,
        "car must knock down breakable fence (broken={}, imp={:.0} N·s, y={:.1} m)",
        sim_fence.state.broken_props_count,
        sim_fence.state.total_impact_impulse_ns,
        sim_fence.state.cog_pos_phys.y
    );

    // C. `.col` water volume hydrodynamic splash drag (`RBR!0x004e7ad0`) & radiator cooling:
    let stage_dry = flat_test_stage_with_surfaces(17, surfaces.clone());
    let mut stage_water = flat_test_stage_with_surfaces(17, surfaces.clone());
    stage_water.add_synthetic_water_volume(-10.0, -40.0, 10.0, -2.0, 0.55);

    let mut sim_dry = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_dry,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    let mut sim_water = VehicleSim::new(
        cfg.clone(),
        tyre.clone(),
        &stage_water,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    for _ in 0..30 {
        sim_dry.step_fixed(&stage_dry, CarInputs::default(), dt);
        sim_water.step_fixed(&stage_water, CarInputs::default(), dt);
    }
    sim_dry.powertrain.radiator_coolant_temp_k = 375.0;
    sim_water.powertrain.radiator_coolant_temp_k = 375.0;
    sim_dry.state.linear_vel_phys = Vec3::new(0.0, -18.0, 0.0);
    sim_water.state.linear_vel_phys = Vec3::new(0.0, -18.0, 0.0);
    let mut max_depth = 0.0f32;
    for _ in 0..300 {
        sim_dry.step_fixed(&stage_dry, CarInputs::default(), dt);
        sim_water.step_fixed(&stage_water, CarInputs::default(), dt);
        max_depth = max_depth.max(sim_water.state.water_depth_m);
    }
    let v_dry = sim_dry.state.linear_vel_phys.length();
    let v_water = sim_water.state.linear_vel_phys.length();
    assert!(
        max_depth > 0.15
            && (v_water - v_dry).abs() < 0.25
            && (sim_water.state.radiator_coolant_temp_k - sim_dry.state.radiator_coolant_temp_k).abs() < 0.25,
        "A2-O2-6: water ford (depth={max_depth:.2} m) records splash depth only without synthetic drag (water={v_water:.2} vs dry={v_dry:.2} m/s) or radiator cooling ({:.1} vs {:.1} K)",
        sim_water.state.radiator_coolant_temp_k,
        sim_dry.state.radiator_coolant_temp_k
    );

    // D. `.col` brake-wall ribbon `wall_friction` (`RBR!0x004e7ad0`) + outer restoring stop (`0x004e3a10`):
    let mut stage_bw = flat_test_stage_with_surfaces(17, surfaces);
    // Outer wall along y = -10.0 from x = +15 to x = -15 -> inward normal (0, +1),
    // inner ribbon edge at y = -2.0 (8 m strip!).
    stage_bw.add_synthetic_brake_wall_segment(Vec2::new(15.0, -10.0), Vec2::new(-15.0, -10.0), 8.0);
    // Verify inner-ribbon `segment_hit` quad returns smooth fractional `ribbon_penetration` BEFORE outer wall!
    let inner_hit = stage_bw
        .query_brake_wall(Vec2::new(0.0, -6.0), 2.0)
        .expect("mid-ribbon point (y=-6.0) must hit brake-wall quad");
    assert!(
        (inner_hit.ribbon_penetration - 0.5).abs() < 0.05 && inner_hit.outer_penetration_m == 0.0,
        "mid-ribbon point should have ribbon_penetration ~0.5 and outer_penetration 0.0, got {inner_hit:?}"
    );
    let mut sim_bw = VehicleSim::new(cfg, tyre, &stage_bw, Vec3::new(0.0, 0.0, 0.1), Vec3::NEG_Y);
    let coast_in = CarInputs {
        clutch: 1.0,
        ..CarInputs::default()
    };
    for _ in 0..30 {
        sim_bw.step_fixed(&stage_bw, coast_in, dt);
    }
    sim_bw.state.linear_vel_phys = Vec3::new(0.0, -12.0, 0.0);
    let mut bw_triggered = false;
    let mut min_y_bw = 0.0f32;
    for _ in 0..450 {
        sim_bw.step_fixed(&stage_bw, coast_in, dt);
        bw_triggered |= sim_bw.state.brake_wall_active;
        min_y_bw = min_y_bw.min(sim_bw.state.cog_pos_phys.y);
    }
    assert!(
        bw_triggered && min_y_bw > -14.0 && sim_bw.state.linear_vel_phys.y > -0.5,
        "brake wall must engage ({bw_triggered}), bound excursion (min_y={min_y_bw:.1} m), and damp/reverse outward velocity (vy={:.2})",
        sim_bw.state.linear_vel_phys.y
    );
}

#[test]
fn real_stages_load_trk_fnc_brake_walls_water_volumes_and_btb_colbox() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();

    // 1. Loch Ard (`track-41_M`): `.trk` trees/signs/fences + `.fnc` + `.col` brake wall.
    let loch = StageCollision::load_stage(&root.join("Maps/track-41_M"), "dry", "new", surfaces.clone())
        .expect("load Loch Ard");
    assert!(
        loch.prop_instance_count() > 4_000 && loch.brake_wall_segment_count() > 400,
        "Loch Ard should load >4000 trackside instances (got {}) and >400 brake wall segs (got {})",
        loch.prop_instance_count(),
        loch.brake_wall_segment_count()
    );

    // 2. Kaihuavaara (`track-10_O`): includes `SNOWWALLSC.KSH` soft snowbanks & brake wall.
    let kai = StageCollision::load_stage(&root.join("Maps/track-10_O"), "dry", "new", surfaces.clone())
        .expect("load Kaihuavaara");
    assert!(
        kai.prop_instance_count() > 2_000 && kai.brake_wall_segment_count() > 400,
        "Kaihuavaara should load >2000 trackside instances incl. snowbanks (got {}) and >400 brake wall segs (got {})",
        kai.prop_instance_count(),
        kai.brake_wall_segment_count()
    );

    // 3. Stage with water volumes (`track-20_N` has 16 wet-only + 9 permanent = 25 water quads).
    let water_base = root.join("Maps/track-20_N");
    if water_base.with_extension("col").is_file() {
        let wstage = StageCollision::load_stage(&water_base, "wet", "new", surfaces.clone())
            .expect("load track-20_N wet");
        let dstage = StageCollision::load_stage(&water_base, "dry", "new", surfaces.clone())
            .expect("load track-20_N dry");
        assert_eq!(
            wstage.permanent_water_volume_count(),
            9,
            "track-20_N should have 9 permanent water volumes"
        );
        assert_eq!(
            wstage.wet_only_water_volume_count(),
            16,
            "track-20_N should have 16 wet-only water volumes"
        );
        assert_eq!(wstage.water_volume_count(), 25);
        assert_eq!(
            dstage.water_volume_count(),
            9,
            "dry stage must NOT activate v4 wet-only water volumes (`RBR!0x004fdff0`)"
        );
        // Probe inside a wet-only puddle from `track-20_N.col`: active on wet, zero on dry!
        let col_raw = std::fs::read(water_base.with_extension("col")).unwrap();
        let col = rbr_formats::col::ColFile::parse(&col_raw).unwrap();
        let wet_quad = col.root.wet_water_volumes[0];
        let cx = wet_quad.vertices.iter().map(|v| v[0]).sum::<f32>() * 0.25;
        let cy = wet_quad.vertices.iter().map(|v| v[1]).sum::<f32>() * 0.25;
        let cz = wet_quad.vertices[0][2] - 0.15;
        let probe = Vec3::new(cx, cy, cz);
        assert!(
            wstage.query_water_depth(probe) > 0.05,
            "wet-only puddle should be active when weather == wet"
        );
        assert_eq!(
            dstage.query_water_depth(probe),
            0.0,
            "wet-only puddle must report 0 depth when weather == dry"
        );
    }

    // 4. BTB/RX Bareyo: loads ~498 `CollisionModel == 2` `colBox` (European comma-decimal) props
    //    AND actually intersects their world-transformed RH Z-up boxes!
    let bareyo_dir = root.join("RX_CONTENT/Tracks/Bareyo");
    if rbr_formats::btb::is_btb_stage_dir(&bareyo_dir) {
        let bareyo = StageCollision::load_stage(&bareyo_dir, "dry", "new", surfaces)
            .expect("load Bareyo BTB collision");
        assert!(
            bareyo.prop_instance_count() >= 490 && bareyo.prop_triangle_count() >= 490 * 12,
            "Bareyo should load >=490 BTB colBox KSH prop instances (got {} inst, {} tris)",
            bareyo.prop_instance_count(),
            bareyo.prop_triangle_count()
        );
        // Verify first `obj_coll_0` instance at BTB `(1354.273, 12.789, -190.918)` -> RH Z-up
        // `(1354.273, -190.918, 12.789)` registers as a `RigidProp` on a horizontal ray sweep!
        let p_center = Vec3::new(1354.273, -190.918, 13.25);
        let empty = std::collections::BTreeSet::new();
        let hit = bareyo
            .raycast_chassis_segment(
                p_center + Vec3::new(-1.0, 0.0, 0.0),
                p_center + Vec3::new(1.0, 0.0, 0.0),
                &empty,
            )
            .expect("horizontal sweep across Bareyo obj_coll_0 instance 0 must hit");
        assert_eq!(
            hit.object_kind,
            rbr_physics::CollisionObjectKind::RigidProp,
            "Bareyo CollisionModel=2 colBox must classify as RigidProp"
        );
    }
}

#[test]
fn all_110_cars_launch_smoothly_without_clutch_oscillation_or_steering_drift() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let tyre = surfaces.tyre_for_surface(StageSurface::Gravel);
    let flat_col = rbr_physics::vehicle::flat_test_stage_with_surfaces(17, surfaces.clone());

    // 1. Citroen C2 GT S1600 (FWD, low-inertia 9000 RPM S1600) on flat gravel & Loch Ard:
    //    previously trapped in a 15-17 km/h clutch limit cycle.
    let (c2_name, c2_src) =
        resolve_physics_for_car(&root, Some("Cars/CITROEN_C2_s1600/C2s1600.sgc"), None).unwrap();
    let c2_cfg = CarPhysicsConfig::load(&vfs, &c2_name, &c2_src, StageSurface::Gravel).unwrap();
    assert_eq!(c2_cfg.drive.drivetrain, DrivetrainType::Fwd);

    let wot_rev = CarInputs {
        throttle: 1.0,
        clutch: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    let wot = CarInputs {
        throttle: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    let mut sim_flat = VehicleSim::new(
        c2_cfg.clone(),
        tyre.clone(),
        &flat_col,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    let mut prev_v = 0.0f32;
    let mut max_gear = 0usize;
    let mut max_yaw_deg = 0.0f32;
    for step in 0..1500 {
        let inp = if step < 60 { wot_rev } else { wot };
        sim_flat.step_fixed(&flat_col, inp, rbr_physics::vehicle::FIXED_DT);
        max_gear = max_gear.max(sim_flat.state.gear_idx);
        let fwd_now = sim_flat.state.orientation_phys * Vec3::NEG_Y;
        max_yaw_deg = max_yaw_deg.max(fwd_now.x.atan2(-fwd_now.y).to_degrees().abs());
        if step >= 150 && step % 30 == 0 {
            assert!(
                sim_flat.state.speed_kmh >= prev_v - 1.0,
                "C2 S1600 speed oscillated backward at step {step}: {:.1} -> {:.1} km/h",
                prev_v,
                sim_flat.state.speed_kmh
            );
            prev_v = sim_flat.state.speed_kmh;
        }
    }
    // Retail `RBR!0x00537160` (`A2-O4-5`) upshifts on live `engine_rpm` once `v > 7.0 m/s` under
    // FWD gravel wheelspin (`~64.3 km/h` in 5 s, zero clutch oscillation, `< 0.5 deg` yaw drift).
    assert!(
        sim_flat.state.speed_kmh > 60.0 && max_gear >= 3 && max_yaw_deg < 0.5,
        "C2 S1600 flat 5s WOT failed: speed={:.1} km/h, max_gear={max_gear}, max_yaw={max_yaw_deg:.2} deg",
        sim_flat.state.speed_kmh
    );

    // Explicit left vs right steering symmetry check on Citroen C2 GT S1600.
    let mut sim_l = VehicleSim::new(
        c2_cfg.clone(),
        tyre.clone(),
        &flat_col,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    let mut sim_r = VehicleSim::new(
        c2_cfg.clone(),
        tyre.clone(),
        &flat_col,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    sim_l.powertrain.current_gear = 2;
    sim_l.powertrain.target_gear = 2;
    sim_r.powertrain.current_gear = 2;
    sim_r.powertrain.target_gear = 2;
    let steer_l = CarInputs {
        throttle: 0.7,
        steer: 0.5,
        auto_shift: true,
        ..CarInputs::default()
    };
    let steer_r = CarInputs {
        throttle: 0.7,
        steer: -0.5,
        auto_shift: true,
        ..CarInputs::default()
    };
    for step in 0..900 {
        let mut in_l = steer_l;
        let mut in_r = steer_r;
        if step < 90 {
            in_l.throttle = 1.0;
            in_r.throttle = 1.0;
            in_l.clutch = 1.0;
            in_r.clutch = 1.0;
        }
        sim_l.step_fixed(&flat_col, in_l, rbr_physics::vehicle::FIXED_DT);
        sim_r.step_fixed(&flat_col, in_r, rbr_physics::vehicle::FIXED_DT);
    }
    assert!(
        sim_l.state.cog_pos_phys.x > 3.0 && sim_r.state.cog_pos_phys.x < -3.0,
        "C2 S1600 steering failed: left_x={:.2} m, right_x={:.2} m",
        sim_l.state.cog_pos_phys.x,
        sim_r.state.cog_pos_phys.x
    );

    // Loch Ard 4.0s straight launch before the RIGHT 5 bend.
    let loch_base = root.join("Maps/127-Loch Ard/track-127_N");
    let loch_col = StageCollision::load_stage(&loch_base, "dry", "new", surfaces.clone()).unwrap();
    let (loch_start, loch_fwd) = start_pose_phys_from_lbs(&loch_base);
    let init_left = Vec3::Z
        .cross(Vec3::new(loch_fwd.x, loch_fwd.y, 0.0).normalize_or(Vec3::NEG_Y))
        .normalize();
    let mut sim_loch = VehicleSim::new(c2_cfg, tyre.clone(), &loch_col, loch_start, loch_fwd);
    for step in 0..1300 {
        let inp = if step < 60 { wot_rev } else { wot };
        sim_loch.step_fixed(&loch_col, inp, rbr_physics::vehicle::FIXED_DT);
    }
    let loch_fwd_now = sim_loch.state.orientation_phys * Vec3::NEG_Y;
    let loch_yaw_err = loch_fwd_now.dot(init_left).clamp(-1.0, 1.0).asin().to_degrees().abs();
    assert!(
        sim_loch.state.speed_kmh > 50.0 && loch_yaw_err < 2.0,
        "C2 S1600 Loch Ard 4s launch failed: speed={:.1} km/h, yaw_err={loch_yaw_err:.2} deg",
        sim_loch.state.speed_kmh
    );

    // 2. Sweep ALL 110 physics packs (102 custom NGP 7 + 8 stock) for clutch stability,
    //    monotonic acceleration, straight-line yaw stability, and LF/RF strut steering polarity.
    let packs = list_physics_packs(&root);
    assert!(packs.len() >= 108);
    for pack in &packs {
        let cfg =
            CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Gravel).unwrap();

        // Check LF & RF strut kinematics steering polarity & zero-rack toe symmetry.
        if cfg.wheels[0].strut.valid && cfg.wheels[1].strut.valid {
            let mid_lf = 0.5 * (cfg.wheels[0].inner_bump_pos + cfg.wheels[0].outer_droop_pos);
            let mid_rf = 0.5 * (cfg.wheels[1].inner_bump_pos + cfg.wheels[1].outer_droop_pos);
            let lf0 = cfg.wheels[0].strut.solve(mid_lf, 0.0).steer_angle_rad.to_degrees();
            let rf0 = cfg.wheels[1].strut.solve(mid_rf, 0.0).steer_angle_rad.to_degrees();
            assert!(
                (lf0 + rf0).abs() < 1.5,
                "{}: asymmetric zero-rack toe LF={lf0:.2} deg RF={rf0:.2} deg",
                pack.name
            );
            let rack_left =
                cfg.rack_sign_for_left * cfg.max_steering_lock * cfg.steering_rack_ratio.abs();
            let lf_l = cfg.wheels[0].strut.solve(mid_lf, rack_left).steer_angle_rad.to_degrees();
            let rf_l = cfg.wheels[1].strut.solve(mid_rf, rack_left).steer_angle_rad.to_degrees();
            assert!(
                lf_l > 12.0 && rf_l > 12.0,
                "{}: full-left rack must steer BOTH front wheels left, got LF={lf_l:.2} RF={rf_l:.2} deg",
                pack.name
            );
        }

        let mut sim = VehicleSim::new(
            cfg,
            tyre.clone(),
            &flat_col,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        let mut p_prev = 0.0f32;
        let mut p_yaw = 0.0f32;
        let mut launched = false;
        let mut launch_step = 0usize;
        for step in 0..900 {
            let inp = if !launched
                && sim.state.engine_rpm < sim.config.engine.rpm_limit * 0.65
                && step < 240
            {
                wot_rev
            } else {
                if !launched {
                    launched = true;
                    launch_step = step;
                }
                wot
            };
            sim.step_fixed(&flat_col, inp, rbr_physics::vehicle::FIXED_DT);
            if launched && step >= launch_step + 150 && step % 30 == 0 {
                assert!(
                    sim.state.speed_kmh >= p_prev - 1.0,
                    "{}: clutch/drivetrain speed drop at step {step}: {p_prev:.1} -> {:.1} km/h",
                    pack.name,
                    sim.state.speed_kmh
                );
                p_prev = sim.state.speed_kmh;
            }
            let fwd_now = sim.state.orientation_phys * Vec3::NEG_Y;
            p_yaw = p_yaw.max(fwd_now.x.atan2(-fwd_now.y).to_degrees().abs());
        }
        assert!(
            sim.state.speed_kmh >= 10.0 && p_yaw < 1.0,
            "{}: 3s flat WOT failed (speed={:.1} km/h, max_yaw={p_yaw:.2} deg)",
            pack.name,
            sim.state.speed_kmh
        );
    }
}

#[test]
fn playtest_auto_gear_launches_and_upshifts_all_110_packs_and_school_from_neutral() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let tyre = surfaces.tyre_for_surface(StageSurface::Tarmac);
    let flat_col = rbr_physics::vehicle::flat_test_stage_with_surfaces(0, surfaces.clone());

    // 1. Bug 3B: `impreza03` must resolve its installed NGP WRC2003 pack (not stock `s_i2003`).
    let (imp_name, _) =
        resolve_physics_for_car(&root, Some("Cars/IMPREZA03/impreza03.sgc"), None).unwrap();
    assert!(
        imp_name.to_ascii_lowercase().contains("wrc2003"),
        "impreza03 must resolve NGP WRC2003 pack, got '{imp_name}'"
    );

    // 2. Bug 3A + 3C + 3D: Every shipped physics pack (all 102 NGP packs — including all 74
    //    `IdleRPM_NGP = 1000` cars — plus all 8 stock packs) spawns in Neutral (`1`), inherits
    //    retail `0.7 s` / `0.2 s` shift hold delays, and under pure automatic WOT (`clutch = 0`)
    //    launches cleanly out of Neutral and upshifts out of 1st gear (`max_gear >= 3`).
    let packs = list_physics_packs(&root);
    assert!(packs.len() >= 108, "expected >= 108 packs, got {}", packs.len());
    let wot_auto = CarInputs {
        throttle: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    for pack in &packs {
        let cfg =
            CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Tarmac).unwrap();
        assert!(
            (cfg.drive.upshift_delay_s - 0.7).abs() < 1e-4
                && (cfg.drive.downshift_delay_s - 0.2).abs() < 1e-4,
            "{}: expected retail 0.7s/0.2s auto-shift hold defaults, got {}/{}",
            pack.name,
            cfg.drive.upshift_delay_s,
            cfg.drive.downshift_delay_s
        );
        let is_stock = matches!(pack.source, rbr_formats::vfs::CarPhysicsSource::Vfs { .. });
        let has_authored_upshift = cfg.engine.upshift_rpm[2] > 0.0;
        if !is_stock {
            assert!(
                has_authored_upshift,
                "{}: all 102 NGP packs must author Gear2Upshift > 0 (got {})",
                pack.name,
                cfg.engine.upshift_rpm[2]
            );
        }
        let mut sim = VehicleSim::new(
            cfg,
            tyre.clone(),
            &flat_col,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        assert_eq!(sim.state.gear_idx, 1, "{}: must spawn in Neutral (1)", pack.name);
        let mut max_gear = sim.state.gear_idx;
        let mut peak_kmh = 0.0f32;
        for _ in 0..3000 {
            sim.step_fixed(&flat_col, wot_auto, rbr_physics::vehicle::FIXED_DT);
            max_gear = max_gear.max(sim.state.gear_idx);
            peak_kmh = peak_kmh.max(sim.state.speed_kmh);
            if max_gear >= 3 && peak_kmh >= 60.0 {
                break;
            }
        }
        if has_authored_upshift {
            assert!(
                max_gear >= 3 && peak_kmh >= 45.0,
                "{}: pure auto-gear launch failed to exit 1st gear (max_gear={max_gear}, peak_kmh={peak_kmh:.1}, rpm={:.0})",
                pack.name,
                sim.state.engine_rpm
            );
        } else {
            // `A2-O7-5`: under RSF's emptied `Physics/physics.lsp`, 6 stock packs omit `Gear*Upshift`
            // (`0.0f` disables auto-upshift per `RBR!0x00537499`) while still launching out of Neutral into 1st.
            assert!(
                max_gear == 2 && peak_kmh >= 45.0,
                "{}: stock RSF pack with Gear2Upshift==0 must launch into 1st and not fabricate 6200 upshift (max_gear={max_gear}, peak_kmh={peak_kmh:.1})",
                pack.name
            );
        }
    }

    // 3. `A2-O7-5` (`Physics/physics.lsp` `ControlUnit` inheritance vs RSF emptied base + Rally School):
    //    (a) Omitted `Gear*Upshift`/`Downshift` default to `0.0` when `base_physics` has an empty
    //        `ControlUnit` (RSF+NGP `physics.rbz`), inherit base values when `base_physics` authors
    //        them (vanilla `physics.rbz`), and preserve explicit car-level `0.0` overrides.
    let explicit_zero_common = rbr_formats::lsp::LspDocument::parse_str(
        "((\"PhysicsEngine\" DefManager ((\"Car\" (\"CAR_ROOT\" ControlUnit (\"ControlUnit\" Gear2Upshift 0.0 Gear3Downshift 0.0))))))",
    )
    .expect("parse explicit zero common.lsp");
    let vanilla_base_lsp = rbr_formats::lsp::LspDocument::parse_str(
        "((\"PhysicsEngine\" DefManager ((\"Car\" (\"CAR_ROOT\" ControlUnit (\"ControlUnit\" Gear2Upshift 6200.0 Gear3Upshift 6200.0 Gear3Downshift 3000.0))))))",
    )
    .expect("parse vanilla base physics.lsp");
    let empty_surf = rbr_formats::lsp::LspDocument::parse_str("((\"Car\"))").expect("empty surf");
    let zero_cfg = CarPhysicsConfig::from_documents_with_base_physics(
        "ExplicitZero".into(),
        StageSurface::Gravel,
        &explicit_zero_common,
        &empty_surf,
        None,
        None,
        Some(&vanilla_base_lsp),
    )
    .expect("build ExplicitZero cfg");
    assert_eq!(zero_cfg.engine.upshift_rpm[2], 0.0, "PT-R1-A2-3: explicit Gear2Upshift 0.0 must override base 6200");
    assert_eq!(zero_cfg.engine.downshift_rpm[3], 0.0, "PT-R1-A2-3: explicit Gear3Downshift 0.0 must override base 3000");
    assert!((zero_cfg.engine.upshift_rpm[3] - 6200.0).abs() < 1e-3, "A2-O7-5: omitted Gear3Upshift must inherit from vanilla base physics.lsp");

    let empty_base_cfg = CarPhysicsConfig::from_documents_with_base_physics(
        "EmptyBase".into(),
        StageSurface::Gravel,
        &empty_surf,
        &empty_surf,
        None,
        None,
        None,
    )
    .expect("build EmptyBase cfg");
    assert_eq!(empty_base_cfg.engine.upshift_rpm[2], 0.0, "A2-O7-5: omitted Gear2Upshift with empty base must default to retail 0.0");
    assert_eq!(empty_base_cfg.engine.downshift_rpm[3], 0.0, "A2-O7-5: omitted Gear3Downshift with empty base must default to retail 0.0");

    //    (b) Stock `s_i2003` under RSF's emptied `physics.rbz` faithfully keeps `0.0` (no fabricated
    //        6200 fallback), while the resolved Rally School Impreza (`impreza03 -> NGP WRC2003`)
    //        + `school/gravel.lsp` launches from Neutral, upshifts cleanly to 3rd, and enforces retail
    //        `0.7 s` upshift / `0.2 s` downshift hold delays (Bug 3D)!
    let stock_subaru_src = rbr_formats::vfs::CarPhysicsSource::Vfs {
        folder: "s_i2003".to_string(),
    };
    let stock_rsf_cfg = CarPhysicsConfig::load(
        &vfs,
        "Subaru Impreza 2003 (stock)",
        &stock_subaru_src,
        StageSurface::Gravel,
    )
    .unwrap();
    assert_eq!(stock_rsf_cfg.engine.upshift_rpm[2], 0.0, "A2-O7-5: RSF stock s_i2003 must keep retail 0.0f");
    assert_eq!(stock_rsf_cfg.engine.downshift_rpm[3], 0.0, "A2-O7-5: RSF stock s_i2003 must keep retail 0.0f");

    let (sch_name, sch_src) =
        resolve_physics_for_car(&root, Some("Cars/IMPREZA03/impreza03.sgc"), None).unwrap();
    let mut school_cfg = CarPhysicsConfig::load(
        &vfs,
        &sch_name,
        &sch_src,
        StageSurface::Gravel,
    )
    .unwrap();
    if let Ok(sch_bytes) = vfs.read("Physics/school/gravel.lsp")
        && let Ok(sch_doc) = rbr_formats::lsp::LspDocument::parse_bytes(&sch_bytes)
        && let Ok(sch_setup) = rbr_formats::setup::CarSetupDoc::from_lsp(&sch_doc, "school_gravel")
    {
        school_cfg.apply_setup(&sch_setup);
    }
    assert!(school_cfg.engine.upshift_rpm[2] > 0.0);
    assert!(school_cfg.engine.downshift_rpm[3] > 0.0);
    let mut sim_sch = VehicleSim::new(
        school_cfg,
        surfaces.tyre_for_surface(StageSurface::Gravel),
        &flat_col,
        Vec3::new(0.0, 0.0, 0.1),
        Vec3::NEG_Y,
    );
    // Pre-launch idle (0.5 s at throttle=0.0): must stay in Neutral (`1`), then launch cleanly on WOT!
    let idle_auto = CarInputs {
        auto_shift: true,
        ..CarInputs::default()
    };
    for _ in 0..150 {
        sim_sch.step_fixed(&flat_col, idle_auto, rbr_physics::vehicle::FIXED_DT);
        assert_eq!(sim_sch.state.gear_idx, 1, "PT-R1-A2-3: idle pre-launch must remain in Neutral");
    }
    let mut sch_max_gear = 1usize;
    for _ in 0..2400 {
        sim_sch.step_fixed(&flat_col, wot_auto, rbr_physics::vehicle::FIXED_DT);
        sch_max_gear = sch_max_gear.max(sim_sch.state.gear_idx);
        if sch_max_gear >= 4 {
            break;
        }
    }
    assert!(
        sch_max_gear >= 4,
        "Stock Subaru s_i2003 + school setup must upshift to 3rd gear (max_gear={sch_max_gear}, rpm={:.0}, kmh={:.1})",
        sim_sch.state.engine_rpm,
        sim_sch.state.speed_kmh
    );
    // Behavioral Bug 3D (`RBR!0x005379d5`/`0x005379e9`): immediately braking right after the 2nd->3rd
    // upshift must wait out the retail `0.7 s` post-upshift cooldown before `4 -> 3` downshifts,
    // and then the subsequent `3 -> 2` downshift must wait only the retail `0.2 s` post-downshift
    // cooldown (discriminating `0.7 / 0.2` from old `0.35 / 0.35` on BOTH thresholds!).
    let brake_auto = CarInputs {
        brake: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };
    let mut t_4_to_3 = None;
    let mut t_3_to_2 = None;
    for step in 0..900 {
        let prev_g = sim_sch.state.gear_idx;
        sim_sch.step_fixed(&flat_col, brake_auto, rbr_physics::vehicle::FIXED_DT);
        let t_s = (step + 1) as f32 * rbr_physics::vehicle::FIXED_DT;
        if prev_g == 4 && sim_sch.state.gear_idx == 3 && t_4_to_3.is_none() {
            t_4_to_3 = Some(t_s);
        } else if prev_g == 3 && sim_sch.state.gear_idx == 2 && t_3_to_2.is_none() {
            t_3_to_2 = Some(t_s);
            break;
        }
    }
    let up_cooldown_s = t_4_to_3.expect("must downshift 3rd->2nd under full braking");
    let dn_cooldown_s =
        t_3_to_2.expect("must downshift 2nd->1st under full braking") - up_cooldown_s;
    assert!(
        up_cooldown_s >= 0.60,
        "PT-R1-A2-3 / Bug 3D: post-upshift cooldown must reflect retail 0.7s (not 0.35s), got {up_cooldown_s:.3}s"
    );
    assert!(
        (0.15..=0.30).contains(&dn_cooldown_s),
        "PT-R1-A2-3 / Bug 3D: post-downshift cooldown must reflect retail 0.2s (not 0.35s), got {dn_cooldown_s:.3}s"
    );
}

#[test]
fn ngp_ffb_sensitivity_and_shaping_matches_binary_mechanics() {
    use rbr_physics::{FfbSettings, SurfaceType};

    // 1. Direct unit invariants of NGP.dll!0x100421d0 (exponential saturation `1 - 0.975^(|T|*100/S)`)
    //    + 0x1003f640 + 0x100646b0 + RBR!0x004c5f90.
    let base = FfbSettings::default();
    let exp_100 = -(1.0 - f64::from(0.975_f32).powf(50.0)) as f32;
    let (out_100, di_100) = base.shape_output(-57.5, 115.0, SurfaceType::Tarmac, 0.4);
    assert!(
        (out_100 - exp_100).abs() < 1e-3 && (di_100 - (exp_100 * 10_000.0).round() as i32).abs() <= 1,
        "100% tarmac sens should match NGP exponential curve ({exp_100:.4}), got {out_100} / {di_100}"
    );
    let mut light = base;
    light.sensitivity_tarmac_pct = 200.0;
    let exp_200 = -(1.0 - f64::from(0.975_f32).powf(25.0)) as f32;
    let (out_200, di_200) = light.shape_output(-57.5, 115.0, SurfaceType::Tarmac, 0.4);
    assert!(
        (out_200 - exp_200).abs() < 1e-3 && (di_200 - (exp_200 * 10_000.0).round() as i32).abs() <= 1,
        "200% tarmac sens should match NGP exponential curve ({exp_200:.4}), got {out_200} / {di_200}"
    );
    let mut inverted = base;
    inverted.invert = true;
    let (out_inv, di_inv) = inverted.shape_output(-57.5, 115.0, SurfaceType::Tarmac, 0.4);
    assert_eq!(di_inv, -di_100);
    assert!((out_inv + out_100).abs() < 1e-4);

    // Exact NGP 7.5 0x100646b0 center-deadzone suppression:
    // suppresses |di_mag| < threshold*10000 when |steer| < deadzone, passes larger kickbacks or off-center forces.
    let dz = FfbSettings {
        deadzone: 0.05,
        deadzone_threshold: 0.08, // 800 DI units
        ..FfbSettings::default()
    };
    let (dz_suppressed_f, dz_suppressed_i) = dz.shape_output(2.3, 115.0, SurfaceType::Gravel, 0.02);
    assert_eq!(dz_suppressed_i, 0, "small center ripple (~494 < 800) must be suppressed");
    assert_eq!(dz_suppressed_f, 0.0);
    let (_, dz_kickback) = dz.shape_output(17.25, 115.0, SurfaceType::Gravel, 0.02);
    assert!(dz_kickback > 2500, "large center kickback must NOT be suppressed (got {dz_kickback})");
    let (_, dz_offcenter) = dz.shape_output(2.3, 115.0, SurfaceType::Gravel, 0.20);
    assert!(dz_offcenter > 450 && dz_offcenter < 550, "off-center steer (0.20 >= 0.05) must NOT be suppressed (got {dz_offcenter})");

    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load SurfaceDatabase");
    let packs = list_physics_packs(&root);
    assert!(packs.len() >= 108);

    // 2. Verify every NGP 7 + stock car pack parses valid ForceFeedbackSensitivity_NGP & steer arm radius.
    let mut c2_sens = None;
    for pack in &packs {
        let cfg = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Tarmac)
            .unwrap_or_else(|e| panic!("failed to load {}: {e}", pack.name));
        assert!(
            cfg.ffb_sensitivity_ngp >= 1.0 && cfg.ffb_sensitivity_ngp <= 2000.0,
            "{}: invalid ffb_sensitivity_ngp={}",
            pack.name,
            cfg.ffb_sensitivity_ngp
        );
        for (wi, w) in cfg.wheels.iter().enumerate() {
            assert!(
                (0.08..=0.25).contains(&w.steer_arm_radius_m),
                "{} wheel {wi}: invalid steer_arm_radius_m={}",
                pack.name,
                w.steer_arm_radius_m
            );
        }
        if pack.name.eq_ignore_ascii_case("Citroen C2 GT S1600") {
            c2_sens = Some(cfg.ffb_sensitivity_ngp);
        }
    }
    assert!(
        (c2_sens.expect("Citroen C2 GT S1600 pack") - 115.0).abs() < 1e-3,
        "expected Citroen C2 GT S1600 ForceFeedbackSensitivity_NGP == 115.0, got {c2_sens:?}"
    );

    // 3. End-to-end vehicle dynamics FFB verification: left/right symmetry + airborne drop to zero.
    let (c2_name, c2_src) =
        resolve_physics_for_car(&root, None, Some("Citroen C2 GT S1600")).expect("resolve C2 S1600");
    let c2_cfg = CarPhysicsConfig::load(&vfs, &c2_name, &c2_src, StageSurface::Tarmac).unwrap();
    let tyre = surfaces.tyre_for_surface(StageSurface::Tarmac);
    let stage = rbr_physics::flat_test_stage_with_surfaces(37, surfaces.clone());

    let run_corner = |steer: f32| -> (f32, f32, i32) {
        let mut sim = VehicleSim::new(c2_cfg.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
        let hold = CarInputs {
            brake: 0.5,
            auto_shift: true,
            ..CarInputs::default()
        };
        for _ in 0..180 {
            sim.step_fixed(&stage, hold, rbr_physics::vehicle::FIXED_DT);
        }
        sim.state.linear_vel_phys = Vec3::new(0.0, -22.0, 0.0);
        for (i, w) in sim.state.wheels.iter_mut().enumerate() {
            w.angular_velocity = 22.0 / sim.config.wheels[i].radius;
        }
        let turn_in = CarInputs {
            throttle: 0.4,
            steer,
            auto_shift: true,
            ..CarInputs::default()
        };
        for _ in 0..240 {
            sim.step_fixed(&stage, turn_in, rbr_physics::vehicle::FIXED_DT);
        }
        (sim.state.ffb_torque_nm, sim.state.ffb_output, sim.state.ffb_di_magnitude)
    };

    let (tq_l, out_l, di_l) = run_corner(0.50);
    let (tq_r, out_r, di_r) = run_corner(-0.50);
    assert!(
        out_l < -0.15 && out_r > 0.15,
        "steady cornering FFB should oppose steering direction (left < -0.15, right > +0.15): L=({tq_l:.1} Nm, {out_l:.3}, {di_l}) R=({tq_r:.1} Nm, {out_r:.3}, {di_r})"
    );
    assert!(
        (out_l.abs() - out_r.abs()).abs() < 0.08,
        "left/right cornering FFB should be symmetric: L={out_l:.3} R={out_r:.3}"
    );
    assert_eq!(di_l, (out_l * 10_000.0).round() as i32);
    assert_eq!(di_r, (out_r * 10_000.0).round() as i32);

    // Airborne front wheels -> steering torque drops cleanly to 0 (`RBR!0x004e7ff0`),
    // even immediately after strong cornering FFB.
    let mut sim_air = VehicleSim::new(c2_cfg, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..120 {
        sim_air.step_fixed(
            &stage,
            CarInputs {
                brake: 0.5,
                auto_shift: true,
                ..CarInputs::default()
            },
            rbr_physics::vehicle::FIXED_DT,
        );
    }
    sim_air.state.linear_vel_phys = Vec3::new(0.0, -22.0, 0.0);
    for (i, w) in sim_air.state.wheels.iter_mut().enumerate() {
        w.angular_velocity = 22.0 / sim_air.config.wheels[i].radius;
    }
    for _ in 0..120 {
        sim_air.step_fixed(
            &stage,
            CarInputs {
                throttle: 0.4,
                steer: 0.5,
                auto_shift: true,
                ..CarInputs::default()
            },
            rbr_physics::vehicle::FIXED_DT,
        );
    }
    assert!(
        sim_air.state.ffb_output.abs() > 0.15,
        "expected strong grounded FFB before jump, got {}",
        sim_air.state.ffb_output
    );
    // Launch car 15 m above the flat tarmac stage so all wheels are airborne;
    // the speed-dependent LPF (`RBR!0x004e7ff0`) decays torque smoothly to zero within 0.2 s.
    sim_air.state.cog_pos_phys.z += 15.0;
    for _ in 0..60 {
        sim_air.step_fixed(
            &stage,
            CarInputs {
                steer: 0.8,
                auto_shift: true,
                ..CarInputs::default()
            },
            rbr_physics::vehicle::FIXED_DT,
        );
    }
    assert!(
        !sim_air.state.wheels[0].grounded && !sim_air.state.wheels[1].grounded,
        "expected airborne front wheels"
    );
    assert!(
        sim_air.state.ffb_torque_nm.abs() < 1e-4
            && sim_air.state.ffb_output == 0.0
            && sim_air.state.ffb_di_magnitude == 0,
        "airborne front wheels must reset FFB to zero: torque={} out={} di={}",
        sim_air.state.ffb_torque_nm,
        sim_air.state.ffb_output,
        sim_air.state.ffb_di_magnitude
    );
}

#[test]
fn ngp_p3p1_bumpstop_overrides_mass_damper_fade_oil_network_and_wheel_damage() {
    use glam::Vec3;
    use rbr_physics::drivetrain::{
        PowertrainState, PowertrainStepInput, RAD_PER_SEC_PER_RPM, VehicleDamageState,
        step_engine_oil_network, step_powertrain,
    };
    use rbr_physics::{
        CarPhysicsConfig, SurfaceDatabase, TyreCompound, flat_test_stage_with_surfaces,
        list_physics_packs,
    };

    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();

    // A. Per-axle NGP bumpstop setup overrides (`NGP!0x100599d0`) & oil/radiator/engine keys.
    let Some(c3) = load_named_pack("Citroen C3 WRC 2017", StageSurface::Gravel) else {
        return;
    };
    assert!(
        (c3.wheels[0].bumpstop_stiffness - 168_000.0).abs() < 1.0
            && (c3.wheels[0].bumpstop_damping - 15_250.0).abs() < 1.0,
        "front bumpstop must pick up BumpStopStiffnessFront_NGP=168000 / BumpStopDampingBumpFront_NGP=15250, got k={} c={}",
        c3.wheels[0].bumpstop_stiffness,
        c3.wheels[0].bumpstop_damping
    );
    let expected_front_reb = 16_750.0 / 15_250.0;
    assert!(
        (c3.wheels[0].bumpstop_rebound_scale - expected_front_reb).abs() < 1e-3,
        "front bumpstop rebound ratio must match 16750/15250 ({expected_front_reb:.4}), got {:.4}",
        c3.wheels[0].bumpstop_rebound_scale
    );
    assert!(
        (c3.wheels[2].bumpstop_stiffness - 172_500.0).abs() < 1.0
            && (c3.wheels[2].bumpstop_damping - 15_500.0).abs() < 1.0,
        "rear bumpstop must pick up BumpStopStiffnessRear_NGP=172500 / BumpStopDampingBumpRear_NGP=15500, got k={} c={}",
        c3.wheels[2].bumpstop_stiffness,
        c3.wheels[2].bumpstop_damping
    );
    assert!((c3.engine.thermal.oil_capacity_l - 12.0).abs() < 1e-3);
    assert!((c3.engine.thermal.oil_pump_output - 0.0002).abs() < 1e-6);
    assert!((c3.engine.idle_speed_throttle - 0.12).abs() < 1e-4);
    assert!((c3.engine.cylinder_volume_m3 - 0.000_399_5).abs() < 1e-6);
    assert!((c3.engine.inlet_pipe_area_m2 - 0.002_07).abs() < 1e-5);
    assert!(
        (c3.engine.thermal.radiator_coolant_mass_min_kg - 0.5).abs() < 1e-3
            && (c3.engine.thermal.radiator_coolant_mass_max_kg - 7.0).abs() < 1e-3
    );

    // Sweep all custom packs to verify oil/bumpstop parameters stay valid across the corpus.
    let packs = list_physics_packs(&root);
    let mut custom_loaded = 0usize;
    for pack in &packs {
        if matches!(pack.source, rbr_formats::vfs::CarPhysicsSource::Directory(_)) {
            let cfg = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Gravel)
                .unwrap_or_else(|e| panic!("failed to load {}: {e}", pack.name));
            assert!(cfg.engine.thermal.oil_capacity_l >= 2.0);
            assert!(cfg.engine.thermal.oil_pump_output >= 1e-5);
            assert!(cfg.wheels[0].bumpstop_stiffness >= 20_000.0);
            custom_loaded += 1;
        }
    }
    assert!(custom_loaded >= 100, "expected >= 100 custom packs, got {custom_loaded}");

    // B. Engine oil gallery hydraulic network (`0x0050d410`, `0x0050e9f0`, `0x00518b20`, `0x0050e680`, `0x0050ecf0`).
    let dt = rbr_physics::vehicle::FIXED_DT;
    let mut pt_ok = PowertrainState::new(&c3);
    pt_ok.engine_omega = 5_000.0 * RAD_PER_SEC_PER_RPM;
    let mut dmg_ok = VehicleDamageState::default();
    let drag_ok = step_engine_oil_network(&c3, &mut pt_ok, &mut dmg_ok, dt);
    assert!(
        pt_ok.oil_pressure_pa > 150_000.0 && dmg_ok.oil_level == 1.0 && drag_ok == 0.0,
        "healthy 5000 RPM engine must maintain high oil pressure ({:.0} Pa), full oil ({:.3}), zero oil friction ({drag_ok:.2})",
        pt_ok.oil_pressure_pa,
        dmg_ok.oil_level
    );

    // Blown bearing on cylinder 0 collapses parallel gallery pressure, leaks oil, and starves other cylinders.
    let mut pt_leak = PowertrainState::new(&c3);
    pt_leak.engine_omega = 5_000.0 * RAD_PER_SEC_PER_RPM;
    let mut dmg_leak = VehicleDamageState::default();
    dmg_leak.cylinder_damage[0] = 0.85;
    let mut drag_leak = 0.0f32;
    for _ in 0..1_500 {
        drag_leak = step_engine_oil_network(&c3, &mut pt_leak, &mut dmg_leak, dt);
    }
    // For a 5-gallery turbo engine (4 cyl + turbo), damaging cyl 0 by 0.85 raises its conductance
    // 4.255x, dropping parallel R_eff to 5 / 8.255 = 60.57% of healthy pressure.
    let expected_p_ratio = 5.0 / (4.0 + 1.0 / (1.0 - 0.85 * 0.9));
    let actual_p_ratio = pt_leak.oil_pressure_pa / pt_ok.oil_pressure_pa;
    assert!(
        (actual_p_ratio - expected_p_ratio).abs() < 0.02
            && dmg_leak.oil_level < 0.99
            && drag_leak > 10.0,
        "cylinder-0 gallery failure must drop oil pressure to {expected_p_ratio:.4}x ({actual_p_ratio:.4}x; {:.0} vs {:.0} Pa), drain oil ({:.4}), and add starvation drag ({drag_leak:.1} Nm)",
        pt_leak.oil_pressure_pa,
        pt_ok.oil_pressure_pa,
        dmg_leak.oil_level
    );

    // High block temperature above `FrictionLossTemperatureThreshold_NGP` reduces net flywheel torque.
    let mut pt_cool = PowertrainState::new(&c3);
    pt_cool.engine_omega = 4_500.0 * RAD_PER_SEC_PER_RPM;
    pt_cool.engine_temp_k = 365.0;
    let mut pt_hot = pt_cool;
    pt_hot.engine_temp_k = 425.0;
    let mut d1 = VehicleDamageState::default();
    let mut d2 = VehicleDamageState::default();
    let inp = PowertrainStepInput {
        wheel_omega: [40.0; 4],
        car_speed_mps: 15.0,
        altitude_m: 0.0,
        throttle: 0.8,
        brake: 0.0,
        handbrake: 0.0,
        clutch: 1.0,
        auto_clutch: false,
        dt,
        ..PowertrainStepInput::default()
    };
    let out_cool = step_powertrain(&c3, &mut pt_cool, &mut d1, inp);
    let out_hot = step_powertrain(&c3, &mut pt_hot, &mut d2, inp);
    assert!(
        out_hot.engine_torque_nm < out_cool.engine_torque_nm - 40.0,
        "overheated block must lose net torque via HighTemperatureFrictionLossTorqueCoefficient_NGP: hot={:.1} vs cool={:.1}",
        out_hot.engine_torque_nm,
        out_cool.engine_torque_nm
    );

    // Dry oil sump (`oil_level < 0.10`) kills engine combustion (`RBR!0x0050ecf0`).
    let mut pt_dry = PowertrainState::new(&c3);
    pt_dry.engine_omega = 4_000.0 * RAD_PER_SEC_PER_RPM;
    let mut d_dry = VehicleDamageState {
        oil_level: 0.05,
        ..VehicleDamageState::default()
    };
    let out_dry = step_powertrain(&c3, &mut pt_dry, &mut d_dry, inp);
    assert!(
        out_dry.engine_torque_nm < 0.0,
        "dry sump (oil_level=0.05) must kill combustion & apply drag, got {:.1} Nm",
        out_dry.engine_torque_nm
    );

    // C. Mass-scaled damper impact fade (`RBR!0x0052e090` + `NGP!0x100599d0`) & top-mount/hub damage (`0x0053dd30`).
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let stage = flat_test_stage_with_surfaces(37, surfaces);
    let tyre = TyreCompound::default_for(StageSurface::Gravel);

    // Gentle 4 cm drop: stays well below `27000 * (mass / 1400)` -> zero damper fade & zero top-mount damage.
    let mut sim_soft = VehicleSim::new(c3.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..90 {
        sim_soft.step_fixed(&stage, CarInputs::default(), dt);
    }
    sim_soft.state.cog_pos_phys.z += 0.04;
    for _ in 0..180 {
        sim_soft.step_fixed(&stage, CarInputs::default(), dt);
    }
    assert!(
        sim_soft.state.damage.damper_fade.iter().all(|&f| f == 0.0)
            && sim_soft.state.damage.top_mount_damage.iter().all(|&d| d == 0.0),
        "gentle 4 cm hop must NOT accumulate damper fade ({:?}) or top-mount damage ({:?})",
        sim_soft.state.damage.damper_fade,
        sim_soft.state.damage.top_mount_damage
    );

    // Severe 4.2 m rally jump flat-landing (~9 m/s impact):
    // 1. Default C3 WRC gravel bumpstops (168/172.5 kN/m) slam past `27000 * (mass / 1400)` ->
    //    accumulates mass-scaled damper fade (`RBR!0x0052e090` `- c_damp * v`).
    let mut sim_hard = VehicleSim::new(c3.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..60 {
        sim_hard.step_fixed(&stage, CarInputs::default(), dt);
    }
    let baseline_camber_lf = sim_hard.state.wheels[0].camber_angle;
    sim_hard.state.cog_pos_phys.z += 7.0;
    for _ in 0..540 {
        sim_hard.step_fixed(&stage, CarInputs::default(), dt);
    }
    let max_fade = sim_hard
        .state
        .damage
        .damper_fade
        .iter()
        .copied()
        .fold(0.0f32, f32::max);
    assert!(
        max_fade > 0.01,
        "7.0 m jump flat-landing must trigger mass-scaled damper fade ({max_fade:.3})"
    );

    // 2. Stiff legal bumpstop setup (600 kN/m, within `r_gravel.lsp` `BumpStopStiffnessMax_NGP = 750000`)
    //    drives native `RBR!0x0053e6bf..0x0053e6ca` (`f_spring_bump + f_offset + c_damp * v_next`)
    //    above `32000 * (mass * 0.000714)` on landing rebound -> accumulates vertical top-mount damage
    //    (`0x0053e951..0x0053e9c5` -> `0x0053ab90`), while a gentle 4 cm hop stays undamaged.
    let mut c3_stiff = c3;
    for w in &mut c3_stiff.wheels {
        w.bumpstop_stiffness = 600_000.0;
    }
    let mut sim_stiff = VehicleSim::new(c3_stiff, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
    let neutral_drop = CarInputs {
        clutch: 1.0,
        ..CarInputs::default()
    };
    for _ in 0..60 {
        sim_stiff.step_fixed(&stage, neutral_drop, dt);
    }
    sim_stiff.state.cog_pos_phys.z += 4.2;
    for _ in 0..540 {
        sim_stiff.step_fixed(&stage, neutral_drop, dt);
    }
    let max_stiff_fade = sim_stiff
        .state
        .damage
        .damper_fade
        .iter()
        .copied()
        .fold(0.0f32, f32::max);
    let max_top = sim_stiff
        .state
        .damage
        .top_mount_damage
        .iter()
        .copied()
        .fold(0.0f32, f32::max);
    assert!(
        max_stiff_fade > 0.01 && max_top > 0.01,
        "4.2 m jump flat-landing on 600 kN/m bumpstop must trigger damper fade ({max_stiff_fade:.3}) & top-mount damage ({max_top:.3})"
    );

    // Direct hub bending damage (`RBR!0x0053ab00`) shifts LF wheel camber by `hub_damage * AxisInclinationDamageAngle_NGP`.
    let pre_hub_camber = sim_soft.state.wheels[0].camber_angle;
    sim_soft.state.damage.hub_damage[0] = -0.5;
    sim_soft.step_fixed(&stage, CarInputs::default(), dt);
    let post_hub_camber = sim_soft.state.wheels[0].camber_angle;
    assert!(
        (post_hub_camber - pre_hub_camber).abs() > 0.05 && baseline_camber_lf.is_finite(),
        "hub damage (-0.5) must visibly tilt LF spindle camber via 0x0053ab00: before={pre_hub_camber:.4} after={post_hub_camber:.4}"
    );
}

#[test]
fn p4p3_tyre_puncture_rim_handling_and_spare_wheel_change() {
    use rbr_physics::{
        ATMOSPHERIC_PRESSURE_PA, TyreCompound, TyrePunctureState, WheelId, flat_test_stage,
    };

    let stage = flat_test_stage(0);
    let empty = rbr_formats::lsp::LspDocument::parse_str("").unwrap();
    let cfg = CarPhysicsConfig::from_documents(
        "p4p3_test_car".to_string(),
        StageSurface::Tarmac,
        &empty,
        &empty,
        None,
        None,
    )
    .expect("default CarPhysicsConfig");
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let dt = rbr_physics::vehicle::FIXED_DT;

    // 1. Slow puncture bleeds pressure monotonically to Flat and collapses effective rolling radius onto the rim.
    let mut sim_flat = VehicleSim::new(cfg.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    let mut sim_ok = VehicleSim::new(cfg, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..120 {
        sim_flat.step_fixed(&stage, CarInputs::default(), dt);
        sim_ok.step_fixed(&stage, CarInputs::default(), dt);
    }
    let intact_radius = sim_flat.state.wheels[0].effective_radius_m;
    let intact_pressure = sim_flat.state.wheels[0].tyre_pressure_pa;
    // A2-O2-8: AuthenticNgp75 has no tyre puncture, air-leak deflation, or blowout radius collapse.
    sim_flat.inflict_puncture(WheelId::FrontLeft, false);
    assert_eq!(sim_flat.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    assert!(!sim_flat.state.any_puncture);

    sim_flat.state.linear_vel_phys = Vec3::new(0.0, -15.0, 0.0);
    for w in &mut sim_flat.state.wheels {
        w.angular_velocity = 15.0 / intact_radius;
    }
    let cruise = CarInputs {
        throttle: 0.35,
        auto_shift: true,
        ..CarInputs::default()
    };
    for _ in 0..600 {
        sim_flat.step_fixed(&stage, cruise, dt);
    }
    assert_eq!(sim_flat.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    assert!(
        (sim_flat.state.wheels[0].effective_radius_m - intact_radius).abs() < 1e-4
            && sim_flat.state.wheels[0].tyre_pressure_pa > ATMOSPHERIC_PRESSURE_PA + 50_000.0
            && intact_pressure > ATMOSPHERIC_PRESSURE_PA + 50_000.0,
        "A2-O2-8: tyres must stay intact at nominal radius ({:.3} vs {intact_radius:.3})",
        sim_flat.state.wheels[0].effective_radius_m
    );
    assert!(sim_flat.change_punctured_wheels().is_err());
    let _ = sim_ok;
}

#[test]
fn p4p3_clutch_thermal_wear_gearbox_crunch_hydrolock_and_weather_wetness() {
    use rbr_physics::drivetrain::{
        PowertrainState, PowertrainStepInput, RAD_PER_SEC_PER_RPM, VehicleDamageState,
        step_powertrain,
    };
    use rbr_physics::{SurfaceMaterial, TyreCompound, TyreDynamicState, TyreStepInput, step_tyre_forces};

    let empty = rbr_formats::lsp::LspDocument::parse_str("").unwrap();
    let cfg = CarPhysicsConfig::from_documents(
        "p4p3_mech".to_string(),
        StageSurface::Tarmac,
        &empty,
        &empty,
        None,
        None,
    )
    .expect("default CarPhysicsConfig");
    let dt = rbr_physics::vehicle::FIXED_DT;

    // 1. Sustained clutch slipping heats clutch plate > 200 C (473 K), causes thermal fade & wears clutch_health.
    let mut pt = PowertrainState::new(&cfg);
    let mut dmg = VehicleDamageState::default();
    pt.current_gear = 2;
    pt.target_gear = 2;
    for _ in 0..2_400 {
        pt.engine_omega = 5_800.0 * RAD_PER_SEC_PER_RPM;
        let _ = step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            PowertrainStepInput {
                wheel_omega: [2.0; 4],
                car_speed_mps: 0.6,
                throttle: 1.0,
                clutch: 0.45,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
    }
    // A2-O2-7: `NGP.dll!0x100473b0..0x100476fc` has no clutch thermal fade or slip-power wear.
    assert!(
        pt.clutch_thermal_fade == 0.0 && (dmg.clutch_health - 1.0).abs() < 1e-6,
        "A2-O2-7: sustained clutch slip must NOT thermally fade ({:.3}) or wear clutch_health ({:.3})",
        pt.clutch_thermal_fade,
        dmg.clutch_health
    );
    assert_eq!(dmg.clutch_damage_level(), 0);

    // 2. Unclutched H-shifter mismatch & forward Reverse slam crunch gearbox and wear gearbox_health.
    let mut pt_gb = PowertrainState::new(&cfg);
    let mut dmg_gb = VehicleDamageState::default();
    pt_gb.current_gear = 4;
    pt_gb.target_gear = 4;
    pt_gb.engine_omega = 3_000.0 * RAD_PER_SEC_PER_RPM;
    let _ = step_powertrain(
        &cfg,
        &mut pt_gb,
        &mut dmg_gb,
        PowertrainStepInput {
            wheel_omega: [60.0; 4],
            car_speed_mps: 19.0,
            throttle: 0.5,
            clutch: 0.0,
            auto_clutch: false,
            direct_gear: Some(0), // Slam Reverse while driving 19 m/s forward!
            dt,
            ..PowertrainStepInput::default()
        },
    );
    // `A2-O7-6` (`RBR!0x00506840`/`0x00537ae3`): direct H-shifter Reverse at 19 m/s unclutched
    // admits `target_gear == 0` with mismatch crunch & wear (no fabricated >3 m/s lockout).
    assert!(
        pt_gb.last_shift_crunched
            && dmg_gb.gearbox_health < 1.0
            && pt_gb.target_gear == 0,
        "A2-O7-6: unclutched high-speed forward direct Reverse slam must admit target_gear=0 and crunch (crunched={}, health={:.3}, target={})",
        pt_gb.last_shift_crunched,
        dmg_gb.gearbox_health,
        pt_gb.target_gear
    );

    // 3. A2-O2-6: retail RBR 1.02 + NGP 7.5 has no water-intake sputter or engine hydrolock.
    let mut pt_w = PowertrainState::new(&cfg);
    let mut dmg_w = VehicleDamageState::default();
    pt_w.engine_omega = 3_800.0 * RAD_PER_SEC_PER_RPM;
    for _ in 0..300 {
        let _ = step_powertrain(
            &cfg,
            &mut pt_w,
            &mut dmg_w,
            PowertrainStepInput {
                wheel_omega: [25.0; 4],
                car_speed_mps: 8.0,
                water_depth_m: 0.75,
                throttle: 0.85,
                auto_clutch: true,
                dt,
                ..PowertrainStepInput::default()
            },
        );
    }
    assert!(
        !dmg_w.hydrolocked && !pt_w.stalled && pt_w.water_intake_load == 0.0,
        "A2-O2-6: 0.75 m water must NOT hydrolock or stall engine: hydro={}, stalled={}, load={:.2}",
        dmg_w.hydrolocked,
        pt_w.stalled,
        pt_w.water_intake_load
    );

    // 4. Severe dry-jacket block overheat (`RBR!0x0050d870`, `D2-R2-1`: `t_low(600 K) = 60.8 kPa <
    //    turbo charge pressure`) induces progressive cylinder head-gasket wear under combustion load.
    let mut turbo_cfg = cfg.clone();
    turbo_cfg.engine.is_turbo = true;
    let mut pt_oh = PowertrainState::new(&turbo_cfg);
    let mut dmg_oh = VehicleDamageState {
        radiator_damage: 1.0,
        ..VehicleDamageState::default()
    };
    pt_oh.engine_coolant_mass_kg = 0.0;
    pt_oh.engine_coolant_temp_k = 415.0;
    pt_oh.engine_temp_k = 600.0;
    for _ in 0..60_000 {
        dmg_oh.engine_health = 1.0;
        pt_oh.engine_temp_k = 600.0;
        pt_oh.engine_omega = 4_200.0 * RAD_PER_SEC_PER_RPM;
        let _ = step_powertrain(
            &turbo_cfg,
            &mut pt_oh,
            &mut dmg_oh,
            PowertrainStepInput {
                wheel_omega: [40.0; 4],
                car_speed_mps: 14.0,
                throttle: 1.0,
                auto_clutch: true,
                dt,
                ..PowertrainStepInput::default()
            },
        );
    }
    assert!(
        dmg_oh.cylinder_damage.iter().all(|&c| c > 0.008),
        "600 K dry-block overheat must wear all 4 cylinders via RBR!0x0050d870: {:?}",
        dmg_oh.cylinder_damage
    );

    // 5. Dynamic weather road_wetness (`NGP.dll!0x10089ee0` + `RBR!0x00531c70`):
    //    dry slicks lose substantial grip in Heavy Rain (0.90) vs Dry (0.0), while wet compound retains grip!
    let tarmac = SurfaceMaterial::synthetic_tarmac();
    let mut slick = TyreCompound::default_for(StageSurface::Tarmac);
    slick.wetness_design = 0.0;
    slick.wet_slope[SurfaceType::Tarmac as usize] = -0.35;
    let mut wet_tyre = slick.clone();
    wet_tyre.wetness_design = 0.85;

    let eval_lat = |tyre: &TyreCompound, weather_wetness: f32| -> f32 {
        let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
        let r = tyre.outer_radius();
        let mut omega = 28.0 / r;
        let mut out = rbr_physics::TyreForces::default();
        for _ in 0..120 {
            out = step_tyre_forces(
                &TyreStepInput {
                    tyre,
                    surface: &tarmac,
                    normal_load_n: 4_000.0,
                    v_long: 28.0,
                    v_lat: -4.5,
                    wheel_omega: omega,
                    spin_angle: 0.0,
                    spin_inertia: 1.5,
                    drive_torque_nm: 0.0,
                    brake_torque_max_nm: 0.0,
                    radius: r,
                    pressure_pa: 210_000.0,
                    ambient_temp_k: 290.0,
                    weather_wetness,
                    tyre_heat_scale: 1.0,
                    camber_sin_left: 0.0,
                    inclination_sin_outward: 0.0,
                    dt,
                },
                &mut st,
            );
            omega = out.next_wheel_omega;
        }
        out.force_lat
    };
    let slick_dry = eval_lat(&slick, 0.0);
    let slick_rain = eval_lat(&slick, 0.90);
    let wet_rain = eval_lat(&wet_tyre, 0.90);
    assert!(
        slick_dry > slick_rain * 1.25 && wet_rain > slick_rain * 1.15,
        "weather road_wetness must penalize dry slick in rain ({slick_dry:.0} -> {slick_rain:.0} N) while wet tyre retains grip ({wet_rain:.0} N)"
    );
}

#[test]
fn p4p3_btb_moveable_ksh_prop_hshifter_manual_clutch_and_ignition_starter() {
    use rbr_physics::{CollisionObjectKind, DynamicPropKind, TyreCompound, flat_test_stage};

    let mut stage = flat_test_stage(0);
    let prop_ext = Vec3::new(0.45, 0.35, 0.40);
    stage.add_synthetic_oriented_box(
        Vec3::new(0.0, -7.5, 0.40),
        prop_ext,
        0.0,
        0,
        CollisionObjectKind::BreakableProp {
            prop_id: 901,
            mass_kg: 32.0,
            very_soft: false,
        },
    );
    assert_eq!(stage.breakable_prop_spec_count(), 1);

    let empty = rbr_formats::lsp::LspDocument::parse_str("").unwrap();
    let cfg = CarPhysicsConfig::from_documents(
        "p4p3_prop_hshift".to_string(),
        StageSurface::Tarmac,
        &empty,
        &empty,
        None,
        None,
    )
    .expect("default CarPhysicsConfig");
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let dt = rbr_physics::vehicle::FIXED_DT;

    // 1. Knock BTB `CollisionModel=1 / Moveable=1` KSH prop -> spawns 6-DOF tumbling DynamicPropBody
    //    preserving exact BreakablePropSpec geometry, launches, and settles cleanly on terrain!
    let mut sim = VehicleSim::new(cfg.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..90 {
        sim.step_fixed(&stage, CarInputs::default(), dt);
    }
    sim.state.linear_vel_phys = Vec3::new(0.0, -16.0, 0.0);
    for w in &mut sim.state.wheels {
        w.angular_velocity = 16.0 / w.effective_radius_m;
    }
    let drive = CarInputs {
        throttle: 0.6,
        auto_shift: true,
        ..CarInputs::default()
    };
    for _ in 0..240 {
        sim.step_fixed(&stage, drive, dt);
    }
    assert_eq!(
        sim.state.broken_props_count, 1,
        "driving into BTB moveable KSH prop must knock it loose"
    );
    assert_eq!(sim.dynamic_props.len(), 1);
    let p = &sim.dynamic_props[0];
    assert_eq!(p.kind, DynamicPropKind::BreakableProp);
    assert!(
        (p.half_extents - prop_ext).length() < 1e-4,
        "spawned dynamic prop must preserve exact KSH colBox half_extents: {:?} vs {:?}",
        p.half_extents,
        prop_ext
    );
    // Let the knocked prop fly and settle on terrain.
    for _ in 0..900 {
        sim.step_fixed(&stage, CarInputs::default(), dt);
    }
    assert!(
        sim.dynamic_props[0].pos_phys.y < -10.0 && sim.dynamic_props[0].settled,
        "knocked BTB prop should fly forward and settle: pos={:?} settled={}",
        sim.dynamic_props[0].pos_phys,
        sim.dynamic_props[0].settled
    );

    // 2. Manual clutch stall + direct H-shifter gates + 80 Nm Ignition Starter (`NGP.dll!0x10045770`).
    let mut sim_m = VehicleSim::new(cfg, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..90 {
        sim_m.step_fixed(&stage, CarInputs::default(), dt);
    }
    // Select 3rd gear via direct H-shifter gate with clutch depressed.
    let select_3rd = CarInputs {
        clutch: 1.0,
        manual_clutch: true,
        auto_shift: false,
        direct_gear: Some(4),
        ..CarInputs::default()
    };
    for _ in 0..90 {
        sim_m.step_fixed(&stage, select_3rd, dt);
    }
    assert_eq!(sim_m.state.gear_idx, 4, "H-shifter gate Some(4) must engage 3rd gear");

    // Dump clutch at standstill in 3rd gear with brakes held -> stalls engine!
    let stall_in = CarInputs {
        brake: 1.0,
        clutch: 0.0,
        manual_clutch: true,
        auto_shift: false,
        direct_gear: Some(4),
        ..CarInputs::default()
    };
    for _ in 0..360 {
        sim_m.step_fixed(&stage, stall_in, dt);
    }
    assert!(
        sim_m.state.stalled && sim_m.state.engine_rpm < 300.0,
        "dumping manual clutch at standstill in 3rd gear must stall engine: stalled={} rpm={:.0}",
        sim_m.state.stalled,
        sim_m.state.engine_rpm
    );

    // Release H-shifter gate back to Neutral (`Some(1)`): engine must stay stalled WITHOUT starter!
    let neutral_no_start = CarInputs {
        clutch: 0.0,
        manual_clutch: true,
        auto_shift: false,
        direct_gear: Some(1),
        ignition_starter: false,
        ..CarInputs::default()
    };
    for _ in 0..150 {
        sim_m.step_fixed(&stage, neutral_no_start, dt);
    }
    assert_eq!(sim_m.state.gear_idx, 1, "H-shifter release Some(1) must select Neutral");
    assert!(
        sim_m.state.stalled,
        "stalled engine in manual-clutch mode must NOT self-crank without ignition_starter"
    );

    // Hold Ignition Starter (`X` key -> `ignition_starter = true`) in Neutral:
    // NGP's `0.5..=2.5 s` hold window delays crank start until 0.5 s, then cranks up to 80 N·m and fires!
    let crank_in = CarInputs {
        clutch: 0.0,
        manual_clutch: true,
        auto_shift: false,
        direct_gear: Some(1),
        ignition_starter: true,
        ..CarInputs::default()
    };
    for _ in 0..60 {
        sim_m.step_fixed(&stage, crank_in, dt);
    }
    assert!(
        !sim_m.state.starter_active,
        "ignition starter must not crank before NGP 0.5 s hold threshold"
    );
    for _ in 0..360 {
        sim_m.step_fixed(&stage, crank_in, dt);
    }
    assert!(
        !sim_m.state.stalled && sim_m.state.engine_rpm > 750.0,
        "holding ignition_starter in Neutral for 1.4 s must crank and restart engine: stalled={} rpm={:.0}",
        sim_m.state.stalled,
        sim_m.state.engine_rpm
    );
}

#[test]
fn apply_setup_respects_car_specific_ngp_bumpstop_ranges() {
    let Some(root) = game_root() else {
        return;
    };
    if !root.join("Physics/Abarth Grande Punto S2000/r_tarmac.lsp").is_file() {
        return;
    }
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let pack = rbr_physics::list_physics_packs(&root)
        .into_iter()
        .find(|p| p.name == "Abarth Grande Punto S2000")
        .expect("Abarth Grande Punto S2000 pack");
    let mut cfg = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, StageSurface::Tarmac)
        .expect("load Abarth Grande Punto S2000 tarmac");

    // 650,000 is above the old hardcoded 600,000 default but valid for Abarth (max 750,000).
    let valid_setup = rbr_formats::setup::CarSetupDoc {
        bumpstop_stiffness_front_ngp: Some(650_000.0),
        ..Default::default()
    };
    cfg.apply_setup(&valid_setup);
    assert!(
        (cfg.wheels[0].bumpstop_stiffness - 650_000.0).abs() < 1.0,
        "expected 650,000 N/m preserved, got {}",
        cfg.wheels[0].bumpstop_stiffness
    );

    // 760,000 exceeds Abarth's 750,000 max and must clamp to 750,000 (not 600,000).
    let over_setup = rbr_formats::setup::CarSetupDoc {
        bumpstop_stiffness_front_ngp: Some(760_000.0),
        ..Default::default()
    };
    cfg.apply_setup(&over_setup);
    assert!(
        (cfg.wheels[0].bumpstop_stiffness - 750_000.0).abs() < 1.0,
        "expected 760,000 N/m clamped to 750,000, got {}",
        cfg.wheels[0].bumpstop_stiffness
    );
}

#[test]
fn audit_pass1_ngp75_tyres_clutch_mech_diff_mass_damage_and_brake_init() {
    use rbr_physics::{
        CarPhysicsConfig, DamageZone, DiffType, DrivetrainType, PowertrainState,
        PowertrainStepInput, StageSurface, SurfaceDatabase, TyreCompound, VehicleDamageState,
        apply_zone_impact_damage_for_mass, step_powertrain,
    };

    // H1: NGP 7.5 rev 779 7 tyre compounds overlaid over vanilla tyres.lsp.
    let t0 = TyreCompound::ngp75_compound(0);
    assert_eq!(t0.cornering_stiffness[0], 60_000.0);
    assert_eq!(t0.cornering_stiffness[7], 161_800.0);
    assert_eq!(t0.wet_slope[2], -0.075);
    assert_eq!(t0.rubber_wear_temp_factor[7], 0.65);
    assert_eq!(t0.peak_slip_angle[0], 0.14);
    assert_eq!(t0.peak_slip_angle[7], 0.306);
    let t3 = TyreCompound::ngp75_compound(3);
    assert_eq!(t3.sidewall_height, 0.133);
    assert_eq!(t3.peak_slip_ratio[0], 0.35);
    assert_eq!(t3.stiffness_pressure_factor, [0.5, 0.9, 1.1, 1.2]);
    let t6 = TyreCompound::ngp75_compound(6);
    assert_eq!(t6.rubber_grip_temp_factor, [1.0; 8]);
    assert_eq!(t6.peak_slip_ratio[0], 0.30);
    if let Some(root) = game_root() {
        let db = SurfaceDatabase::load_from_game_root(&root).expect("load SurfaceDatabase");
        assert_eq!(db.tyres.len(), 7);
        assert_eq!(db.tyres[0].cornering_stiffness[7], 161_800.0);
        assert_eq!(db.tyres[3].sidewall_height, 0.133);
        assert_eq!(db.tyres[6].peak_slip_ratio[0], 0.30);
    }

    // H2: Auto-clutch engages linearly over 0.85..0.95 * idle_omega (NOT 195..270 rad/s).
    let empty_lsp = rbr_formats::lsp::LspDocument::parse_str("((\"Car\" ()))").unwrap();
    let mut cfg = CarPhysicsConfig::from_documents(
        "TestWrc".to_string(),
        StageSurface::Tarmac,
        &empty_lsp,
        &empty_lsp,
        None,
        None,
    )
    .unwrap();
    cfg.engine.is_ngp_engine = true;
    cfg.engine.idle_rpm = 1_000.0;
    let idle_omega = cfg.engine.idle_rpm * std::f32::consts::TAU / 60.0;
    let mut pt = PowertrainState::new(&cfg);
    // M2: Stage-start initial brake temp = (low + 2 * mid) / 3.
    let expected_brake_k =
        (cfg.drive.brake_fade.temp_low_k + 2.0 * cfg.drive.brake_fade.temp_mid_k) / 3.0;
    assert!(
        (pt.brake_surf_temp_k[0] - expected_brake_k).abs() < 1e-3
            && (pt.brake_core_temp_k[0] - expected_brake_k).abs() < 1e-3,
        "M2 initial brake temp mismatch: got {} vs {}",
        pt.brake_surf_temp_k[0],
        expected_brake_k
    );
    let mut dmg = VehicleDamageState::default();
    // At midpoint 0.90 * idle_omega, target auto-clutch pedal is exactly 0.5 (linear).
    pt.engine_omega = idle_omega * 0.90;
    pt.auto_clutch_pedal = 0.0;
    let _ = step_powertrain(
        &cfg,
        &mut pt,
        &mut dmg,
        PowertrainStepInput {
            wheel_omega: [0.0; 4],
            throttle: 0.0,
            auto_clutch: true,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    assert!(
        (pt.auto_clutch_pedal - 0.5).abs() < 0.02,
        "H2 midpoint auto_clutch_pedal must be ~0.5 at 0.90*idle_omega, got {}",
        pt.auto_clutch_pedal
    );
    // Above 0.95 * idle_omega (e.g. 1200 RPM = 125.7 rad/s), auto-clutch must be fully engaged (0.0).
    pt.engine_omega = idle_omega * 1.20;
    pt.auto_clutch_pedal = 0.0;
    let _ = step_powertrain(
        &cfg,
        &mut pt,
        &mut dmg,
        PowertrainStepInput {
            wheel_omega: [2.0; 4],
            throttle: 0.5,
            auto_clutch: true,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    assert_eq!(
        pt.auto_clutch_pedal, 0.0,
        "H2 auto_clutch must be fully released above 0.95*idle_omega"
    );

    // H3: Mechanical LSD applies 0.5 transfer factor (no 2x over-lock / reverse torque >50% lock)
    //     and drops to preload on 1-wheel lift (T_min = 0).
    let mut fwd = cfg.clone();
    fwd.drive.drivetrain = DrivetrainType::Fwd;
    fwd.drive.front_diff.kind = DiffType::Mechanical;
    fwd.drive.front_diff.lock_accel = 0.70;
    fwd.drive.front_diff.preload_torque = 25.0;
    let mut pt_m = PowertrainState::new(&fwd);
    pt_m.current_gear = 2;
    pt_m.target_gear = 2;
    pt_m.gear_sync_dirty = false;
    pt_m.engine_omega = 30.0 * fwd.drive.total_ratio(2);
    pt_m.last_wheel_reaction_torque_nm = None;
    let out_eq = step_powertrain(
        &fwd,
        &mut pt_m,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [40.0, 20.0, 20.0, 20.0],
            throttle: 1.0,
            car_speed_mps: 10.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let axle_t = out_eq.wheel_drive_torque[0] + out_eq.wheel_drive_torque[1];
    assert!(axle_t > 200.0, "expected positive drive torque, got {axle_t}");
    assert!(
        out_eq.wheel_drive_torque[0] > 0.0
            && (out_eq.wheel_drive_torque[0] / axle_t - 0.15).abs() < 0.02
            && (out_eq.wheel_drive_torque[1] / axle_t - 0.85).abs() < 0.02,
        "H3 70% mechanical LSD equal-grip must split 15%/85%, got {:.1}/{:.1} (total {axle_t:.1})",
        out_eq.wheel_drive_torque[0],
        out_eq.wheel_drive_torque[1]
    );
    // 1-wheel lift: FL airborne (0 Nm reaction), FR grounded (600 Nm) -> transfer drops to preload (25 Nm).
    pt_m.engine_omega = 400.0;
    pt_m.last_wheel_reaction_torque_nm = Some([0.0, 600.0, 0.0, 0.0]);
    let out_lift = step_powertrain(
        &fwd,
        &mut pt_m,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [40.0, 20.0, 20.0, 20.0],
            throttle: 1.0,
            car_speed_mps: 10.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let diff_half = 0.5 * (out_lift.wheel_drive_torque[1] - out_lift.wheel_drive_torque[0]);
    assert!(
        (diff_half - 25.0).abs() < 1.0,
        "H3 1-wheel lift must fall back to preload (25 Nm), got {diff_half:.2} Nm"
    );

    // H4: Body-collision impact thresholds scale by car_mass * 0.000714.
    let mut dmg_light = VehicleDamageState::default();
    let mut dmg_heavy = VehicleDamageState::default();
    // 900 kg -> threshold = 500 * 0.6426 = 321.3 N·s; 1400 kg -> threshold = 500 N·s.
    let _ = apply_zone_impact_damage_for_mass(DamageZone::FrontCenter, 400.0, 900.0, &mut dmg_light);
    let _ = apply_zone_impact_damage_for_mass(DamageZone::FrontCenter, 400.0, 1_400.0, &mut dmg_heavy);
    assert!(
        dmg_light.radiator_damage > 0.0 && dmg_heavy.radiator_damage == 0.0,
        "H4 mass-scaled threshold: light={} heavy={}",
        dmg_light.radiator_damage,
        dmg_heavy.radiator_damage
    );

    // H5: Clutch capacity has no 0.1 floor on clutch_health (zero health -> zero drive torque).
    let mut pt_c = PowertrainState::new(&cfg);
    pt_c.engine_omega = 450.0;
    let mut dmg_zero_clutch = VehicleDamageState {
        clutch_health: 0.0,
        ..VehicleDamageState::default()
    };
    let out_zero = step_powertrain(
        &cfg,
        &mut pt_c,
        &mut dmg_zero_clutch,
        PowertrainStepInput {
            wheel_omega: [10.0; 4],
            throttle: 1.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    assert!(
        out_zero.wheel_drive_torque.iter().all(|t| t.abs() < 1e-4),
        "H5 dead clutch (health=0) must transmit 0 torque, got {:?}",
        out_zero.wheel_drive_torque
    );

    // R2-H1: Mechanical LSD subtracts outboard brake torque (eliminating 21.7x braking over-lock
    // and clutch-in phantom lock) while allowing left-foot braking to load an airborne Torsen wheel.
    let mut brk_cfg = fwd.clone();
    brk_cfg.drive.front_diff.kind = DiffType::Mechanical;
    brk_cfg.drive.front_diff.lock_accel = 0.50;
    brk_cfg.drive.front_diff.lock_decel = 0.50;
    brk_cfg.drive.front_diff.preload_torque = 25.0;
    brk_cfg.drive.max_brake_pressure_front = 5_000_000.0;
    // Measure actual front brake torque produced at `brake = 1.0`, `omega = [55, 45, 50, 50] rad/s`.
    let mut pt_probe = PowertrainState::new(&brk_cfg);
    pt_probe.engine_omega = 300.0;
    let probe = step_powertrain(
        &brk_cfg,
        &mut pt_probe,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [55.0, 45.0, 50.0, 50.0],
            brake: 1.0,
            clutch: 1.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let t_brk_fl = probe.wheel_brake_torque_max[0];
    let t_brk_fr = probe.wheel_brake_torque_max[1];
    assert!(t_brk_fl > 300.0 && t_brk_fr > 300.0, "expected substantial brake torque, got {t_brk_fl}/{t_brk_fr}");
    // Clutch-depressed grounded braking: `base = +t_brk` (`T_drive = 0`), so `|base - t_brk| = 0`
    // and mechanical LSD transfer must fall back to `preload = 25 Nm` (zero phantom lock!).
    let mut pt_cb = PowertrainState::new(&brk_cfg);
    pt_cb.engine_omega = 300.0;
    pt_cb.last_wheel_reaction_torque_nm = Some([t_brk_fl, t_brk_fr, 0.0, 0.0]);
    let out_cb = step_powertrain(
        &brk_cfg,
        &mut pt_cb,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [55.0, 45.0, 50.0, 50.0],
            brake: 1.0,
            clutch: 1.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let transfer_cb = 0.5 * (out_cb.wheel_drive_torque[1] - out_cb.wheel_drive_torque[0]);
    assert!(
        (transfer_cb - 25.0).abs() < 1.0,
        "R2-H1 clutch-in braking must stay at preload (25 Nm), got {transfer_cb:.2} Nm"
    );
    // Grounded braking with `-100 Nm` engine braking per wheel: `base = t_brk + 100`, so
    // `reaction = 100 Nm` -> `bias_transfer = (3*100 - 100)/4 = 50 Nm` (not ~500+ Nm!).
    let mut pt_eb = PowertrainState::new(&brk_cfg);
    pt_eb.engine_omega = 300.0;
    pt_eb.last_wheel_reaction_torque_nm = Some([t_brk_fl + 100.0, t_brk_fr + 100.0, 0.0, 0.0]);
    let out_eb = step_powertrain(
        &brk_cfg,
        &mut pt_eb,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [55.0, 45.0, 50.0, 50.0],
            brake: 1.0,
            throttle: 0.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let transfer_eb = 0.5 * (out_eb.wheel_drive_torque[1] - out_eb.wheel_drive_torque[0]);
    assert!(
        (transfer_eb - 50.0).abs() < 2.0,
        "R2-H1 engine-braking + brake cancellation must yield ~50 Nm bias transfer, got {transfer_eb:.2} Nm"
    );
    // Airborne 1-wheel lift with left-foot braking (`FL` locked at omega=0, `base=0`, `t_brk > 300`;
    // `FR` grounded `base = -600`): static caliper loads Torsen well above preload (25 Nm)!
    let mut pt_lfb = PowertrainState::new(&brk_cfg);
    pt_lfb.current_gear = 2;
    pt_lfb.target_gear = 2;
    pt_lfb.engine_omega = 400.0;
    pt_lfb.last_wheel_reaction_torque_nm = Some([0.0, -600.0, 0.0, 0.0]);
    let out_lfb = step_powertrain(
        &brk_cfg,
        &mut pt_lfb,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [0.0, 20.0, 20.0, 20.0],
            throttle: 1.0,
            brake: 0.5,
            car_speed_mps: 10.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let transfer_lfb = 0.5 * (out_lfb.wheel_drive_torque[0] - out_lfb.wheel_drive_torque[1]);
    assert!(
        transfer_lfb > 60.0,
        "R2-H1 left-foot braking airborne wheel must load Torsen above preload (25 Nm), got {transfer_lfb:.2} Nm"
    );

    // R2-M1: Stock car (`is_ngp_engine == false`) uses vanilla `200..275 rad/s` auto-clutch,
    // `900.0 Nm` clutch capacity, and `40.0 rad/s` alive threshold.
    let mut stock = cfg.clone();
    stock.engine.is_ngp_engine = false;
    stock.engine.idle_rpm = 1_000.0;
    stock.engine.max_torque_nm = 600.0;
    let mut pt_st = PowertrainState::new(&stock);
    pt_st.engine_omega = 237.5; // midpoint of vanilla 200..275 rad/s (well above NGP 0.95*idle)
    pt_st.auto_clutch_pedal = 0.0;
    let _ = step_powertrain(
        &stock,
        &mut pt_st,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [0.0; 4],
            throttle: 0.5,
            auto_clutch: true,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    assert!(
        (pt_st.auto_clutch_pedal - 0.5).abs() < 0.02,
        "R2-M1 stock car auto-clutch must be ~0.5 at 237.5 rad/s, got {}",
        pt_st.auto_clutch_pedal
    );
    // Stock clutch capacity capped at 900 Nm (not 3 * 600 = 1800 Nm).
    let mut pt_cap_stock = PowertrainState::new(&stock);
    pt_cap_stock.current_gear = 2;
    pt_cap_stock.target_gear = 2;
    pt_cap_stock.engine_omega = 500.0;
    let out_cap_stock = step_powertrain(
        &stock,
        &mut pt_cap_stock,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [0.0; 4],
            throttle: 1.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let ratio = stock.drive.total_ratio(2);
    let eta = 1.0 - stock.engine.drivetrain_loss;
    let total_stock_tq: f32 = out_cap_stock.wheel_drive_torque.iter().sum();
    assert!(
        (total_stock_tq - 900.0 * ratio * eta).abs() < 50.0,
        "R2-M1 stock clutch cap must clamp near 900*ratio*eta ({:.1}), got {:.1}",
        900.0 * ratio * eta,
        total_stock_tq
    );
    // Stock `CEngine::IsAlive` (`RBR!0x0050ecfe`) alive-omega threshold stays at 40.0 rad/s
    // (not NGP `0.375 * idle_omega = 78.5 rad/s`): with `oil_pump_health = 0.0` and `omega_smooth = 60.0`,
    // stock stays alive (`engine_torque_nm > 0`) while NGP shuts down (`engine_torque_nm <= 0`)!
    let mut high_idle_stock = stock.clone();
    high_idle_stock.engine.idle_rpm = 2_000.0;
    let mut high_idle_ngp = high_idle_stock.clone();
    high_idle_ngp.engine.is_ngp_engine = true;
    let mut pt_alive_stock = PowertrainState::new(&high_idle_stock);
    let mut pt_alive_ngp = PowertrainState::new(&high_idle_ngp);
    let mut dmg_alive_stock = VehicleDamageState::default();
    let mut dmg_alive_ngp = VehicleDamageState::default();
    let alive_in = PowertrainStepInput {
        clutch: 1.0,
        auto_clutch: false,
        throttle: 1.0,
        dt: 0.02,
        ..PowertrainStepInput::default()
    };
    for _ in 0..30 {
        pt_alive_stock.engine_omega = 60.0;
        pt_alive_ngp.engine_omega = 60.0;
        let _ = step_powertrain(&high_idle_stock, &mut pt_alive_stock, &mut dmg_alive_stock, alive_in);
        let _ = step_powertrain(&high_idle_ngp, &mut pt_alive_ngp, &mut dmg_alive_ngp, alive_in);
    }
    dmg_alive_stock.oil_pump_health = 0.0;
    dmg_alive_ngp.oil_pump_health = 0.0;
    pt_alive_stock.stalled = false;
    pt_alive_ngp.stalled = false;
    pt_alive_stock.engine_omega = 60.0;
    pt_alive_ngp.engine_omega = 60.0;
    let out_alive_stock = step_powertrain(&high_idle_stock, &mut pt_alive_stock, &mut dmg_alive_stock, alive_in);
    let out_alive_ngp = step_powertrain(&high_idle_ngp, &mut pt_alive_ngp, &mut dmg_alive_ngp, alive_in);
    assert!(
        out_alive_stock.engine_torque_nm > out_alive_ngp.engine_torque_nm + 50.0,
        "R2-M1 stock alive threshold (40 rad/s) must keep firing at 60 rad/s while NGP (0.375*idle=78.5) cuts off: stock_tq={:.1} ngp_tq={:.1}",
        out_alive_stock.engine_torque_nm,
        out_alive_ngp.engine_torque_nm
    );

    // R2-M2: Viscous diff retains `lock_accel` under coast/decel even when `lock_decel == 0.0`.
    let mut visc = fwd.clone();
    visc.drive.front_diff.kind = DiffType::Viscous;
    visc.drive.front_diff.lock_accel = 0.50;
    visc.drive.front_diff.lock_decel = 0.0;
    visc.drive.front_diff.preload_torque = 0.0;
    let mut pt_v = PowertrainState::new(&visc);
    pt_v.current_gear = 2;
    pt_v.target_gear = 2;
    pt_v.engine_omega = 300.0;
    let out_v = step_powertrain(
        &visc,
        &mut pt_v,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            wheel_omega: [60.0, 20.0, 20.0, 20.0],
            throttle: 0.0,
            car_speed_mps: 15.0,
            auto_clutch: false,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        },
    );
    let visc_axle = out_v.wheel_drive_torque[0] + out_v.wheel_drive_torque[1];
    let visc_transfer = 0.5 * (out_v.wheel_drive_torque[1] - out_v.wheel_drive_torque[0]);
    assert!(
        visc_axle < -10.0 && visc_transfer > 100.0,
        "R2-M2 viscous diff must lock on decel (axle={visc_axle:.1}, transfer={visc_transfer:.1})"
    );
    let _ = StageSurface::Tarmac;
}

#[test]
fn retail_car_mud_accumulation_cap_rewind_cfh_and_restart_lifecycle() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open_game_root");
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).expect("load SurfaceDatabase");
    let (car_name, car_src) =
        resolve_physics_for_car(&root, None, Some("Abarth Grande Punto S2000")).unwrap();
    let cfg_tarmac = CarPhysicsConfig::load(&vfs, &car_name, &car_src, StageSurface::Tarmac).unwrap();
    let cfg_gravel = CarPhysicsConfig::load(&vfs, &car_name, &car_src, StageSurface::Gravel).unwrap();
    let tyre_tarmac = surfaces.tyre_for_surface(StageSurface::Tarmac);
    let tyre_gravel = surfaces.tyre_for_surface(StageSurface::Gravel);
    let tarmac_stage = rbr_physics::flat_test_stage_with_surfaces(37, surfaces.clone());
    let gravel_stage = rbr_physics::flat_test_stage_with_surfaces(17, surfaces);
    let gas = CarInputs {
        throttle: 1.0,
        auto_shift: true,
        ..CarInputs::default()
    };

    // 1. Dry tarmac (`sink_depth == 0`, `road_wetness == 0`) keeps `car_mud_amount == 0.0`.
    let mut sim_tarmac =
        VehicleSim::new(cfg_tarmac, tyre_tarmac, &tarmac_stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..300 {
        sim_tarmac.step_fixed(&tarmac_stage, gas, rbr_physics::vehicle::FIXED_DT);
    }
    assert_eq!(
        sim_tarmac.state.car_mud_amount, 0.0,
        "dry tarmac must accumulate zero mud"
    );

    // 2. Loose gravel wheelspin accumulates mud monotonically and caps strictly at 0.9.
    let mut sim_gravel =
        VehicleSim::new(cfg_gravel, tyre_gravel, &gravel_stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..600 {
        sim_gravel.step_fixed(&gravel_stage, gas, rbr_physics::vehicle::FIXED_DT);
    }
    let mid_mud = sim_gravel.state.car_mud_amount;
    assert!(
        mid_mud > 1.0e-4 && mid_mud <= 0.9,
        "gravel launch must accumulate positive mud in (1e-4..=0.9], got {mid_mud}"
    );
    let snap_mid = sim_gravel.capture_snapshot();

    // Drive much further and verify cap at 0.9.
    sim_gravel.state.car_mud_amount = 0.8998;
    for _ in 0..900 {
        sim_gravel.step_fixed(&gravel_stage, gas, rbr_physics::vehicle::FIXED_DT);
    }
    assert!(
        sim_gravel.state.car_mud_amount <= 0.9 + 1e-6 && sim_gravel.state.car_mud_amount >= 0.8998,
        "mud must saturate cleanly at <= 0.9, got {}",
        sim_gravel.state.car_mud_amount
    );

    // 3. Quick Rewind snapshot restores exact earlier mud level.
    sim_gravel.restore_snapshot(&snap_mid);
    assert_eq!(sim_gravel.state.car_mud_amount, mid_mud);

    // 4. Call-for-Help (`reset_sim_time = false`) preserves mud; full restart zeroes it.
    sim_gravel.reset_to_pose(&gravel_stage, Vec3::ZERO, Vec3::NEG_Y, false);
    assert_eq!(
        sim_gravel.state.car_mud_amount, mid_mud,
        "Call-for-Help recovery must preserve car_mud_amount"
    );
    sim_gravel.reset(&gravel_stage);
    assert_eq!(
        sim_gravel.state.car_mud_amount, 0.0,
        "full stage restart must wash car_mud_amount to 0.0"
    );
}

#[test]
fn heldout_rerbr_wave2_physics_parity() {
    use rbr_physics::{SurfaceMaterial, SurfaceType, TyreCompound};
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let surfaces = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let dt = rbr_physics::vehicle::FIXED_DT;

    // RP-1: Raising StrutPlatformHeight by +30 mm on a real NGP car visibly raises settled 1G ride height.
    let c3 = load_named_pack("Citroen C3 WRC 2017", StageSurface::Gravel).unwrap();
    let mut c3_raised = c3.clone();
    let mut setup = c3_raised.extract_setup();
    for corner in &mut setup.corners {
        corner.strut_platform_height += 0.030;
    }
    c3_raised.apply_setup(&setup);
    let mut flat_db = SurfaceDatabase::default();
    let mut smooth_tarmac = SurfaceMaterial::synthetic_tarmac();
    smooth_tarmac.bump_amplitude = 0.0;
    flat_db.insert_material(smooth_tarmac);
    let stage = rbr_physics::flat_test_stage_with_surfaces(37, flat_db);
    let tyre_t = surfaces.tyre_for_surface(StageSurface::Tarmac);
    let settle = |cfg: CarPhysicsConfig| {
        let mut sim = VehicleSim::new(cfg, tyre_t.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
        let hold = CarInputs {
            brake: 1.0,
            ..CarInputs::default()
        };
        for _ in 0..450 {
            sim.step_fixed(&stage, hold, dt);
        }
        sim.state.cog_pos_phys.z
    };
    let z_base = settle(c3.clone());
    let z_raised = settle(c3_raised);
    let dz = z_raised - z_base;
    assert!(
        dz > 0.020 && dz < 0.045,
        "RP-1: +30 mm StrutPlatformHeight must raise settled 1G CoG height by ~30 mm (base={z_base:.4}, raised={z_raised:.4}, dz={dz:.4})"
    );

    // RP-2: NGP bit-3 oil friction subtracted BEFORE throttle blend + `< 0.95 * idle_omega` lug clamp.
    let rad = rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM;
    let w_mid = 3000.0 * rad;
    let tq_no_oil = rbr_physics::evaluate_engine_torque_ngp(&c3, w_mid, 0.5, 1.0, 1.0, 0.5, 0.0, false);
    let tq_with_oil = rbr_physics::evaluate_engine_torque_ngp(&c3, w_mid, 0.5, 1.0, 1.0, 0.5, 100.0, false);
    // Subtracted before `* throttle (0.5)` and `/ 1.05`: delta = 100 * 0.5 / 1.05 = 47.62 Nm.
    assert!(
        ((tq_no_oil - tq_with_oil) - (50.0 / 1.05)).abs() < 0.2,
        "RP-2: oil friction must subtract before throttle blend (delta={:.2})",
        tq_no_oil - tq_with_oil
    );
    let w_lug = (c3.engine.idle_rpm * 0.70) * rad;
    let tq_lug = rbr_physics::evaluate_engine_torque_ngp(&c3, w_lug, 1.0, 1.0, 1.0, 1.0, 0.0, false);
    assert!(
        tq_lug <= (0.05 * c3.engine.max_torque_nm) / 1.05 + 0.1,
        "RP-2: below min(104.72, 0.95*idle) must clamp torque to <= 0.05*MaxTorque (got {tq_lug:.1})"
    );

    // RP-4: NGP exponential saturation at T=27.4, S=100 yields ~0.500 (not linear 0.274).
    let (ffb_mid, _) = rbr_physics::FfbSettings::default().shape_output(27.4, 100.0, SurfaceType::Tarmac, 0.5);
    assert!(
        (ffb_mid - 0.500).abs() < 0.01,
        "RP-4: NGP exponential FFB at T=27.4, S=100 must be ~0.500 (got {ffb_mid:.4})"
    );

    // RP-5: NGP.dll extracts sidewall wet cooling p[10] on >= 80 materials; contact_conductance & cooling scale.
    let wet_cool_mats = (0u8..=255)
        .filter_map(|id| surfaces.get_material(id))
        .filter(|m| m.sidewall_wet_cooling > 0.01)
        .count();
    assert!(
        wet_cool_mats >= 80,
        "RP-5: expected >=80 NGP materials with non-zero p[10] sidewall_wet_cooling, got {wet_cool_mats}"
    );
    assert!((rbr_physics::contact_conductance(50_000.0) - 0.50).abs() < 1e-5);
    assert!((rbr_physics::contact_conductance(200_000.0) - 1.20).abs() < 1e-5);
    let mut st_dry_sw = rbr_physics::TyreDynamicState::new(350.0);
    let mut st_wet_sw = rbr_physics::TyreDynamicState::new(350.0);
    for _ in 0..300 {
        rbr_physics::step_tyre_thermal_full(&tyre_t, &mut st_dry_sw, 0, 0.315, 0.025, 150_000.0, 0.0, 0.0, 25.0, 80.0, 0.0, 0.0, 293.15, 1.0, 0.01);
        rbr_physics::step_tyre_thermal_full(&tyre_t, &mut st_wet_sw, 0, 0.315, 0.025, 150_000.0, 0.0, 1.0, 25.0, 80.0, 0.0, 0.0, 293.15, 1.0, 0.01);
    }
    assert!(
        st_wet_sw.carcass_temp_k < st_dry_sw.carcass_temp_k - 0.15,
        "RP-5: p[10] sidewall wet cooling must cool carcass faster in contact ({:.2} vs {:.2} K)",
        st_wet_sw.carcass_temp_k,
        st_dry_sw.carcass_temp_k
    );

    // RP-6 & RP-7 & RP-12: Snow tread_coverage=0.50 doubles contact pressure/sinkage; no -42% hydroplaning drop;
    // locked-wheel mu_k_long tracks CrnMyFct under heavy load.
    let snow_tyre = TyreCompound::ngp75_compound(6);
    let mut full_cov_snow = snow_tyre.clone();
    full_cov_snow.tread_coverage = 1.0;
    let mut deep_snow = SurfaceMaterial::synthetic_snow();
    deep_snow.soil_thickness = 0.08;
    let tf_half = rbr_physics::evaluate_tyre_forces(&snow_tyre, &deep_snow, 3_500.0, 15.0, 0.0, 15.0 / 0.315, 0.315);
    let tf_full = rbr_physics::evaluate_tyre_forces(&full_cov_snow, &deep_snow, 3_500.0, 15.0, 0.0, 15.0 / 0.315, 0.315);
    assert!(
        tf_half.sink_depth_m > tf_full.sink_depth_m * 1.8,
        "RP-6: tread_coverage=0.50 must ~double contact pressure & sinkage ({:.5} vs {:.5} m)",
        tf_half.sink_depth_m,
        tf_full.sink_depth_m
    );
    let mut wet_tarmac = SurfaceMaterial::synthetic_tarmac();
    wet_tarmac.wetness = 1.0;
    let mut worn_state = rbr_physics::TyreDynamicState::new(tyre_t.optimal_temp_k);
    worn_state.sector_wear = [1.0; 8];
    let dry_tarmac_tyre = TyreCompound::ngp75_compound(0);
    let mut fresh_state = rbr_physics::TyreDynamicState::new(dry_tarmac_tyre.optimal_temp_k);
    let probe_wet = |speed_mps: f32, st: &mut rbr_physics::TyreDynamicState| {
        rbr_physics::step_tyre_forces(
            &rbr_physics::TyreStepInput {
                tyre: &dry_tarmac_tyre,
                surface: &wet_tarmac,
                normal_load_n: 4_000.0,
                v_long: speed_mps,
                v_lat: 0.0,
                wheel_omega: speed_mps / 0.315,
                spin_angle: 0.0,
                spin_inertia: 1e6,
                drive_torque_nm: 0.0,
                brake_torque_max_nm: 0.0,
                radius: 0.315,
                pressure_pa: 200_000.0,
                ambient_temp_k: 293.15,
                weather_wetness: 1.0,
                tyre_heat_scale: 1.0,
                camber_sin_left: 0.0,
                inclination_sin_outward: 0.0,
                dt,
            },
            st,
        )
        .effective_mu
    };
    let mu_60 = probe_wet(60.0 / 3.6, &mut fresh_state);
    let mu_180 = probe_wet(180.0 / 3.6, &mut worn_state);
    assert!(
        mu_180 > mu_60 * 0.85,
        "RP-7: NGP 7.5 has no invented -42% hydroplaning drop (mu_60={mu_60:.3}, mu_180_worn={mu_180:.3})"
    );
    assert!((snow_tyre.wear_factor[2] - 1.05).abs() < 1e-5, "RP-7: snow WearFtr_T2 must be 1.05");
    // RP-12: Heavy-load (15 kN) locked-wheel braking uses CrnMyFct (~0.55) instead of TrctMyFct (~0.99).
    let tf_lock = rbr_physics::evaluate_tyre_forces(
        &dry_tarmac_tyre,
        &SurfaceMaterial::synthetic_tarmac(),
        15_000.0,
        25.0,
        0.0,
        0.0,
        0.315,
    );
    let locked_mu = tf_lock.force_long.abs() / 15_000.0;
    assert!(
        locked_mu < 0.85,
        "RP-12: 15 kN locked-wheel kinetic mu must follow CrnMyFct drop (<0.85), got {locked_mu:.3}"
    );

    // RP-10: Faded low-speed bump damping floors at 400 N·s/m; bumpstop rebound is uncapped.
    let mut w_damp = c3.wheels[0];
    w_damp.damp_bump_ls = 500.0;
    w_damp.bump_hs_break = 5.0;
    let se_faded = w_damp.evaluate_suspension(w_damp.inner_bump_pos + 0.05, -0.05, 1.0);
    assert!(
        (se_faded.damper_coeff_ns_m - 400.0).abs() < 1e-3,
        "RP-10: faded bump LS damping must floor at 400 N·s/m (got {})",
        se_faded.damper_coeff_ns_m
    );
    let se_bs = w_damp.evaluate_suspension(
        w_damp.inner_bump_pos - w_damp.strut_platform_height - 0.002,
        2.0,
        0.0,
    );
    assert!(
        se_bs.bumpstop_damp_n.abs() > se_bs.bumpstop_spring_n,
        "RP-10: NGP patches out vanilla bumpstop rebound spring-force cap (damp={} vs spring={})",
        se_bs.bumpstop_damp_n,
        se_bs.bumpstop_spring_n
    );

    // RP-11: Live inv_arm/inv_rack + signed SteeringRackRatio yields consistent opposing FFB polarity
    // across BOTH positive-rack (VW Polo GTI R5) and negative-rack (Subaru Impreza N14 N4) cars.
    for pack_name in ["VW Polo GTI R5", "Subaru Impreza N14 N4"] {
        let Some(cfg) = load_named_pack(pack_name, StageSurface::Tarmac) else {
            continue;
        };
        let pose = cfg.wheels[0].strut.solve(0.22, 0.02);
        assert!(
            pose.inv_arm.abs() > 1.0 && pose.inv_rack.abs() > 0.5,
            "RP-11: {pack_name} must solve non-zero inv_arm/inv_rack ({}, {})",
            pose.inv_arm,
            pose.inv_rack
        );
        let mut sim = VehicleSim::new(cfg, tyre_t.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
        for _ in 0..120 {
            sim.step_fixed(&stage, CarInputs { brake: 0.5, ..CarInputs::default() }, dt);
        }
        sim.state.linear_vel_phys = Vec3::new(0.0, -20.0, 0.0);
        for (i, w) in sim.state.wheels.iter_mut().enumerate() {
            w.angular_velocity = 20.0 / sim.config.wheels[i].radius;
        }
        for _ in 0..180 {
            sim.step_fixed(&stage, CarInputs { throttle: 0.3, steer: 0.45, auto_shift: true, ..CarInputs::default() }, dt);
        }
        assert!(
            sim.state.ffb_output < -0.10,
            "RP-11: {pack_name} left turn must produce negative opposing FFB (got {:.3})",
            sim.state.ffb_output
        );
    }

    // RP-14: Airborne free-spinning car below 5 rad/s experiences zero artificial angular damping.
    let mut sim_spin = VehicleSim::new(c3.clone(), tyre_t, &stage, Vec3::new(0.0, 0.0, 50.0), Vec3::NEG_Y);
    sim_spin.state.cog_pos_phys.z = 80.0;
    sim_spin.state.angular_vel_phys = Vec3::new(0.0, 0.0, 3.0);
    for _ in 0..300 {
        sim_spin.step_fixed(&stage, CarInputs::default(), dt);
    }
    assert!(
        (sim_spin.state.angular_vel_phys.z - 3.0).abs() < 0.02,
        "RP-14: free airborne spin at 3.0 rad/s (<5) must not decay artificially (got {:.4})",
        sim_spin.state.angular_vel_phys.z
    );

    // RP-15: Starter caps at 80 N·m, fades above 0.75 * idle_omega, and stops past 2.5 s hold.
    let mut pt_st = rbr_physics::PowertrainState::new(&c3);
    let mut dmg_st = rbr_physics::VehicleDamageState::default();
    pt_st.stalled = true;
    pt_st.low_rpm_steps = 120;
    pt_st.engine_omega = 0.0;
    let crank_step = |pt: &mut rbr_physics::PowertrainState, dmg: &mut rbr_physics::VehicleDamageState| {
        rbr_physics::step_powertrain(
            &c3,
            pt,
            dmg,
            rbr_physics::PowertrainStepInput {
                auto_clutch: false,
                ignition_starter: true,
                clutch: 1.0,
                dt,
                ..rbr_physics::PowertrainStepInput::default()
            },
        )
    };
    // 0.3 s hold -> still inactive.
    for _ in 0..90 {
        pt_st.engine_omega = 0.0;
        pt_st.stalled = true;
        crank_step(&mut pt_st, &mut dmg_st);
    }
    assert!(!pt_st.starter_active, "RP-15: starter must stay inactive before 0.5 s");
    // Advance to 1.0 s -> active, torque <= 80 N·m, health drains.
    let mut peak_tq = 0.0f32;
    for _ in 0..210 {
        pt_st.engine_omega = 0.0;
        pt_st.stalled = true;
        let out = crank_step(&mut pt_st, &mut dmg_st);
        peak_tq = peak_tq.max(out.engine_torque_nm);
    }
    let expected_stall_drag = 0.1 * c3.engine.max_torque_nm * if c3.engine.is_turbo { 0.5 } else { 1.0 };
    assert!(
        pt_st.starter_active
            && (peak_tq + expected_stall_drag) <= 80.1
            && (peak_tq + expected_stall_drag) >= 75.0
            && dmg_st.battery_health < 1.0,
        "RP-15/A2-O2-9: starter torque must cap at 80 N·m and drain battery_health (net={peak_tq:.1}, drag={expected_stall_drag:.1}, bat={:.4})",
        dmg_st.battery_health
    );
    // Past 2.5 s hold -> stops cranking.
    for _ in 0..500 {
        pt_st.engine_omega = 0.0;
        pt_st.stalled = true;
        crank_step(&mut pt_st, &mut dmg_st);
    }
    assert!(!pt_st.starter_active, "RP-15: starter must stop cranking after 2.5 s hold");
}

#[test]
fn stage_a_vs_stage_b_s2_1_wheel_gyroscopic_precession_on_real_xsara_and_lancer() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).expect("open game root");
    let stage = rbr_physics::flat_test_stage(0);
    let tyre_t = rbr_physics::TyreCompound::default_for(StageSurface::Tarmac);

    let packs = list_physics_packs(&root);
    for (pack, expected_rear_sign) in [("c_xsara", -1.0f32), ("m_lancer", 1.0f32)] {
        let pack_desc = packs
            .iter()
            .find(|p| p.model_hint.as_deref() == Some(pack))
            .unwrap_or_else(|| panic!("missing stock physics pack {pack}"));
        let cfg = CarPhysicsConfig::load(&vfs, &pack_desc.name, &pack_desc.source, StageSurface::Tarmac)
            .expect("load stock car physics");

        let run_case = |front_omega: f32,
                        rear_omega: f32,
                        init_ang_vel: Vec3,
                        steer: f32|
         -> Vec3 {
            let mut sim = VehicleSim::new(
                cfg.clone(),
                tyre_t.clone(),
                &stage,
                Vec3::new(0.0, 0.0, 20.0),
                Vec3::NEG_Y,
            );
            sim.state.cog_pos_phys.z = 20.0;
            sim.state.car_origin_phys.z = 20.0;
            sim.state.angular_vel_phys = init_ang_vel;
            sim.state.wheels[0].angular_velocity = front_omega;
            sim.state.wheels[1].angular_velocity = front_omega;
            sim.state.wheels[2].angular_velocity = rear_omega;
            sim.state.wheels[3].angular_velocity = rear_omega;
            sim.powertrain.current_gear = 1;
            sim.powertrain.target_gear = 1;
            sim.powertrain.gear_engaged = true;
            sim.step_fixed_once(
                &stage,
                CarInputs {
                    steer,
                    ..CarInputs::default()
                },
            );
            sim.state.angular_vel_phys - init_ang_vel
        };

        // 1. Rear wheels spinning + active left steer (fronts 0) reproduces retail `0x0053aef0`
        //    phantom rear steer-rate roll (`c_xsara` < 0, `m_lancer` > 0).
        let rear_a = run_case(0.0, 100.0, Vec3::ZERO, 1.0);
        let rear_zero = run_case(0.0, 0.0, Vec3::ZERO, 1.0);
        let delta_a = rear_a.y - rear_zero.y;
        assert!(
            delta_a * expected_rear_sign > 5e-4,
            "Retail 0x0053aef0 {pack}: expected phantom rear steer gyro sign {expected_rear_sign}, got delta_y={delta_a:.6}"
        );

        // 2. Front wheels spinning + active left steer injects outward right-roll (`delta_y < 0`).
        let front_a = run_case(100.0, 0.0, Vec3::ZERO, 1.0);
        assert!(
            front_a.y < -5e-4,
            "Front wheel steer-rate gyro on {pack} must be negative: got {:.6}",
            front_a.y
        );

        // 3. Body-yaw precession with zero steer stays finite and clean.
        let yaw_a = run_case(100.0, 100.0, Vec3::new(0.0, 0.0, 1.0), 0.0);
        assert!(yaw_a.is_finite());
    }
}

#[test]
fn retail_garage_ngp_features_als_prog_bumpstop_steering_lock_geometry_and_gears() {
    let Some(root) = game_root() else {
        return;
    };
    let vfs = RbrVfs::open_game_root(&root).unwrap();
    let packs = rbr_physics::list_physics_packs(&root);
    let load_pack = |name: &str, surface: StageSurface| -> Option<CarPhysicsConfig> {
        let p = packs.iter().find(|p| p.name == name)?;
        CarPhysicsConfig::load(&vfs, &p.name, &p.source, surface).ok()
    };

    // 1. `Citroen Xsara WRC 2006`: turbo (`als_enabled == true`), NO `0x20000` progressive bumpstops.
    if let Some(mut xsara) = load_pack("Citroen Xsara WRC 2006", StageSurface::Tarmac) {
        assert!(
            xsara.engine.is_turbo && xsara.engine.als_enabled,
            "Xsara WRC (Engine.Features_NGP=0) must have ALS enabled via turbo EngineType_NGP & 1"
        );
        assert!(!xsara.setup_ranges.has_progressive_bumpstops());
        assert!(!xsara.wheels[0].progressive_bumpstop);

        // Toggling Engine.Features_NGP bit 0 on a non-0x20000 car must NOT enable progressive bumpstops.
        let mut s = xsara.extract_setup();
        s.engine_features_ngp = 1;
        s.present.engine_features_ngp = true;
        xsara.apply_setup(&s);
        assert!(!xsara.wheels[0].progressive_bumpstop);
        assert!(xsara.engine.als_enabled);

        // Static geometry equilibrium solver responds physically to camber, toe, and ride height edits.
        let g0 = xsara.solve_static_geometry();
        assert!(g0.front_ride_height_mm > 50.0 && g0.front_ride_height_mm < 400.0);
        assert!(g0.rear_ride_height_mm > 50.0 && g0.rear_ride_height_mm < 400.0);
        assert!(g0.caster_deg[0] > 0.0 && g0.caster_deg[0] < 25.0);

        let mut s_raised = xsara.extract_setup();
        s_raised.corners[0].strut_platform_height = xsara.setup_ranges.corners[0].strut_platform_height.max;
        s_raised.corners[1].strut_platform_height = xsara.setup_ranges.corners[1].strut_platform_height.max;
        // Strut leans inward (KPI > 0); moving `WheelAxisInclination` toward `0.0` (`max`)
        // increases negative camber (`-0.87 deg` -> more negative).
        s_raised.corners[0].wheel_axis_inclination = xsara.setup_ranges.corners[0].wheel_axis_inclination.max;
        s_raised.corners[1].wheel_axis_inclination = xsara.setup_ranges.corners[1].wheel_axis_inclination.max;
        xsara.apply_setup(&s_raised);
        let g1 = xsara.solve_static_geometry();
        assert!(
            g1.front_ride_height_mm > g0.front_ride_height_mm + 1.0,
            "raising StrutPlatformHeight must increase front ride height: {:.1} -> {:.1}",
            g0.front_ride_height_mm,
            g1.front_ride_height_mm
        );
        assert!(
            g1.camber_deg[0] < g0.camber_deg[0] - 1.0,
            "increasing WheelAxisInclination toward 0 must add negative camber: {:.2} -> {:.2}",
            g0.camber_deg[0],
            g1.camber_deg[0]
        );

        // Gear torque curves (`CGearsPage`): Short < Medium < Long top speed.
        let (dg_lo, dg_hi) = xsara.setup_ranges.drop_gear_options;
        if dg_hi > dg_lo && dg_hi < u32::MAX {
            let short = xsara.compute_gear_torque_curves(dg_lo);
            let long = xsara.compute_gear_torque_curves(dg_hi);
            assert_eq!(short.len(), xsara.drive.forward_gear_count());
            assert!(
                long.last().unwrap().top_speed_kmh > short.last().unwrap().top_speed_kmh + 5.0,
                "Long drop gear ({:.1} km/h) must exceed Short ({:.1} km/h)",
                long.last().unwrap().top_speed_kmh,
                short.last().unwrap().top_speed_kmh
            );
        }
    }

    // 2. `Citroen C3 WRC 2017`: has BOTH `0x10000` (4-way DampersEnhanced) AND `0x20000` (ProgressiveBumpStops).
    if let Some(mut c3) = load_pack("Citroen C3 WRC 2017", StageSurface::Tarmac) {
        assert!(c3.setup_ranges.has_dampers_enhanced());
        assert!(c3.setup_ranges.has_bumpstop_settings());
        assert!(c3.setup_ranges.has_progressive_bumpstops());
        assert!(c3.wheels[0].progressive_bumpstop, "C3 WRC default Engine.Features_NGP=1 activates progressive bumpstops");
        assert!(c3.engine.als_enabled);

        let mut s = c3.extract_setup();
        s.engine_features_ngp = 0;
        s.present.engine_features_ngp = true;
        c3.apply_setup(&s);
        assert!(!c3.wheels[0].progressive_bumpstop, "clearing Engine.Features_NGP & 1 disables progressive bumpstops live");
        assert!(c3.engine.als_enabled, "clearing ProgressiveBumpStops must NOT disable turbo ALS");
    }

    // 3. `Ford Escort Mk V RS Cosworth GrpA`: valid `0.199` MaxSteeringLock must survive `apply_setup`.
    if let Some(mut escort) = load_pack("Ford Escort Mk V RS Cosworth GrpA", StageSurface::Tarmac) {
        assert!(escort.setup_ranges.max_steering_lock.min < 0.25);
        let mut s = escort.extract_setup();
        s.max_steering_lock = escort.setup_ranges.max_steering_lock.min;
        s.present.max_steering_lock = true;
        escort.apply_setup(&s);
        assert!(
            (escort.max_steering_lock - escort.setup_ranges.max_steering_lock.min).abs() < 1e-4,
            "apply_setup must not clip valid 0.199 MaxSteeringLock to 0.25 (got {})",
            escort.max_steering_lock
        );
    }

    // 4. All 110 shipped cars × 3 surfaces: `CarSetupRanges::from_lsp` parses cleanly with 0 false clamps.
    let mut swept = 0usize;
    let mut dampers_enh = 0usize;
    let mut prog_bs = 0usize;
    for pack in &packs {
        for surf in [StageSurface::Tarmac, StageSurface::Gravel, StageSurface::Snow] {
            let Ok(cfg) = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, surf) else {
                continue;
            };
            swept += 1;
            if cfg.setup_ranges.has_dampers_enhanced() {
                dampers_enh += 1;
            }
            if cfg.setup_ranges.has_progressive_bumpstops() {
                prog_bs += 1;
            }
            let doc = cfg.extract_setup();
            let mut copy = cfg.clone();
            copy.apply_setup(&doc);
            assert!(
                (copy.max_steering_lock - cfg.max_steering_lock).abs() < 1e-4,
                "apply_setup altered default MaxSteeringLock on {} {:?}",
                pack.name,
                surf
            );
        }
    }
    assert!(swept >= 300, "expected >=300 shipped car/surface pairs, swept {swept}");
    assert_eq!(dampers_enh, 48, "expected 48/330 DampersEnhanced (16 cars × 3 surfaces)");
    assert_eq!(prog_bs, 30, "expected 30/330 ProgressiveBumpStops (10 cars × 3 surfaces)");

    // 5. `resolve_physics_for_car` expands `wrc<YY>` / two-digit years / RSF folder aliases
    // consistently with `catalog.rs` across all previously misrouted shipped cars (`E1-H1`).
    for (sgc, expected_pack) in [
        ("Cars/Citroen_C3_WRC17/Citroen_C3_WRC17.sgc", "Citroen C3 WRC 2017"),
        ("Cars/YARIS_WRC18/YARIS_WRC18.sgc", "Toyota Yaris WRC 2018"),
        ("Cars/i20_WRC_17/i20_WRC_17.sgc", "Hyundai i20 Coupe WRC 2017"),
        ("Cars/i20_WRC_20/i20_WRC_20.sgc", "Hyundai i20 Coupe WRC 2020"),
        ("Cars/fiesta_wrc_19/fiesta_wrc_19.sgc", "Ford Fiesta WRC 2019"),
        ("Cars/126P/126p.sgc", "Fiat 126 Grp2"),
        ("Cars/Volvo242LE/Volvo242LE.sgc", "Volvo 240 Turbo GrpA"),
        ("Cars/p306maxi/p306maxi.sgc", "Peugeot 306 Maxi Kit Car"),
        ("Cars/FABIA06/fabia06.sgc", "Skoda Fabia WRC 2006"),
        ("Cars/impreza95/impreza95.sgc", "Subaru Impreza GC8 555 GrpA"),
        ("Cars/fiesta_wrc_14/fiesta_wrc_14.sgc", "Ford Fiesta RS WRC 2014"),
        ("Cars/131_Abarth_Gr4/131_Abarth_Gr4.sgc", "Fiat 131 Abarth Grp4"),
        ("Cars/Clio4_R3T/Clio4_R3T.sgc", "Renault Clio IV R3T"),
        ("Cars/F_Fiesta_R5/F_Fiesta_R5.sgc", "Ford Fiesta R5"),
        ("Cars/fiesta_r2/fiesta_r2.sgc", "Ford Fiesta R2"),
        ("Cars/LANCER_EVO_X/lancer_evo_X.sgc", "Mitsubishi Lancer Evo X R4 (V1.2)"),
        ("Cars/LANCER_EVO_X_v1_21/lancer_evo_X.sgc", "Mitsubishi Lancer Evo X R4 (V1.2)"),
        ("Cars/Porsche_911SC/Porsche_911SC.sgc", "Porsche 911 SC 3.0 Grp4"),
        ("Cars/RENAULT_CLIO/Renault_Clio.sgc", "Renault Clio 16S Williams GrpA"),
        ("Cars/PORSCHE_GT3_RGT/PORSCHE_GT3_RGT.sgc", "Porsche 911 GT3 RS (2010) RGT"),
    ] {
        let (resolved, _) = resolve_physics_for_car(&root, Some(sgc), None).unwrap();
        assert_eq!(
            resolved, expected_pack,
            "resolve_physics_for_car({sgc}) must resolve to {expected_pack}, got {resolved}"
        );
    }
    let (evo9_resolved, _) =
        resolve_physics_for_car(&root, Some("Cars/evo_IX/evo_IX.sgc"), None).unwrap();
    assert!(
        evo9_resolved.contains("Evo IX"),
        "Cars/evo_IX must resolve to Mitsubishi Lancer Evo IX, got {evo9_resolved}"
    );

    // 6. Audit E (`E1-M1`): `solve_static_geometry` includes `vecJointMount_VF.z` (`RBR!0x004906f9`),
    // matching retail tarmac ride heights (`~215..265 mm`) on R5/WRC cars instead of clipping to `~20 mm`.
    if let Some(polo) = load_pack("VW Polo GTI R5", StageSurface::Tarmac) {
        let g = polo.solve_static_geometry();
        assert!(
            g.front_ride_height_mm > 190.0 && g.front_ride_height_mm < 260.0,
            "VW Polo GTI R5 tarmac front ride height should match retail ~224 mm, got {:.1}",
            g.front_ride_height_mm
        );
        assert!(
            g.rear_ride_height_mm > 200.0 && g.rear_ride_height_mm < 275.0,
            "VW Polo GTI R5 tarmac rear ride height should match retail ~245 mm, got {:.1}",
            g.rear_ride_height_mm
        );
    }
}
