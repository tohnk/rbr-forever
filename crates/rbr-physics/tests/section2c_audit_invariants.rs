//! Phase 5 Section 2c regression & property-based invariant suite for `rbr-physics`
//! (terrain/brake-wall/water/prop BVH queries, simultaneous hard/breakable/damping chassis
//! collision, dynamic prop support sweeps, NGP aero drag/wings, unsprung strut ODE & top-mount
//! axes, peak-only deformation, rack slew/brake lights, and deterministic reset invariants).

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};

use glam::{Mat4, Quat, Vec2, Vec3};
use proptest::prelude::*;
use rbr_formats::col::{
    Aabb, BrakeWall, BrakeWallNode, BrakeWallSegment, BvhNode, BvhNodeKind, ColChunk, ColFile,
    ColTriangle, WaterVolume,
};
use rbr_formats::lsp::LspDocument;
use rbr_formats::sgc::SgcDetachablePanelKind::{DoorLeft, DoorRight};
use rbr_physics::{
    CarInputs, CarPhysicsConfig, ChassisStepReport, CollisionObjectKind, DamageZone,
    DynamicPropBody, DynamicPropKind, FIXED_DT, NGP_REF_AIR_DENSITY, RepairChannel,
    StageCollision, StageSurface, SurfaceDatabase, TyreCompound, VehicleDamageState, VehicleSim,
    apply_zone_impact_damage, build_chassis_probes, flat_test_stage, isa_atmosphere,
    render_to_phys, solve_hard_contact_impulse, solve_hard_contact_impulse_classified,
    step_chassis_collision, step_dynamic_props,
};

fn base_cfg() -> CarPhysicsConfig {
    let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
    CarPhysicsConfig::from_documents(
        "Section2cAudit".into(),
        StageSurface::Gravel,
        &doc,
        &doc,
        None,
        None,
    )
    .expect("CarPhysicsConfig")
}

fn new_sim(cfg: CarPhysicsConfig, stage: &StageCollision) -> VehicleSim {
    VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    )
}

fn empty_chunk() -> ColChunk {
    ColChunk {
        file_offset: 0,
        version: 4,
        kind: 3,
        tree_path: 0,
        vertices: Vec::new(),
        bvh_nodes: Vec::new(),
        triangles: Vec::new(),
        has_brake_wall: false,
        brake_wall: None,
        water_volumes: Vec::new(),
        wet_water_volumes: Vec::new(),
    }
}

fn stage_from_root(root: ColChunk) -> StageCollision {
    StageCollision::from_parts(
        ColFile {
            root,
            subchunks: Vec::new(),
        },
        None,
        SurfaceDatabase::default(),
    )
}

fn plane_chunk(z: f32, x: f32) -> ColChunk {
    let mut c = empty_chunk();
    c.vertices = vec![[x - 20.0, -20.0, z], [x + 20.0, -20.0, z], [x, 20.0, z]];
    c.triangles.push(ColTriangle {
        indices: [0, 1, 2],
        flags_raw: 0,
        material_maps: [0; 2],
        packed_uvs: [0; 6],
    });
    c.bvh_nodes.push(BvhNode {
        aabb: Aabb {
            min: [x - 20.0, -20.0, z],
            max: [x + 20.0, 20.0, z],
        },
        flags_raw: 1,
        kind: BvhNodeKind::Leaf {
            first_tri: 0,
            tri_count: 1,
        },
    });
    c
}

fn wall_segment(soft_only: bool) -> BrakeWallSegment {
    BrakeWallSegment {
        inner_a: [10.0, 0.0],
        outer_a: [10.0, -8.0],
        inner_b: [-10.0, 0.0],
        outer_b: [-10.0, -8.0],
        inward_normal: [0.0, 1.0],
        soft_only,
        respawn_on_contact: false,
    }
}

fn wall_node(
    start: usize,
    count: usize,
    left: Option<usize>,
    right: Option<usize>,
) -> BrakeWallNode {
    BrakeWallNode {
        center: [0.0, -4.0],
        half_extents: [10.0, 4.0],
        leaf_start: start,
        leaf_count: count,
        left_child: left,
        right_child: right,
    }
}

fn wall_stage(
    nodes: Vec<BrakeWallNode>,
    ids: Vec<usize>,
    seg: BrakeWallSegment,
) -> StageCollision {
    let mut c = empty_chunk();
    c.has_brake_wall = true;
    c.brake_wall = Some(BrakeWall {
        vertices: Vec::new(),
        nodes,
        leaf_segment_indices: ids,
        segments: vec![seg],
    });
    stage_from_root(c)
}

fn right_spine(depth: usize) -> Vec<(Option<usize>, Option<usize>)> {
    let mut edges = vec![(None, None); 1 + 2 * depth];
    for d in 0..depth {
        edges[2 * d] = (Some(2 * d + 1), Some(2 * d + 2));
    }
    edges
}

fn terrain_tree(edges: &[(Option<usize>, Option<usize>)], hit_ix: usize) -> StageCollision {
    let mut c = plane_chunk(0.0, 0.0);
    let sample = c.bvh_nodes[0].clone();
    c.bvh_nodes = edges
        .iter()
        .enumerate()
        .map(|(i, &(left_child, right_child))| {
            if i == hit_ix {
                sample.clone()
            } else {
                BvhNode {
                    aabb: sample.aabb,
                    flags_raw: 0,
                    kind: BvhNodeKind::Internal {
                        raw_child_offset: 0,
                        left_child,
                        right_child,
                    },
                }
            }
        })
        .collect();
    stage_from_root(c)
}

fn wall_tree(edges: &[(Option<usize>, Option<usize>)], hit_ix: usize) -> StageCollision {
    let nodes = edges
        .iter()
        .enumerate()
        .map(|(i, &(l, r))| wall_node(0, usize::from(i == hit_ix), l, r))
        .collect();
    wall_stage(nodes, vec![0], wall_segment(false))
}

fn body_step(
    stage: &StageCollision,
    pos: Vec3,
    rot: Quat,
    vel: Vec3,
) -> (ChassisStepReport, Vec3, Vec3, Vec3, Vec3, VehicleDamageState) {
    let c = base_cfg();
    let (mut p, mut v, mut w, mut f, mut t) = (pos, vel, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
    let mut dmg = VehicleDamageState::default();
    let report = step_chassis_collision(
        stage,
        &c.chassis,
        c.cog_vf,
        c.mass,
        c.inertia_diag,
        FIXED_DT,
        &mut p,
        rot,
        &mut v,
        &mut w,
        &mut f,
        &mut t,
        &mut dmg,
        &mut BTreeSet::new(),
        &mut Vec::new(),
        &mut 1,
    );
    (report, v, w, f, t, dmg)
}

fn minimal_x_mesh() -> Vec<u8> {
    let mut b = b"xof 0303bin 0032".to_vec();
    b.extend(1u16.to_le_bytes());
    b.extend(4u32.to_le_bytes());
    b.extend(b"Mesh");
    b.extend(10u16.to_le_bytes());
    b.extend(3u16.to_le_bytes());
    b.extend(3u32.to_le_bytes());
    b.extend(7u16.to_le_bytes());
    b.extend(9u32.to_le_bytes());
    for f in [-10.0f32, 0.0, -10.0, 10.0, 0.0, -10.0, 0.0, 0.0, 10.0] {
        b.extend(f.to_le_bytes());
    }
    b.extend(6u16.to_le_bytes());
    b.extend(5u32.to_le_bytes());
    for i in [1u32, 3, 0, 1, 2] {
        b.extend(i.to_le_bytes());
    }
    b.extend(11u16.to_le_bytes());
    b
}

fn temp_fixture_dir(tag: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/tmp")
        .join(format!("section2c_{tag}_{}", std::process::id()))
}

// ============================================================================
// Tier 1 Must-Fix Regressions
// ============================================================================

#[test]
fn t1_centered_front_and_rear_wall_strikes_are_symmetric_with_zero_yaw() {
    let c = base_cfg();

    // Front centered impact
    let mut s_front = stage_from_root(empty_chunk());
    let y_front = c.chassis.front_y + 0.22;
    s_front.add_synthetic_prop_box(
        Vec3::new(-10.0, y_front - 0.2, -4.0),
        Vec3::new(10.0, y_front, 4.0),
        31,
        CollisionObjectKind::RigidProp,
    );
    let (rep, _v, w, _f, t, dmg) = body_step(&s_front, c.cog_vf, Quat::IDENTITY, Vec3::NEG_Y * 22.0);
    assert!(rep.active_contacts >= 3);
    assert!(
        w.z.abs() < 1e-4,
        "centered front wall strike must produce zero yaw, got w.z={}",
        w.z
    );
    assert!(
        t.z.abs() < 1e-2,
        "centered front wall strike must produce zero yaw torque, got t.z={}",
        t.z
    );
    assert!(
        (rep.wheel_corner_impulses_ns[0] - rep.wheel_corner_impulses_ns[1]).abs() < 1e-2,
        "FL/FR corner impulses must match: {:?}",
        &rep.wheel_corner_impulses_ns[..2]
    );
    assert!(
        (dmg.headlight_damage[0] - dmg.headlight_damage[1]).abs() < 1e-5,
        "left/right headlight damage must match: {:?}",
        dmg.headlight_damage
    );

    // Rear centered impact
    let mut s_rear = stage_from_root(empty_chunk());
    let y_rear = c.chassis.rear_y - 0.22;
    s_rear.add_synthetic_prop_box(
        Vec3::new(-10.0, y_rear, -4.0),
        Vec3::new(10.0, y_rear + 0.2, 4.0),
        31,
        CollisionObjectKind::RigidProp,
    );
    let (rep_r, _vr, wr, _fr, _tr, _dmgr) =
        body_step(&s_rear, c.cog_vf, Quat::IDENTITY, Vec3::Y * 22.0);
    assert!(rep_r.active_contacts >= 3);
    assert!(wr.z.abs() < 1e-4, "centered rear wall strike must have zero yaw, got {}", wr.z);
    assert!(
        (rep_r.wheel_corner_impulses_ns[2] - rep_r.wheel_corner_impulses_ns[3]).abs() < 1e-2,
        "RL/RR corner impulses must match: {:?}",
        &rep_r.wheel_corner_impulses_ns[2..4]
    );
}

#[test]
fn t1_deep_bvh_128_and_shared_subtree_dag_never_drop_hits() {
    for depth in [63usize, 64, 128] {
        let edges = right_spine(depth);
        let hit_ix = 2 * depth;
        assert!(
            terrain_tree(&edges, hit_ix)
                .raycast_segment(Vec3::Z, Vec3::NEG_Z)
                .is_some(),
            "terrain BVH depth {depth} must find sole leaf"
        );
        assert!(
            wall_tree(&edges, hit_ix)
                .query_brake_wall(Vec2::new(0.0, -3.0), 2.0)
                .is_some(),
            "brake-wall BVH depth {depth} must find sole leaf"
        );
        assert!(
            wall_tree(&edges, hit_ix)
                .query_brake_wall_outer_crossing(Vec2::new(0.0, -6.0), Vec2::new(0.0, -10.0))
                .is_some(),
            "brake-wall outer crossing depth {depth} must find sole leaf"
        );
    }

    // 21-node shared-subtree DAG where root.left (node 1) holds the sole hit and root.right
    // expands to 2^9 paths through shared internal nodes.
    let mut dag = vec![(None, None); 3 + 2 * 9];
    dag[0] = (Some(1), Some(2));
    dag[2] = (Some(3), Some(4));
    for i in 0..8 {
        let j = 3 + 2 * i;
        dag[j] = (Some(j + 2), Some(j + 3));
        dag[j + 1] = dag[j];
    }
    assert!(terrain_tree(&dag, 1).raycast_segment(Vec3::Z, Vec3::NEG_Z).is_some());
    assert!(
        wall_tree(&dag, 1)
            .query_brake_wall(Vec2::new(0.0, -3.0), 2.0)
            .is_some()
    );
    assert!(
        wall_tree(&dag, 1)
            .query_brake_wall_outer_crossing(Vec2::new(0.0, -6.0), Vec2::new(0.0, -10.0))
            .is_some()
    );
}

#[test]
fn t1_checked_col_parts_and_closed_unit_segment_bounds_with_finite_guards() {
    // Bad brake leaf range, bad brake segment ref, and overflowing terrain leaf range must not panic.
    let bad_bw_range = wall_stage(vec![wall_node(0, 2, None, None)], vec![0], wall_segment(false));
    assert!(bad_bw_range.query_brake_wall(Vec2::new(0.0, -3.0), 2.0).is_none());
    assert!(
        bad_bw_range
            .query_brake_wall_outer_crossing(Vec2::new(0.0, -6.0), Vec2::new(0.0, -10.0))
            .is_none()
    );

    let bad_bw_ref = wall_stage(vec![wall_node(0, 1, None, None)], vec![1], wall_segment(false));
    assert!(bad_bw_ref.query_brake_wall(Vec2::new(0.0, -3.0), 2.0).is_none());

    let mut overflow_col = plane_chunk(0.0, 0.0);
    overflow_col.bvh_nodes[0].kind = BvhNodeKind::Leaf {
        first_tri: usize::MAX,
        tri_count: 1,
    };
    let s_overflow = stage_from_root(overflow_col);
    assert!(s_overflow.raycast_segment(Vec3::Z, Vec3::NEG_Z).is_none());

    // Exact closed `[0.0, 1.0]` segment range: stopping 5 um above must miss; landing at `t == 1.0` hits.
    let s_plane = stage_from_root(plane_chunk(0.0, 0.0));
    let (a, b_above) = (Vec3::Z, Vec3::new(0.0, 0.0, 0.000_005));
    assert!(s_plane.raycast_segment(a, b_above).is_none());
    assert_eq!(s_plane.raycast_segment(a, Vec3::ZERO).map(|h| h.t), Some(1.0));
    assert!(s_plane.raycast_segment(Vec3::NAN, Vec3::ZERO).is_none());

    let mut s_prop = stage_from_root(empty_chunk());
    s_prop.add_synthetic_prop_box(-Vec3::ONE, Vec3::new(1.0, 1.0, 0.0), 31, CollisionObjectKind::RigidProp);
    assert!(s_prop.raycast_chassis_segment(a, b_above, &BTreeSet::new()).is_none());
    assert_eq!(
        s_prop.raycast_chassis_segment(a, Vec3::ZERO, &BTreeSet::new()).map(|h| h.surface.t),
        Some(1.0)
    );

    // Huge finite triangle whose cross product overflows f32 must never emit `t = NaN`.
    let mut huge = plane_chunk(0.0, 0.0);
    huge.vertices = vec![[0.0, 0.0, 0.0], [3.0e38, 0.0, 0.0], [0.0, 1.0, 0.0]];
    huge.bvh_nodes[0].aabb = Aabb {
        min: [0.0, 0.0, 0.0],
        max: [3.0e38, 1.0, 0.0],
    };
    let s_huge = stage_from_root(huge);
    let h = s_huge.raycast_segment(2.0 * Vec3::Z, -2.0 * Vec3::Z);
    assert!(h.is_none_or(|x| x.t.is_finite() && x.position.is_finite()));
}

#[test]
fn t1_call_for_help_preserves_knockdown_counters_while_full_restart_clears() {
    let c = base_cfg();
    let mut s = stage_from_root(empty_chunk());
    let p = build_chassis_probes(&c.chassis, c.cog_vf)[4].point_vf + Vec3::Z * 0.04 + Vec3::Y * 0.15;
    for (id, delta) in [(1, 0.0), (2, -12.0)] {
        s.add_synthetic_oriented_box(
            p + Vec3::Y * delta,
            Vec3::new(0.24, 0.05, 0.18),
            0.0,
            31,
            CollisionObjectKind::BreakableProp {
                prop_id: id,
                mass_kg: 10.0,
                very_soft: true,
            },
        );
    }
    let mut v = new_sim(c, &s);
    v.state.linear_vel_phys = Vec3::NEG_Y * 12.0;
    v.step_fixed_once(&s, CarInputs::default());
    let first = (
        v.state.broken_props_count,
        v.state.total_impact_impulse_ns,
        v.dynamic_props.len(),
    );
    assert_eq!(first.0, 1);
    assert_eq!(first.2, 1);
    assert!(v.knocked_props().contains(&1));

    // Call-for-Help preserves cumulative counters & knocked prop IDs.
    v.reset_to_pose(&s, Vec3::new(0.0, -12.0, 0.0), Vec3::NEG_Y, false);
    assert_eq!(
        (
            v.state.broken_props_count,
            v.state.total_impact_impulse_ns,
            v.dynamic_props.len()
        ),
        first
    );

    v.state.linear_vel_phys = Vec3::NEG_Y * 12.0;
    v.step_fixed_once(&s, CarInputs::default());
    assert_eq!(v.state.broken_props_count, 2);
    assert_eq!(v.dynamic_props.len(), 2);
    assert!(v.knocked_props().contains(&2));

    // Full stage restart clears everything cleanly.
    v.reset(&s);
    assert_eq!(v.state.broken_props_count, 0);
    assert_eq!(v.state.total_impact_impulse_ns, 0.0);
    assert!(v.dynamic_props.is_empty());
    assert!(v.knocked_props().is_empty());
}

#[test]
fn t1_dynamic_props_respect_overhead_deck_invalid_dt_and_rigid_body_sanitizes() {
    let floor = plane_chunk(0.0, 0.0);
    let deck = plane_chunk(1.75, 0.0);
    let with_deck = StageCollision::from_parts(
        ColFile {
            root: floor.clone(),
            subchunks: vec![deck],
        },
        None,
        SurfaceDatabase::default(),
    );
    let floor_only = stage_from_root(floor);

    let mk_prop = |z: f32| DynamicPropBody {
        id: 1,
        kind: DynamicPropKind::BreakableProp,
        source_prop_id: None,
        initial_pos_phys: Vec3::new(0.0, 0.0, z),
        initial_rot_phys: Quat::IDENTITY,
        pos_phys: Vec3::new(0.0, 0.0, z),
        rot_phys: Quat::IDENTITY,
        vel_phys: Vec3::ZERO,
        ang_vel_phys: Vec3::ZERO,
        half_extents: Vec3::splat(0.4),
        color_rgb: [1.0; 3],
        age_s: 0.0,
        settled: false,
        inv_inertia_diag: rbr_physics::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
        sleep_delay_s: rbr_physics::collision::BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
        linear_sleep_vel: rbr_physics::collision::BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
        angular_sleep_vel: rbr_physics::collision::BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
        low_vel_elapsed_s: 0.0,
    };
    let mut a = [mk_prop(0.4)];
    let mut b = a;
    step_dynamic_props(&mut a, &floor_only, FIXED_DT);
    step_dynamic_props(&mut b, &with_deck, FIXED_DT);
    assert!(
        (a[0].pos_phys.z - b[0].pos_phys.z).abs() < 1e-5,
        "overhead deck must not pull prop upward: floor={} vs deck={}",
        a[0].pos_phys.z,
        b[0].pos_phys.z
    );

    // Non-positive and non-finite `dt` must be exact no-ops.
    let p = mk_prop(0.39);
    for dt in [0.0, -FIXED_DT, f32::NAN, f32::INFINITY] {
        let mut arr = [p];
        step_dynamic_props(&mut arr, &floor_only, dt);
        assert_eq!(arr[0].pos_phys.z, 0.39);
        assert_eq!(arr[0].age_s, 0.0);
        assert!(!arr[0].settled);
    }

    // Invalid rigid-body public state (`mass=0`, `inertia=0`, zero quaternion, NaN velocity) must sanitize.
    let empty = stage_from_root(empty_chunk());
    let mut zero_mass = new_sim(base_cfg(), &empty);
    zero_mass.config.mass = 0.0;
    let mut zero_inertia = new_sim(base_cfg(), &empty);
    zero_inertia.config.inertia_diag.x = 0.0;
    let mut zero_quat = new_sim(base_cfg(), &empty);
    zero_quat.state.orientation_phys = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
    let mut nan_vel = new_sim(base_cfg(), &empty);
    nan_vel.state.linear_vel_phys = Vec3::NAN;

    for v in [&mut zero_mass, &mut zero_inertia, &mut zero_quat, &mut nan_vel] {
        v.step_fixed_once(&empty, CarInputs::default());
        assert!(v.state.cog_pos_phys.is_finite());
        assert!(v.state.linear_vel_phys.is_finite());
        assert!(v.state.angular_vel_phys.is_finite());
        assert!(v.state.orientation_phys.is_finite());
    }
}

#[test]
fn t1_water_depth_is_monotonic_past_3_5m_and_respects_solid_bridge_deck() {
    let mut c = empty_chunk();
    c.water_volumes.push(WaterVolume {
        vertices: [
            [-2.0, -2.0, 1.0, 0.0],
            [2.0, -2.0, 1.0, 0.0],
            [2.0, 2.0, 1.0, 0.0],
            [-2.0, 2.0, 1.0, 0.0],
        ],
    });
    c.wet_water_volumes.push(WaterVolume {
        vertices: [
            [-2.0, -2.0, 2.0, 0.0],
            [2.0, -2.0, 2.0, 0.0],
            [2.0, 2.0, 2.0, 0.0],
            [-2.0, 2.0, 2.0, 0.0],
        ],
    });
    let mut s = stage_from_root(c.clone());
    let zs = [0.0f32, -1.49, -1.50, -2.51, -5.0];
    let dry: Vec<f32> = zs.iter().map(|&z| s.query_water_depth(Vec3::new(0.0, 0.0, z))).collect();
    assert_eq!(dry[0], 1.0);
    for w in dry.windows(2) {
        assert!(w[1] >= w[0], "dry water depth must stay monotonic: {dry:?}");
    }
    s.set_wet_weather_active(true);
    let wet: Vec<f32> = zs.iter().map(|&z| s.query_water_depth(Vec3::new(0.0, 0.0, z))).collect();
    assert_eq!(wet[0], 2.0);
    for w in wet.windows(2) {
        assert!(w[1] >= w[0], "wet water depth must stay monotonic past 3.5m: {wet:?}");
    }

    // Solid terrain ceiling deck at z = 0.0 strictly between car at z = -4.0 and water at z = 1.0
    // rejects the overhead water volume on stacked roads.
    let stacked = StageCollision::from_parts(
        ColFile {
            root: c,
            subchunks: vec![plane_chunk(0.0, 0.0)],
        },
        None,
        SurfaceDatabase::default(),
    );
    assert_eq!(stacked.query_water_depth(Vec3::new(0.0, 0.0, -4.0)), 0.0);
}

// ============================================================================
// Tier 2 Fidelity Regressions
// ============================================================================

#[test]
fn t2_hard_contact_effective_mass_and_static_vs_dynamic_velocity_gates() {
    let mut v = Vec3::new(2.0, -10.0, 0.0);
    let mut w = Vec3::new(0.0, 0.0, 0.5);
    let inv_i = Vec3::new(1800.0, 600.0, 2000.0).recip();
    let inv_m = 1.0 / 1230.0;
    let (jn, _imp) = solve_hard_contact_impulse(
        Vec3::new(0.8, -1.8, -0.2),
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        inv_m,
        inv_i,
        0.35,
        0.55,
        0.10,
        0.25,
        &mut v,
        &mut w,
    );
    assert!(
        (jn - 11_048.554).abs() < 0.02,
        "off-center 0.6*K_rot normal impulse must match native 11048.554, got {jn}"
    );

    // Static contact gate (`both_dynamic = false`): `v_n = -0.5` (< 1.0 m/s threshold) -> zero impulse.
    let (mut sv, mut sw) = (-0.5 * Vec3::Y, Vec3::ZERO);
    let (jn_static, imp_static) = solve_hard_contact_impulse_classified(
        Vec3::ZERO,
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        inv_m,
        inv_i,
        0.35,
        0.55,
        0.10,
        0.25,
        false,
        &mut sv,
        &mut sw,
    );
    assert_eq!(jn_static, 0.0);
    assert_eq!(imp_static, Vec3::ZERO);

    // Two-body dynamic contact (`both_dynamic = true`): `v_n = -0.5` fires immediately.
    let (mut dv, mut dw) = (-0.5 * Vec3::Y, Vec3::ZERO);
    let (jn_dyn, _) = solve_hard_contact_impulse_classified(
        Vec3::ZERO,
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        inv_m,
        inv_i,
        0.35,
        0.55,
        0.10,
        0.25,
        true,
        &mut dv,
        &mut dw,
    );
    assert!(
        jn_dyn > 600.0,
        "two-body dynamic gate must fire at v_n=-0.5, got {jn_dyn}"
    );
}

#[test]
fn t2_ngp_aero_drag_density_reverse_wings_and_non_identity_pitch_moment() {
    let eval_aero = |rot: Quat, fwd_speed_body: f32, coeffs: (f32, f32), cd: f32| -> (Vec3, Vec3) {
        let s = stage_from_root(empty_chunk());
        let mut c = base_cfg();
        c.drag_coeff = cd;
        c.front_area = 2.1;
        (c.front_downforce_150kmh, c.rear_downforce_150kmh) = coeffs;
        c.cog_vf = Vec3::ZERO;
        c.wheels[0].hub_xy_vf = [0.75, -1.25];
        c.wheels[1].hub_xy_vf = [-0.75, -1.25];
        c.wheels[2].hub_xy_vf = [0.75, 1.30];
        c.wheels[3].hub_xy_vf = [-0.75, 1.30];
        // Zero suspension springs & ARBs so airborne strut reaction does not mix with isolated aero.
        c.front_arb_stiffness = 0.0;
        c.rear_arb_stiffness = 0.0;
        for w in &mut c.wheels {
            w.spring_stiffness = 0.0;
            w.helper_stiffness = 0.0;
            w.bumpstop_stiffness = 0.0;
            w.droop_stiffness = 0.0;
        }
        let mut v = new_sim(c.clone(), &s);
        v.state.cog_pos_phys = Vec3::ZERO;
        v.state.orientation_phys = rot;
        let v0 = (rot * Vec3::NEG_Y) * fwd_speed_body;
        v.state.linear_vel_phys = v0;
        v.step_fixed_once(&s, CarInputs::default());
        let f_world =
            (v.state.linear_vel_phys - v0) * (c.mass / FIXED_DT) - Vec3::Z * s.surfaces().gravity_z * c.mass;
        let w_body = rot.inverse() * v.state.angular_vel_phys;
        let tau_body = w_body * c.inertia_diag / (FIXED_DT * (1.0 - 0.15 * FIXED_DT));
        (rot.inverse() * f_world, tau_body)
    };

    // 1. Sea-level 150 km/h drag (`0.5 * (rho/1.2040719) * Cd * A * v^2 = 729.14 N`).
    let (drag_f, drag_t) = eval_aero(Quat::IDENTITY, 41.666_668, (0.0, 0.0), 0.40);
    assert!(
        (drag_f.y - 729.142).abs() < 1.5,
        "150 km/h sea-level NGP drag must be ~729.14 N, got {}",
        drag_f.y
    );
    // Drag acts 5 cm above CoG -> positive +Y drag creates negative pitch torque `r x F = (0,0,0.05) x (0,Fy,0) = (-0.05*Fy, 0, 0)`.
    assert!(
        (drag_t.x + 0.05 * drag_f.y).abs() < 0.5,
        "drag lever pitch torque mismatch: got {} vs {}",
        drag_t.x,
        -0.05 * drag_f.y
    );

    // 2. Reverse with negative wing coeffs keeps positive upward lift (does NOT flip by -0.5).
    let (rev_neg_f, _) = eval_aero(Quat::IDENTITY, -20.0, (-400.0, -300.0), 0.0);
    let rho_scale = isa_atmosphere(0.0).2 / NGP_REF_AIR_DENSITY;
    let want_neg_z = 700.0 * (20.0 / 41.666_668_f32).powi(2) * rho_scale;
    assert!(
        (rev_neg_f.z - want_neg_z).abs() < 0.5,
        "reverse negative wings must yield +{want_neg_z:.2} N lift, got {}",
        rev_neg_f.z
    );

    // 3. Reverse with positive wing coeffs flips by `-0.5` into half-strength upward lift.
    let (rev_pos_f, _) = eval_aero(Quat::IDENTITY, -20.0, (400.0, 300.0), 0.0);
    assert!(
        (rev_pos_f.z - 0.5 * want_neg_z).abs() < 0.5,
        "reverse positive wings must flip by -0.5 to +{:.2} N, got {}",
        0.5 * want_neg_z,
        rev_pos_f.z
    );

    // 4. Non-identity yaw/pitch/roll orientation must yield identical body-frame aero force & pitch moment!
    let rot = Quat::from_euler(glam::EulerRot::ZYX, 0.75, -0.22, 0.18).normalize();
    let (f_id, t_id) = eval_aero(Quat::IDENTITY, 41.666_668, (1500.0, 1800.0), 0.40);
    let (f_rot, t_rot) = eval_aero(rot, 41.666_668, (1500.0, 1800.0), 0.40);
    assert!(
        (f_id - f_rot).length() < 1.0 && (t_id - t_rot).length() < 1.0,
        "body-frame aero must be rotation-invariant: id=({f_id:?}, {t_id:?}) vs rot=({f_rot:?}, {t_rot:?})"
    );
}

#[test]
fn t2_brake_wall_soft_only_vs_regular_friction_outward_stop_and_swept_crossing() {
    // 1. `soft_only` (bit 0x4000): `RBR!0x004e4570` emits signal and returns 0 -> zero force & zero crossing.
    let s_soft = wall_stage(vec![wall_node(0, 1, None, None)], vec![0], wall_segment(true));
    let p = Vec3::new(0.0, -7.0, 4.0);
    let hit_soft = s_soft.query_brake_wall(p.truncate(), 2.0).expect("soft hit");
    assert!(hit_soft.soft_only);
    assert!((hit_soft.dist_to_outer_m - 1.0).abs() < 1e-4);
    assert!(
        s_soft
            .query_brake_wall_outer_crossing(Vec2::new(0.0, -7.0), Vec2::new(0.0, -9.0))
            .is_none(),
        "0x4000 soft_only suppresses hard outer crossing"
    );
    let (_, _, _, f_soft, t_soft, _) = body_step(&s_soft, p, Quat::IDENTITY, 10.0 * Vec3::X);
    assert_eq!(f_soft, Vec3::ZERO);
    assert_eq!(t_soft, Vec3::ZERO);

    // 2. Regular brake wall (`soft_only == false`):
    //    - Moving parallel (`+X`) 1 m inside outer edge -> ribbon friction opposes +X, ZERO lateral +Y force!
    //    - Moving outward (`-Y`) 4 m from outer edge (`d_rem = 2.0 > 0.01`) -> `0x00529640` smoothly decelerates outward v_y!
    //    - Moving outward (`-Y`) 1 m inside outer edge (`d_rem <= 0`) -> `0x00529640` arrests outward v_y completely!
    let s_reg = wall_stage(vec![wall_node(0, 1, None, None)], vec![0], wall_segment(false));
    let (_, _, _, f_par, _, _) = body_step(&s_reg, p, Quat::IDENTITY, 10.0 * Vec3::X);
    assert!(
        f_par.x < -100.0 && f_par.y.abs() < 1e-3,
        "parallel motion in regular brake wall must brake along X only, got {f_par:?}"
    );
    let (_, v_mid, _, _, _, _) = body_step(
        &s_reg,
        Vec3::new(0.0, -4.0, 4.0),
        Quat::IDENTITY,
        -10.0 * Vec3::Y,
    );
    assert!(
        v_mid.y > -10.0 && v_mid.y < -9.0,
        "outward motion at dist_to_outer=4m (d_rem=2m) must smoothly decelerate outward v_y, got {:?}",
        v_mid
    );
    let (_, v_out, _, f_out, _, _) = body_step(&s_reg, p, Quat::IDENTITY, -10.0 * Vec3::Y);
    assert!(
        v_out.y.abs() < 1e-4 && f_out.y > 1_000.0,
        "outward motion inside 2m buffer must arrest outward v_y via 0x00529640 and apply ribbon drag, got v={v_out:?} f={f_out:?}"
    );

    // 3. Swept outer-edge crossing (`RBR!0x004e3a10`) fires on regular brake wall!
    let (_hit_xy, cross_n, cross_t) = s_reg
        .query_brake_wall_outer_crossing(Vec2::new(0.0, -7.0), Vec2::new(0.0, -9.0))
        .expect("swept outer edge crossing");
    assert!((cross_n.y - 1.0).abs() < 1e-4);
    assert!((cross_t - 0.5).abs() < 1e-4);
}

#[test]
fn t2_solid_damping_and_spectator_volumes_detect_wholly_enclosed_car() {
    let c = base_cfg();
    let pos = c.cog_vf;

    let mut s_spec = stage_from_root(empty_chunk());
    s_spec.add_synthetic_prop_box(
        pos - Vec3::splat(5.0),
        pos + Vec3::splat(5.0),
        200,
        CollisionObjectKind::SpectatorZone { prop_id: 1 },
    );
    assert_eq!(s_spec.damping_volume_count(), 1);
    let (rep_inside, _, _, f_inside, _, _) =
        body_step(&s_spec, pos, Quat::IDENTITY, 6.0 * Vec3::X);
    let (rep_straddle, _, _, _, _, _) =
        body_step(&s_spec, pos - 5.0 * Vec3::X, Quat::IDENTITY, 6.0 * Vec3::X);
    assert!(rep_inside.spectator_zone_hit, "wholly enclosed car must trigger spectator_zone_hit");
    assert!(rep_straddle.spectator_zone_hit);
    assert!(
        f_inside.x < -100.0,
        "wholly enclosed car must experience solid-volume 0x0052c220 damping, got {f_inside:?}"
    );
}

#[test]
fn t2_btb_ksh_classification_3d_scale_tilt_and_classic_breakable_specs() {
    // 1. Non-uniform scale + tilt KSH handoff (`rbr_rx.dll!0x1001dee0`).
    let dir_ksh = temp_fixture_dir("ksh_scale");
    let _ = fs::remove_dir_all(&dir_ksh);
    fs::create_dir_all(dir_ksh.join("Objects")).unwrap();
    fs::write(dir_ksh.join("materials.ini"), "").unwrap();
    fs::write(
        dir_ksh.join("objectlist.ini"),
        "[OBJECTS]\nCount=1\n[Object_0]\nFile=box\nXform=box\nCollisionModel=1\nVisible=0\nDrawInstanced=0\nShadowCaster=0\ncolBox=1 2 3\n",
    )
    .unwrap();
    let matrix = Mat4::from_scale_rotation_translation(
        Vec3::new(2.0, 1.5, 3.0),
        Quat::from_rotation_x(0.6),
        Vec3::new(12.0, 5.0, 17.0),
    );
    fs::write(
        dir_ksh.join("Objects/box.xform"),
        matrix
            .to_cols_array()
            .into_iter()
            .flat_map(f32::to_le_bytes)
            .collect::<Vec<_>>(),
    )
    .unwrap();
    let s_ksh = StageCollision::load_btb_stage(&dir_ksh, SurfaceDatabase::default()).unwrap();
    let spec = s_ksh.breakable_prop_spec(1).expect("KSH prop 1 spec");
    let want_x = render_to_phys(matrix.transform_vector3(Vec3::X * 0.5));
    let want_y = render_to_phys(matrix.transform_vector3(Vec3::Z * 1.5));
    let want_z = render_to_phys(matrix.transform_vector3(Vec3::Y * 1.05));
    assert!(
        (spec.half_extents - Vec3::new(want_x.length(), want_y.length(), want_z.length())).length()
            < 1e-4,
        "KSH 3D scale mismatch: got {:?}",
        spec.half_extents
    );
    assert!(
        (spec.rot_phys * Vec3::Z - want_z.normalize()).length() < 1e-4,
        "KSH tilt up-axis mismatch"
    );
    let _ = fs::remove_dir_all(&dir_ksh);

    // 2. `CollisionModel=2, Moveable=1` stays `RigidProp` (`rbr_rx.dll!0x1001dee0`) and
    //    `CollisionModel=0, Visible=0` is excluded (`rbr_rx.dll!0x1001eaa0` `0x1001efbc..0x1001f082`).
    let dir_cls = temp_fixture_dir("ksh_class");
    let _ = fs::remove_dir_all(&dir_cls);
    fs::create_dir_all(dir_cls.join("Objects")).unwrap();
    fs::write(dir_cls.join("materials.ini"), "").unwrap();
    fs::write(
        dir_cls.join("objectlist.ini"),
        "[OBJECTS]\nCount=2\n\
         [Object_0]\nFile=terrain\nXform=terrain\nCollisionModel=0\nVisible=0\nDrawInstanced=0\nShadowCaster=0\n\
         [Object_1]\nFile=box\nXform=box\nCollisionModel=2\nVisible=0\nDrawInstanced=0\nShadowCaster=0\nMoveable=1\ncolBox=2 2 2\n",
    )
    .unwrap();
    fs::write(dir_cls.join("Objects/terrain.x"), minimal_x_mesh()).unwrap();
    for (stem, m) in [
        ("terrain", Mat4::IDENTITY),
        ("box", Mat4::from_translation(30.0 * Vec3::X)),
    ] {
        fs::write(
            dir_cls.join("Objects").join(format!("{stem}.xform")),
            m.to_cols_array()
                .into_iter()
                .flat_map(f32::to_le_bytes)
                .collect::<Vec<_>>(),
        )
        .unwrap();
    }
    let s_cls = StageCollision::load_btb_stage(&dir_cls, SurfaceDatabase::default()).unwrap();
    assert!(
        s_cls.raycast_segment(Vec3::Z, -Vec3::Z).is_none(),
        "shipped rbr_rx.dll!0x1001eaa0 filters Visible=0 before 0x10022770"
    );
    let hit_m2 = s_cls
        .raycast_chassis_segment(
            Vec3::new(32.0, 0.0, 0.5),
            Vec3::new(30.0, 0.0, 0.5),
            &BTreeSet::new(),
        )
        .expect("model 2 hit");
    assert_eq!(hit_m2.object_kind, CollisionObjectKind::RigidProp);
    assert_eq!(s_cls.breakable_prop_spec_count(), 0);
    let _ = fs::remove_dir_all(&dir_cls);

    // 3. Shipped classic stage (`track-41_M`, Cote d'Arbroz) loads real per-instance `.trk`
    //    breakable prop specs AND bounds-only `.trk` damping volumes, while `.fnc` cloth tape
    //    remains a retail `CDummyObject` sensor (`RBR!0x00600b17` -> 0 solid wall props).
    let maps = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
    let track41 = maps.join("track-41_M");
    if track41.with_extension("col").is_file() {
        let loaded =
            StageCollision::load_stage(&track41, "dry", "new", SurfaceDatabase::default()).unwrap();
        assert!(
            loaded.breakable_prop_spec_count() >= 457,
            "classic track-41_M must populate per-instance .trk breakable prop specs, got {}",
            loaded.breakable_prop_spec_count()
        );
        assert!(
            loaded.damping_volume_count() > 0,
            "classic track-41_M must populate bounds-only .trk damping volumes"
        );
        // Verify `.fnc` tape spans do not create solid wooden wall collision panels (`0 N·s` impulse).
        if let Ok(fnc_raw) = fs::read(track41.with_extension("fnc"))
            && let Ok(fnc) = rbr_formats::fnc::FncFile::parse(&fnc_raw)
            && let Some(chain) = fnc.fences.first()
            && chain.posts.len() >= 2
        {
            let p0 = rbr_physics::render_to_phys(Vec3::from(chain.posts[0].position));
            let p1 = rbr_physics::render_to_phys(Vec3::from(chain.posts[1].position));
            let mid = (p0 + p1) * 0.5 + Vec3::Z * 0.96;
            let span = (p1 - p0).truncate().normalize_or(Vec2::X);
            let perp = Vec3::new(-span.y, span.x, 0.0) * 0.35;
            if let Some(hit) =
                loaded.raycast_chassis_segment(mid - perp, mid + perp, &BTreeSet::new())
            {
                assert!(
                    !matches!(hit.object_kind, CollisionObjectKind::BreakableProp { mass_kg, .. } if (mass_kg - 35.0).abs() < 1e-3),
                    "retail .fnc tape span must not register as a 35 kg solid breakable wall"
                );
            }
        }
    }
}

#[test]
fn t2_unsprung_strut_ode_independent_top_mount_axes_and_peak_visual_and_rack_lamp() {
    // 1. Independent vertical vs lateral top-mount damage (`RBR!0x0053ab90`) + repair channel.
    let mut dmg = VehicleDamageState {
        top_mount_damage: [0.5, 0.0, 0.0, 0.0],
        top_mount_damage_side: [0.0, 0.6, 0.0, 0.0],
        ..VehicleDamageState::default()
    };
    assert!(dmg.channel_damage_01(RepairChannel::TopMount(0)) >= 0.5);
    assert!(dmg.channel_damage_01(RepairChannel::TopMount(1)) >= 0.6);
    dmg.repair_channel(RepairChannel::TopMount(1));
    assert_eq!(dmg.top_mount_damage_side[1], 0.0);
    assert_eq!(dmg.top_mount_damage[0], 0.5);

    // 2. Peak-only visual 64-zone deformation (`RBR!0x004edee0`).
    let mut d_vis = VehicleDamageState::default();
    let hits: Vec<f32> = (0..5)
        .map(|_| {
            apply_zone_impact_damage(DamageZone::FrontCenter, 2_000.0, &mut d_vis);
            d_vis.deform_zones[1]
        })
        .collect();
    assert!(
        hits.iter().all(|&z| (z - hits[0]).abs() < 1e-6),
        "repeated identical impacts must retain peak deformation only: {hits:?}"
    );
    apply_zone_impact_damage(DamageZone::FrontCenter, 4_500.0, &mut d_vis);
    assert!(d_vis.deform_zones[1] > hits[0]);

    // 3. Native `20.0/s` rack slew (`RBR!0x004e9930`) & `> 0.1` brake lamp (`RBR!0x00537f50`).
    let s = stage_from_root(empty_chunk());
    let mut v = new_sim(base_cfg(), &s);
    v.step_fixed_once(
        &s,
        CarInputs {
            steer: 1.0,
            brake: 0.08,
            ..CarInputs::default()
        },
    );
    let steer_norm = v.state.steer_wheel_angle_rad / 270.0_f32.to_radians();
    assert!((steer_norm - 20.0 * FIXED_DT).abs() < 1e-6);
    assert!(!v.state.brake_lights_on, "brake=0.08 must keep brake lamp off");
    v.step_fixed_once(
        &s,
        CarInputs {
            brake: 0.11,
            ..CarInputs::default()
        },
    );
    assert!(v.state.brake_lights_on, "brake=0.11 must illuminate brake lamp");

    // 4. Unsprung strut ODE advances smoothly when landing on flat terrain without NaN/divergence.
    let flat = flat_test_stage(0);
    let mut v_drop = VehicleSim::new(
        base_cfg(),
        TyreCompound::default_for(StageSurface::Gravel),
        &flat,
        Vec3::new(0.0, 0.0, 0.6),
        Vec3::NEG_Y,
    );
    for _ in 0..300 {
        v_drop.step_fixed_once(&flat, CarInputs::default());
    }
    assert!(v_drop.state.cog_pos_phys.is_finite());
    assert!(v_drop.state.wheels.iter().all(|w| w.grounded && w.compression.is_finite()));
}

#[test]
fn minor_restart_fade_sync_wiper_edge_and_fingerprint_wheel_rates() {
    let s = stage_from_root(empty_chunk());
    let mut v = new_sim(base_cfg(), &s);

    // Pre-reset queued wiper stroke cleared on full restart while preserving wiper switch.
    v.set_wipers(true);
    v.reset(&s);
    assert!(v.state.wiper_active);
    assert_eq!(v.take_wiper_stroke(), None);

    // `set_stage_start_damage` and full `reset` publish baseline `damper_fade` immediately.
    let d = VehicleDamageState {
        damper_fade: [0.4, 0.3, 0.2, 0.1],
        ..VehicleDamageState::default()
    };
    v.set_stage_start_damage(d);
    assert_eq!(v.state.wheels[0].damper_fade, 0.4);
    v.step_fixed_once(&s, CarInputs::default());
    assert_eq!(v.state.wheels[0].damper_fade, 0.4);
    v.reset(&s);
    assert_eq!(v.state.wheels[0].damper_fade, 0.4);

    // Fingerprint distinguishes differing wheel angular velocity & compression velocity.
    let mut a = new_sim(base_cfg(), &s);
    let mut b = a.clone();
    b.state.wheels[0].angular_velocity = 20.0;
    assert_ne!(a.state.fingerprint(), b.state.fingerprint());
    let mut c_sim = a.clone();
    c_sim.state.wheels[0].compression_vel = 1.5;
    assert_ne!(a.state.fingerprint(), c_sim.state.fingerprint());
    a.step_fixed_once(&s, CarInputs::default());
}

#[test]
fn r2_airborne_strut_chassis_reaction_and_top_mount_positive_damper_term() {
    let s = stage_from_root(empty_chunk());
    let mut c = base_cfg();
    c.drag_coeff = 0.0;
    c.front_downforce_150kmh = 0.0;
    c.rear_downforce_150kmh = 0.0;
    let mut expected_force = 0.0f32;
    let mut expected_overload = 0.0f32;
    for (i, w) in c.wheels.iter_mut().enumerate() {
        w.strut.valid = false;
        let comp =
            (w.droop_strut_len - (w.top_mount_vf.z - w.static_hub_z_vf)).clamp(0.0, w.max_travel);
        let t_lo = w.inner_bump_pos.min(w.outer_droop_pos) - 0.05;
        let t_hi = w.inner_bump_pos.max(w.outer_droop_pos) + 0.02;
        let travel = (w.outer_droop_pos - comp).clamp(t_lo, t_hi);
        let se = w.evaluate_suspension(travel, 0.0, 0.0);
        let damp = se.damper_coeff_ns_m + se.bumpstop_damp_coeff_ns_m;
        let f_static = se.spring_force_n + se.bumpstop_spring_n + se.damper_offset_n;
        let v_next =
            (f_static * FIXED_DT / w.unsprung_mass) / (1.0 + damp * FIXED_DT / w.unsprung_mass);
        let native_pure = f_static + damp * v_next;
        let old_sign = f_static - damp * v_next;
        if i == 0 {
            let thresh = 0.5 * (native_pure + old_sign);
            let span = 10_000.0;
            w.top_mount_dmg_force_thresh_n = thresh;
            w.top_mount_dmg_force_max_n = thresh + span;
            expected_overload = ((native_pure - thresh) / span).powi(2) * (FIXED_DT * 720.0);
        }
        expected_force += v_next * w.unsprung_mass / FIXED_DT;
    }
    let mass = c.mass;
    let mut v = new_sim(c, &s);
    v.step_fixed_once(&s, CarInputs::default());
    let observed_force = ((v.state.linear_vel_phys.z / FIXED_DT) - s.surfaces().gravity_z) * mass;
    assert!(
        (observed_force - expected_force).abs() < 1.0,
        "airborne strut chassis reaction mismatch: expected {expected_force:.3} N, got {observed_force:.3} N"
    );
    assert!(
        (v.state.damage.top_mount_damage[0] - expected_overload).abs() < 1e-6,
        "top-mount overload must use native `+ c * v_next`: expected {expected_overload:.8}, got {:.8}",
        v.state.damage.top_mount_damage[0]
    );
}

#[test]
fn r2_independent_heavy_breakables_never_dilute_knockdown_impulse() {
    let c = base_cfg();
    let probes = build_chassis_probes(&c.chassis, c.cog_vf);
    let run = |inds: &[usize]| {
        let mut s = stage_from_root(empty_chunk());
        for &i in inds {
            let center = probes[i].point_vf.lerp(c.cog_vf, 0.12);
            s.add_synthetic_oriented_box(
                center,
                Vec3::new(0.05, 0.025, 0.04),
                0.0,
                31,
                CollisionObjectKind::BreakableProp {
                    prop_id: i as u32 + 1,
                    mass_kg: 1_000.0,
                    very_soft: false,
                },
            );
        }
        body_step(&s, c.cog_vf, Quat::IDENTITY, 7.5 * Vec3::NEG_Y)
    };
    let (a, _, _, _, _, _) = run(&[3]);
    let (b, _, _, _, _, _) = run(&[5]);
    let (both, _, w_both, _, _, _) = run(&[3, 5]);
    assert_eq!((a.broken_props_delta, b.broken_props_delta), (1, 1));
    assert_eq!(both.broken_props_delta, 2, "both symmetric 1000kg props must break");
    assert!(w_both.z.abs() < 1e-4, "symmetric two-prop hit must produce zero yaw");
}

#[test]
fn r2_brake_wall_first_match_precedence_and_swept_outward_exit_unmasked() {
    // Same-leaf `[soft, regular]` returns soft_only=true (`RBR!0x004e4570`), `[regular, soft]` returns regular.
    let mk_overlap = |first_soft: bool| {
        let mut c = empty_chunk();
        c.has_brake_wall = true;
        c.brake_wall = Some(BrakeWall {
            vertices: Vec::new(),
            nodes: vec![wall_node(0, 2, None, None)],
            leaf_segment_indices: vec![0, 1],
            segments: vec![wall_segment(first_soft), wall_segment(!first_soft)],
        });
        stage_from_root(c)
    };
    let p = Vec3::new(0.0, -7.0, 0.4);
    let s_soft_first = mk_overlap(true);
    let hit_sf = s_soft_first.query_brake_wall(p.truncate(), 2.0).unwrap();
    let (rep_sf, v_sf, _, _, _, _) = body_step(&s_soft_first, p, Quat::IDENTITY, -5.0 * Vec3::Y);
    assert!(hit_sf.soft_only && !rep_sf.brake_wall_active && (v_sf - (-5.0 * Vec3::Y)).length() < 1e-5);

    let s_reg_first = mk_overlap(false);
    let hit_rf = s_reg_first.query_brake_wall(p.truncate(), 2.0).unwrap();
    let (rep_rf, v_rf, _, _, _, _) = body_step(&s_reg_first, p, Quat::IDENTITY, -5.0 * Vec3::Y);
    assert!(!hit_rf.soft_only && rep_rf.brake_wall_active && v_rf.y.abs() < 1e-4);

    // Swept crossing: an earlier inward-facing edge must never mask a later outward exit edge.
    let entering = BrakeWallSegment {
        inner_a: [10.0, 0.16],
        outer_a: [10.0, 0.10],
        inner_b: [-10.0, 0.16],
        outer_b: [-10.0, 0.10],
        inward_normal: [0.0, 1.0],
        soft_only: false,
        respawn_on_contact: false,
    };
    let exiting = BrakeWallSegment {
        inner_a: [-10.0, 0.18],
        outer_a: [-10.0, 0.22],
        inner_b: [10.0, 0.18],
        outer_b: [10.0, 0.22],
        inward_normal: [0.0, -1.0],
        soft_only: false,
        respawn_on_contact: false,
    };
    let mut c = empty_chunk();
    c.has_brake_wall = true;
    c.brake_wall = Some(BrakeWall {
        vertices: Vec::new(),
        nodes: vec![BrakeWallNode {
            center: [0.0, 0.16],
            half_extents: [10.0, 0.08],
            ..wall_node(0, 2, None, None)
        }],
        leaf_segment_indices: vec![0, 1],
        segments: vec![entering, exiting],
    });
    let s_two = stage_from_root(c);
    let (rep_two, v_two, _, _, _, _) = body_step(&s_two, Vec3::Z, Quat::IDENTITY, 100.0 * Vec3::Y);
    assert!(rep_two.brake_wall_active && v_two.y.abs() < 1e-3);
}

#[test]
fn r2_water_open_interval_occlusion_and_finite_quat_norm_overflow() {
    let eval_slab = |z: f32| {
        let mut c = plane_chunk(z, 0.0);
        c.water_volumes.push(WaterVolume {
            vertices: [
                [-2.0, -2.0, 4.0, 0.0],
                [2.0, -2.0, 4.0, 0.0],
                [2.0, 2.0, 4.0, 0.0],
                [-2.0, 2.0, 4.0, 0.0],
            ],
        });
        stage_from_root(c).query_water_depth(Vec3::ZERO)
    };
    assert_eq!(
        [0.0, 0.01, 0.1, 3.99, 4.0].map(eval_slab),
        [4.0, 0.0, 0.0, 0.0, 4.0]
    );

    // Finite quaternion with overflowing squared norm must sanitize to unit norm in VehicleSim & props.
    let s = stage_from_root(empty_chunk());
    let q_big = Quat::from_xyzw(1e20, 0.0, 0.0, 0.0);
    let mut v = new_sim(base_cfg(), &s);
    v.state.orientation_phys = q_big;
    v.step_fixed_once(&s, CarInputs::default());
    assert!((v.state.orientation_phys.length_squared() - 1.0).abs() < 1e-5);

    let mut props = [DynamicPropBody {
        id: 1,
        kind: DynamicPropKind::BreakableProp,
        source_prop_id: None,
        initial_pos_phys: Vec3::new(0.0, 0.0, 4.0),
        initial_rot_phys: q_big,
        pos_phys: Vec3::new(0.0, 0.0, 4.0),
        rot_phys: q_big,
        vel_phys: Vec3::ZERO,
        ang_vel_phys: Vec3::ZERO,
        half_extents: Vec3::splat(0.4),
        color_rgb: [1.0; 3],
        age_s: 0.0,
        settled: false,
        inv_inertia_diag: rbr_physics::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
        sleep_delay_s: rbr_physics::collision::BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
        linear_sleep_vel: rbr_physics::collision::BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
        angular_sleep_vel: rbr_physics::collision::BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
        low_vel_elapsed_s: 0.0,
    }];
    step_dynamic_props(&mut props, &s, FIXED_DT);
    assert!((props[0].rot_phys.length_squared() - 1.0).abs() < 1e-5);
}

#[test]
fn r3_brake_wall_right_leaf_first_precedence_matches_native_0x4e3dc0() {
    let build_two_leaf = |left_soft: bool, right_soft: bool| {
        let mut c = empty_chunk();
        c.has_brake_wall = true;
        c.brake_wall = Some(BrakeWall {
            vertices: Vec::new(),
            nodes: vec![
                wall_node(0, 0, Some(1), Some(2)),
                wall_node(0, 1, None, None),
                wall_node(1, 1, None, None),
            ],
            leaf_segment_indices: vec![0, 1],
            segments: vec![wall_segment(left_soft), wall_segment(right_soft)],
        });
        stage_from_root(c)
    };
    let p = Vec2::new(0.0, -7.0);
    // Native `RBR!0x004e3dc0` pushes left then right onto its LIFO stack -> visits right leaf first.
    let s_soft_left_reg_right = build_two_leaf(true, false);
    let h_lr = s_soft_left_reg_right
        .query_brake_wall(p, 2.0)
        .expect("overlapping sibling leaves hit");
    assert!(
        !h_lr.soft_only,
        "right regular leaf must win over left soft-only leaf (RBR!0x004e3dc0)"
    );
    let (_, v_lr, _, _, _, _) = body_step(
        &s_soft_left_reg_right,
        Vec3::new(0.0, -7.0, 4.0),
        Quat::IDENTITY,
        Vec3::new(0.0, -5.0, 0.0),
    );
    assert!(
        v_lr.y >= -0.01,
        "right regular leaf must stop outward velocity, got {}",
        v_lr.y
    );

    let s_reg_left_soft_right = build_two_leaf(false, true);
    let h_rl = s_reg_left_soft_right
        .query_brake_wall(p, 2.0)
        .expect("overlapping sibling leaves hit");
    assert!(
        h_rl.soft_only,
        "right soft-only leaf must win over left regular leaf (RBR!0x004e3dc0)"
    );
    let (_, v_rl, _, _, _, _) = body_step(
        &s_reg_left_soft_right,
        Vec3::new(0.0, -7.0, 4.0),
        Quat::IDENTITY,
        Vec3::new(0.0, -5.0, 0.0),
    );
    assert!(
        (v_rl.y + 5.0).abs() < 1e-4,
        "right soft-only leaf must NOT brake outward velocity, got {}",
        v_rl.y
    );
}

#[test]
fn r3_grounded_strut_projects_full_3d_tyre_force_onto_inclined_strut_axis() {
    let mut smooth_db = rbr_physics::SurfaceDatabase::default();
    let mut smooth = rbr_physics::SurfaceMaterial::fallback(0);
    smooth.bump_amplitude = 0.0;
    smooth_db.insert_material(smooth);
    let flat = rbr_physics::flat_test_stage_with_surfaces(0, smooth_db);
    let mut c = base_cfg();
    // Install a valid inclined McPherson strut geometry (SAI ~12 deg, matching C3 WRC gravel).
    for (i, w) in c.wheels.iter_mut().enumerate() {
        let sign_x = if i % 2 == 0 { 1.0f32 } else { -1.0 };
        let y = if i < 2 { -2.53 } else { 0.0 };
        w.top_mount_vf = Vec3::new(0.55 * sign_x, y, 0.72);
        w.strut = rbr_physics::StrutKinematicsConfig {
            valid: true,
            is_left: i % 2 == 0,
            is_steered: i < 2,
            top_mount_vf: w.top_mount_vf,
            joint_mount_vf: Vec3::new(0.345 * sign_x, y, 0.135),
            joint_axis_vf: Vec3::NEG_Y,
            wishbone_len: 0.43,
            wishbone_sign: -sign_x,
            steer_mount_vf: Vec3::new(0.305 * sign_x, y + 0.12, 0.185),
            steer_axis_vf: Vec3::X,
            steer_rod_len: 0.44,
            steer_sign: -sign_x,
            rod_mount_sf: Vec3::new(-0.008, 0.115 * sign_x, 0.062),
            hub_point_sf: Vec3::new(0.075, 0.0, 0.11),
            strut_dim_x: -0.09,
            strut_dim_z_eff: 0.465,
            wheel_axis_inclination: 0.0,
            hub_offset: -0.045,
        };
    }

    let step_at_vx = |vx: f32| {
        let mut v = new_sim(c.clone(), &flat);
        for _ in 0..30 {
            v.step_fixed_once(&flat, CarInputs::default());
        }
        v.state.linear_vel_phys = Vec3::new(vx, -12.0, 0.0);
        v.step_fixed_once(&flat, CarInputs::default());
        (v.state.wheels[0].compression_vel, v.state.wheels[1].compression_vel)
    };
    let (lf_neg, rf_neg) = step_at_vx(-8.0);
    let (lf_pos, rf_pos) = step_at_vx(8.0);
    assert!(
        (lf_neg - lf_pos).abs() > 0.03,
        "tangential tyre force must project onto inclined LF strut axis: vx=-8 -> {lf_neg:.6}, vx=+8 -> {lf_pos:.6}"
    );
    assert!(
        (lf_neg - rf_pos).abs() < 1e-3 && (lf_pos - rf_neg).abs() < 1e-3,
        "mirrored lateral slip must mirror inclined strut velocities: neg=({lf_neg:.5},{rf_neg:.5}) pos=({lf_pos:.5},{rf_pos:.5})"
    );
}

#[test]
fn r3_coupled_breakable_solver_activates_initially_tangent_contact() {
    let c = base_cfg();
    let probes = build_chassis_probes(&c.chassis, c.cog_vf);
    let mut s = stage_from_root(empty_chunk());
    // Probe 3 = FrontLeft bumper corner (normal = +Y, v_n = -30 m/s);
    // Probe 12 = SideLeft body probe (normal = -X, v_n = 0.0 m/s, initially tangent!).
    let p_fl = probes[3].point_vf;
    let p_side = probes[12].point_vf;
    s.add_synthetic_oriented_box(
        p_fl.lerp(c.cog_vf, 0.12),
        Vec3::new(0.05, 0.025, 0.04),
        0.0,
        31,
        CollisionObjectKind::BreakableProp {
            prop_id: 1,
            mass_kg: 1_000.0,
            very_soft: false,
        },
    );
    s.add_synthetic_oriented_box(
        p_side.lerp(c.cog_vf, 0.12),
        Vec3::new(0.025, 0.06, 0.05),
        0.0,
        31,
        CollisionObjectKind::BreakableProp {
            prop_id: 2,
            mass_kg: 120.0,
            very_soft: false,
        },
    );

    let h_fl = s
        .raycast_chassis_segment(c.cog_vf, p_fl, &BTreeSet::new())
        .expect("fl hit");
    let h_side = s
        .raycast_chassis_segment(c.cog_vf, p_side, &BTreeSet::new())
        .expect("side hit");
    let n = [h_fl.surface.normal, h_side.surface.normal];
    let r = [
        h_fl.surface.position - c.cog_vf,
        h_side.surface.position - c.cog_vf,
    ];
    let masses = [1_000.0f32, 120.0f32];
    let k = |a: usize, b: usize| {
        n[a].dot(n[b]) / c.mass
            + 0.6 * (r[a].cross(n[a]) / c.inertia_diag).dot(r[b].cross(n[b]))
            + if a == b { 1.0 / masses[a] } else { 0.0 }
    };
    let (aa, ab, bb) = (k(0, 0), k(0, 1), k(1, 1));
    let det = aa * bb - ab * ab;
    let rhs = -1.08 * Vec3::new(0.0, -30.0, 0.0).dot(n[0]);
    let j_exact = [bb * rhs / det, -ab * rhs / det];
    assert!(det > 0.0 && j_exact[0] > 2_200.0 && j_exact[1] > 180.0);

    let (mut pos, mut lin, mut ang, mut f, mut t) = (
        c.cog_vf,
        Vec3::new(0.0, -30.0, 0.0),
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut knocked = BTreeSet::new();
    let rep = step_chassis_collision(
        &s,
        &c.chassis,
        c.cog_vf,
        c.mass,
        c.inertia_diag,
        FIXED_DT,
        &mut pos,
        Quat::IDENTITY,
        &mut lin,
        &mut ang,
        &mut f,
        &mut t,
        &mut VehicleDamageState::default(),
        &mut knocked,
        &mut Vec::new(),
        &mut 1,
    );
    assert_eq!(
        knocked,
        BTreeSet::from([1u32, 2u32]),
        "rotational coupling from FL hit must activate & knock down initially tangent side prop: knocked={knocked:?}, total_j={:.1}",
        rep.total_impulse_ns
    );
    assert!(
        (rep.total_impulse_ns - (j_exact[0] + j_exact[1])).abs() < 1.0,
        "coupled Jacobi total impulse must match exact 2x2 SPD solution: got {:.3}, expected {:.3}",
        rep.total_impulse_ns,
        j_exact[0] + j_exact[1]
    );
    // Relative normal velocity against the recoiling 120 kg prop (`v_prop = -n1 * j1 / m1`) must be >= -1e-2.
    let v_prop_n = -j_exact[1] / masses[1];
    let v_rel_side_n = (lin + ang.cross(r[1])).dot(n[1]) - v_prop_n;
    assert!(
        v_rel_side_n >= -1e-2,
        "activated tangent side contact must satisfy complementarity relative to prop recoil, got {v_rel_side_n:.4} m/s"
    );
}

#[test]
fn r3_water_open_interval_occlusion_near_endpoints_and_high_altitude() {
    let make_water_stage = |water_z: f32, decks: &[f32]| {
        let mut root = empty_chunk();
        root.water_volumes.push(WaterVolume {
            vertices: [
                [-10.0, -10.0, water_z, 0.0],
                [10.0, -10.0, water_z, 0.0],
                [10.0, 10.0, water_z, 0.0],
                [-10.0, 10.0, water_z, 0.0],
            ],
        });
        let subchunks: Vec<ColChunk> = decks.iter().map(|&z| plane_chunk(z, 0.0)).collect();
        StageCollision::from_parts(ColFile { root, subchunks }, None, SurfaceDatabase::default())
    };

    // Near endpoints `(0.0, 4.0)`: coplanar endpoints unoccluded, 50 um interior decks occluded.
    assert!((make_water_stage(4.0, &[0.0]).query_water_depth(Vec3::ZERO) - 4.0).abs() < 1e-4);
    assert_eq!(make_water_stage(4.0, &[0.000_05]).query_water_depth(Vec3::ZERO), 0.0);
    assert_eq!(make_water_stage(4.0, &[2.0]).query_water_depth(Vec3::ZERO), 0.0);
    assert_eq!(make_water_stage(4.0, &[3.999_95]).query_water_depth(Vec3::ZERO), 0.0);
    assert!((make_water_stage(4.0, &[4.0]).query_water_depth(Vec3::ZERO) - 4.0).abs() < 1e-4);

    // High altitude `(4096.0, 4100.0)` where `4096.0f32 + 1e-4f32 == 4096.0f32`:
    // coplanar endpoints stay unoccluded, interior deck occludes even alongside a coplanar floor.
    let q_hi = Vec3::new(0.0, 0.0, 4096.0);
    assert!((make_water_stage(4100.0, &[4096.0]).query_water_depth(q_hi) - 4.0).abs() < 1e-4);
    assert!((make_water_stage(4100.0, &[4100.0]).query_water_depth(q_hi) - 4.0).abs() < 1e-4);
    assert_eq!(make_water_stage(4100.0, &[4096.5]).query_water_depth(q_hi), 0.0);
    assert_eq!(make_water_stage(4100.0, &[4096.0, 4098.0]).query_water_depth(q_hi), 0.0);
}

#[test]
fn r3_public_collision_solvers_sanitize_overflowing_quaternion_norms() {
    let q_over = Quat::from_xyzw(1e20, 0.0, 0.0, 0.0);
    let c = base_cfg();
    let mut s = stage_from_root(empty_chunk());
    let y = c.chassis.front_y + 0.18;
    s.add_synthetic_prop_box(
        Vec3::new(-10.0, y - 0.3, -4.0),
        Vec3::new(10.0, y, 4.0),
        31,
        CollisionObjectKind::RigidProp,
    );
    let (rep_id, v_id, w_id, _, _, _) =
        body_step(&s, c.cog_vf, Quat::IDENTITY, Vec3::new(0.0, -22.0, 0.0));
    let (rep_ov, v_ov, w_ov, _, _, _) =
        body_step(&s, c.cog_vf, q_over, Vec3::new(0.0, -22.0, 0.0));
    assert_eq!(rep_ov.active_contacts, rep_id.active_contacts);
    assert!((rep_ov.total_impulse_ns - rep_id.total_impulse_ns).abs() < 1e-3);
    assert!((v_ov - v_id).length() < 1e-5 && (w_ov - w_id).length() < 1e-5);

    let inv_i = Vec3::new(1.0 / 1200.0, 1.0 / 500.0, 1.0 / 1600.0);
    let (mut lv_id, mut av_id) = (Vec3::new(-1.5, -14.0, 0.0), Vec3::new(0.0, 0.0, 0.5));
    let (mut lv_ov, mut av_ov) = (lv_id, av_id);
    let (jn_id, imp_id) = solve_hard_contact_impulse(
        Vec3::new(0.8, -1.6, 0.2),
        Vec3::Y,
        Vec3::ZERO,
        Quat::IDENTITY,
        1.0 / 1200.0,
        inv_i,
        0.35,
        0.55,
        0.10,
        0.25,
        &mut lv_id,
        &mut av_id,
    );
    let (jn_ov, imp_ov) = solve_hard_contact_impulse(
        Vec3::new(0.8, -1.6, 0.2),
        Vec3::Y,
        Vec3::ZERO,
        q_over,
        1.0 / 1200.0,
        inv_i,
        0.35,
        0.55,
        0.10,
        0.25,
        &mut lv_ov,
        &mut av_ov,
    );
    assert!((jn_ov - jn_id).abs() < 1e-4 && (imp_ov - imp_id).length() < 1e-4);
    assert!((lv_ov - lv_id).length() < 1e-5 && (av_ov - av_id).length() < 1e-5);
}

#[test]
fn r3_wheel_damage_mass_scaling_unclamped_at_500kg_and_scales_axle_thresholds() {
    // 1. Exact `NGP!0x1005e730` + `0x100b7f20` + `0x100b8080` mass scaling (`0.000714 * mass`) with
    //    no 0.4 floor across supported car masses [500, 3500] kg.
    for mass in [500.0f32, 550.0, 1280.0, 3500.0] {
        let lsp_txt = format!(
            "((\"PhysicsEngine\" DefManager ((\"Car\" (\"CAR_ROOT\" InverseMass {:.9})))))",
            1.0 / mass
        );
        let doc = LspDocument::parse_str(&lsp_txt).expect("valid LSP");
        let empty = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("empty LSP");
        let cfg = CarPhysicsConfig::from_documents(
            "MassScale".into(),
            StageSurface::Gravel,
            &doc,
            &empty,
            None,
            None,
        )
        .expect("cfg");
        let scale = mass * 0.000_714;
        assert!(
            (cfg.wheels[0].top_mount_dmg_force_thresh_n - 32_000.0 * scale).abs() < 1.0,
            "mass={mass}: expected top_mount thresh {:.2}, got {:.2}",
            32_000.0 * scale,
            cfg.wheels[0].top_mount_dmg_force_thresh_n
        );
        assert!((cfg.wheels[0].top_mount_dmg_force_max_n - 70_000.0 * scale).abs() < 1.0);
        assert!((cfg.wheels[0].axis_inclination_dmg_angle_rad - 0.349).abs() < 1e-4);
        assert!((cfg.wheels[0].hub_dmg_torque_thresh_nm - 8_000.0 * scale).abs() < 1.0);
        assert!((cfg.wheels[0].hub_dmg_torque_max_nm - 60_000.0 * scale).abs() < 1.0);
    }

    // 2. Differential check of NGP mass-scaled lateral axle damage (`28000 * scale .. 60000 * scale`):
    //    at 1280 kg (`low = 25589.76 N`) vs 1400 kg (`low = 27988.80 N`) under the exact same
    //    single-tick lateral load (~26.5 kN), 1280 kg accumulates axle damage while 1400 kg stays 0.
    let run_single_lateral_tick = |mass_kg: f32| {
        let flat = flat_test_stage(37);
        let mut cfg = base_cfg();
        cfg.mass = mass_kg;
        for w in &mut cfg.wheels {
            w.strut.valid = false;
            w.unsprung_mass = 35.0;
            w.spring_stiffness = 1_000_000.0;
        }
        let mut tyre = TyreCompound::default_for(StageSurface::Tarmac);
        tyre.carcass_stiffness_vertical = 500_000.0;
        tyre.carcass_stiffness_lateral = 2_000_000.0;
        tyre.cornering_grip_factor = [1.0; 8];
        // Build with reference 1280 kg static pose so both mass runs share identical geometry & tyre deflection.
        let mut cfg_init = cfg.clone();
        cfg_init.mass = 1_280.0;
        let mut sim = VehicleSim::new(cfg_init, tyre, &flat, Vec3::ZERO, Vec3::NEG_Y);
        sim.config.mass = mass_kg;
        sim.state.cog_pos_phys.z -= 0.098;
        sim.state.linear_vel_phys = Vec3::new(20.0, 0.0, 0.0);
        sim.step_fixed_once(&flat, CarInputs::default());
        (sim.state.damage.steering_rod_damage[0], sim.state.wheels[0].normal_load)
    };
    let (dmg_1280, fz_1280) = run_single_lateral_tick(1_280.0);
    let (dmg_1400, fz_1400) = run_single_lateral_tick(1_400.0);
    assert!(
        dmg_1280 > 0.0 && dmg_1400 == 0.0,
        "NGP mass-scaled axle damage must fire at 1280 kg ({dmg_1280:.5}, fz={fz_1280:.0}) and stay 0 at 1400 kg ({dmg_1400:.5}, fz={fz_1400:.0})"
    );
}

#[test]
fn r4_sloped_water_endpoint_planes_use_exact_signed_orient3d() {
    let q = Vec3::new(1.0, 1.0, 0.0);
    let cases = [
        // Exact intersection at (1, 1) is z = 2 - 1 - 1 = 0.0 (lower endpoint -> NOT interior!).
        ("sloped_floor_at_z0", [[0.0, 0.0, 2.0], [7.0, 0.0, -5.0], [0.0, 5.0, -3.0]], 4.0),
        // Exact intersection at (1, 1) is z = 3*1 + 1 = 4.0 (upper endpoint -> NOT interior!).
        ("sloped_ceiling_at_z4", [[0.0, 0.0, 0.0], [5.0, 0.0, 15.0], [0.0, 7.0, 7.0]], 4.0),
        // Exact intersection at (1, 1) is z = 2.0 (strictly inside (0, 4) -> occluded!).
        ("interior_deck_at_z2", [[0.0, 0.0, 2.0], [7.0, 0.0, 2.0], [0.0, 5.0, 2.0]], 0.0),
        // Sloped triangle strictly inside (0, 4): at (1, 1), z = 2.0 - 0.5 - 0.5 = 1.0 -> occluded!
        ("sloped_interior_at_z1", [[0.0, 0.0, 2.0], [2.0, 0.0, 1.0], [0.0, 2.0, 1.0]], 0.0),
    ];
    for (name, verts, want) in cases {
        let mut ch = plane_chunk(2.0, 0.0);
        ch.vertices = verts.to_vec();
        ch.bvh_nodes[0].aabb = Aabb {
            min: std::array::from_fn(|k| verts.iter().map(|v| v[k]).fold(f32::INFINITY, f32::min)),
            max: std::array::from_fn(|k| {
                verts.iter().map(|v| v[k]).fold(f32::NEG_INFINITY, f32::max)
            }),
        };
        let mut stage = stage_from_root(ch);
        stage.add_synthetic_water_volume(0.0, 0.0, 2.0, 2.0, 4.0);
        let got = stage.query_water_depth(q);
        assert_eq!(
            got, want,
            "{name}: sloped plane exact endpoint check failed (got {got}, expected {want})"
        );
    }
}

#[test]
fn r4_inactive_breakable_contacts_never_degrade_active_knockdown() {
    let mut c = base_cfg();
    c.chassis.beltline_z = c.cog_vf.z;
    let p = build_chassis_probes(&c.chassis, c.cog_vf)[4].point_vf;
    let center = p.lerp(c.cog_vf, 0.12);
    let main_mass: f32 = 1_000.0;
    let k = c.mass.recip() + main_mass.recip();
    let speed = 2_250.0 * k / 1.08;

    let run = |surround: bool| {
        let mut s = stage_from_root(empty_chunk());
        s.add_synthetic_oriented_box(
            center,
            Vec3::new(0.055, 0.025, 0.03),
            0.0,
            31,
            CollisionObjectKind::BreakableProp {
                prop_id: 1,
                mass_kg: main_mass,
                very_soft: false,
            },
        );
        if surround {
            let rear_y = c.cog_vf.y + 0.28;
            let side_x = c.chassis.half_width * 0.55;
            for (id, lo, hi) in [
                (2, Vec3::new(-10.0, rear_y, -4.0), Vec3::new(10.0, rear_y + 0.05, 4.0)),
                (3, Vec3::new(side_x, -10.0, -4.0), Vec3::new(side_x + 0.05, 10.0, 4.0)),
                (4, Vec3::new(-side_x - 0.05, -10.0, -4.0), Vec3::new(-side_x, 10.0, 4.0)),
            ] {
                s.add_synthetic_prop_box(
                    lo,
                    hi,
                    31,
                    CollisionObjectKind::BreakableProp {
                        prop_id: id,
                        mass_kg: 120.0,
                        very_soft: false,
                    },
                );
            }
        }
        let (mut pos, mut v, mut w, mut f, mut t) = (
            c.cog_vf,
            -speed * Vec3::Y,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let mut knocked = BTreeSet::new();
        let rep = step_chassis_collision(
            &s,
            &c.chassis,
            c.cog_vf,
            c.mass,
            c.inertia_diag,
            FIXED_DT,
            &mut pos,
            Quat::IDENTITY,
            &mut v,
            &mut w,
            &mut f,
            &mut t,
            &mut VehicleDamageState::default(),
            &mut knocked,
            &mut Vec::new(),
            &mut 1,
        );
        (rep, knocked)
    };
    let (alone, knocked_alone) = run(false);
    let (crowded, knocked_crowded) = run(true);
    assert_eq!(alone.active_contacts, 1);
    assert!(crowded.active_contacts >= 18);
    assert_eq!(knocked_alone, BTreeSet::from([1u32]));
    assert_eq!(knocked_crowded, knocked_alone);
    assert!(
        (crowded.total_impulse_ns - alone.total_impulse_ns).abs() < 1e-2,
        "inactive contacts must not degrade active impulse: alone={:.4}, crowded={:.4}",
        alone.total_impulse_ns,
        crowded.total_impulse_ns
    );
}

#[test]
fn r5_same_prop_opposing_contacts_and_overlapping_box_never_manufacture_knockdown() {
    let mut c = base_cfg();
    c.chassis.beltline_z = c.cog_vf.z;
    let speed = 0.5f32;
    let mass = 1_000.0f32;
    let kind = CollisionObjectKind::BreakableProp {
        prop_id: 1,
        mass_kg: mass,
        very_soft: false,
    };
    let k = c.mass.recip() + mass.recip();
    let j_isolated = 1.08 * speed / k;
    let j_inelastic = speed / k;

    // 1. Two disjoint opposing lobes of the same `prop_id = 1` (+Y front, -Y rear) at 0.5 m/s crawl:
    //    must converge cleanly to the inelastic impulse without pumping canceling nullspace impulses.
    let mut s_opp = stage_from_root(empty_chunk());
    s_opp.add_synthetic_oriented_box(
        c.cog_vf - 0.45 * Vec3::Y,
        Vec3::new(0.035, 0.025, 0.016),
        0.0,
        31,
        kind,
    );
    s_opp.add_synthetic_oriented_box(
        c.cog_vf + 0.45 * Vec3::Y,
        Vec3::new(0.035, 0.025, 0.016),
        0.0,
        31,
        kind,
    );
    let (mut pos, mut v, mut w, mut f, mut t) = (
        c.cog_vf,
        -speed * Vec3::Y,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut dmg = VehicleDamageState::default();
    let mut broken = BTreeSet::new();
    let rep = step_chassis_collision(
        &s_opp,
        &c.chassis,
        c.cog_vf,
        c.mass,
        c.inertia_diag,
        FIXED_DT,
        &mut pos,
        Quat::IDENTITY,
        &mut v,
        &mut w,
        &mut f,
        &mut t,
        &mut dmg,
        &mut broken,
        &mut Vec::new(),
        &mut 1,
    );
    let net_j = (v.y + speed) * c.mass;
    assert_eq!(rep.active_contacts, 2);
    assert_eq!(w, Vec3::ZERO);
    assert!(
        (net_j - j_inelastic).abs() < 1e-2 && (rep.total_impulse_ns - j_inelastic).abs() < 1e-2,
        "opposing same-prop contacts must settle at inelastic impulse {j_inelastic:.3} N·s: total={:.3}, net={net_j:.3}",
        rep.total_impulse_ns
    );
    assert!(broken.is_empty(), "opposing same-prop contacts must not break prop: {broken:?}");
    assert_eq!(dmg.radiator_damage, 0.0);
    assert_eq!(dmg.engine_health, 1.0);

    // 2. Single box collider overlapping CoG (20+ contacts across all 6 faces) at 0.5 m/s crawl:
    //    must stay bounded near inelastic impulse with zero fake knockdown or engine/radiator damage.
    let mut s_box = stage_from_root(empty_chunk());
    let half = Vec3::new(1.1, 0.425, 1.5);
    s_box.add_synthetic_prop_box(c.cog_vf - half, c.cog_vf + half, 31, kind);
    let (mut pos2, mut v2, mut w2, mut f2, mut t2) = (
        c.cog_vf,
        -speed * Vec3::Y,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut dmg2 = VehicleDamageState::default();
    let mut broken2 = BTreeSet::new();
    let rep2 = step_chassis_collision(
        &s_box,
        &c.chassis,
        c.cog_vf,
        c.mass,
        c.inertia_diag,
        FIXED_DT,
        &mut pos2,
        Quat::IDENTITY,
        &mut v2,
        &mut w2,
        &mut f2,
        &mut t2,
        &mut dmg2,
        &mut broken2,
        &mut Vec::new(),
        &mut 1,
    );
    let net_j2 = (v2.y + speed) * c.mass;
    assert!(rep2.active_contacts > 2);
    assert!(
        net_j2 > 0.0 && net_j2 < j_isolated + 1e-2 && rep2.total_impulse_ns < j_isolated * 1.5,
        "overlapping box at 0.5 m/s must not manufacture huge opposing impulses: total={:.3}, net={net_j2:.3}",
        rep2.total_impulse_ns
    );
    assert!(broken2.is_empty(), "overlapping box at 0.5 m/s must not break prop: {broken2:?}");
    assert_eq!(dmg2.radiator_damage, 0.0);
    assert_eq!(dmg2.engine_health, 1.0);

    // 3. Two distinct very heavy (100,000 kg) opposing props must not pinch or manufacture huge
    //    cross-prop separation impulses at a 0.5 m/s crawl.
    let mut s_heavy = stage_from_root(empty_chunk());
    s_heavy.add_synthetic_oriented_box(
        c.cog_vf - 0.45 * Vec3::Y,
        Vec3::new(0.035, 0.025, 0.016),
        0.0,
        31,
        CollisionObjectKind::BreakableProp {
            prop_id: 1,
            mass_kg: 100_000.0,
            very_soft: false,
        },
    );
    s_heavy.add_synthetic_oriented_box(
        c.cog_vf + 0.45 * Vec3::Y,
        Vec3::new(0.035, 0.025, 0.016),
        0.0,
        31,
        CollisionObjectKind::BreakableProp {
            prop_id: 2,
            mass_kg: 100_000.0,
            very_soft: false,
        },
    );
    let (mut pos3, mut v3, mut w3, mut f3, mut t3) = (
        c.cog_vf,
        -speed * Vec3::Y,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut dmg3 = VehicleDamageState::default();
    let mut broken3 = BTreeSet::new();
    let rep3 = step_chassis_collision(
        &s_heavy,
        &c.chassis,
        c.cog_vf,
        c.mass,
        c.inertia_diag,
        FIXED_DT,
        &mut pos3,
        Quat::IDENTITY,
        &mut v3,
        &mut w3,
        &mut f3,
        &mut t3,
        &mut dmg3,
        &mut broken3,
        &mut Vec::new(),
        &mut 1,
    );
    assert!(
        rep3.total_impulse_ns < 800.0 && broken3.is_empty(),
        "two distinct 100t opposing props must not pinch at 0.5 m/s: total={:.3}, broken={broken3:?}",
        rep3.total_impulse_ns
    );
}

#[test]
fn r6_same_prop_rebound_mixed_null_pair_and_shallow_wedge_convergence() {
    // 1. Feasible same-prop coupled rebound (`prop_id = 1` at FL + SideLeft, 3.8 m/s):
    //    must preserve exact Newton/Poisson-plus-projection rebound (`2279.18 N·s`) and knock down.
    let c = base_cfg();
    let probes = build_chassis_probes(&c.chassis, c.cog_vf);
    let mut s_same_r3 = stage_from_root(empty_chunk());
    let kind_1t = CollisionObjectKind::BreakableProp {
        prop_id: 1,
        mass_kg: 1_000.0,
        very_soft: false,
    };
    s_same_r3.add_synthetic_oriented_box(
        probes[3].point_vf.lerp(c.cog_vf, 0.12),
        Vec3::new(0.05, 0.025, 0.04),
        0.0,
        31,
        kind_1t,
    );
    s_same_r3.add_synthetic_oriented_box(
        probes[12].point_vf.lerp(c.cog_vf, 0.12),
        Vec3::new(0.025, 0.06, 0.05),
        0.0,
        31,
        kind_1t,
    );
    let (mut pos, mut v, mut w, mut f, mut t) = (
        c.cog_vf,
        -3.8 * Vec3::Y,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut broken = BTreeSet::new();
    let rep = step_chassis_collision(
        &s_same_r3,
        &c.chassis,
        c.cog_vf,
        c.mass,
        c.inertia_diag,
        FIXED_DT,
        &mut pos,
        Quat::IDENTITY,
        &mut v,
        &mut w,
        &mut f,
        &mut t,
        &mut VehicleDamageState::default(),
        &mut broken,
        &mut Vec::new(),
        &mut 1,
    );
    assert_eq!(rep.active_contacts, 2);
    assert!(
        broken.contains(&1) && (rep.total_impulse_ns - 2_279.182_7).abs() < 0.25,
        "feasible same-prop coupled rebound must match exact 2279.18 N·s and knock down: total={:.3}, broken={broken:?}",
        rep.total_impulse_ns
    );

    // 2. Mixed props with opposing collinear contacts on a 3,000 kg prop + 333.3 kg front prop at
    //    2.637 m/s: minimum-norm realization must strip the cancelling null pair so prop #1 stays
    //    at 2181.30 N·s (< 2200 N·s) under both insertion orders.
    let mut c_belt = base_cfg();
    c_belt.chassis.beltline_z = c_belt.cog_vf.z;
    let bp = build_chassis_probes(&c_belt.chassis, c_belt.cog_vf);
    for reverse in [false, true] {
        let mut s_mix = stage_from_root(empty_chunk());
        let mut boxes = vec![
            (
                c_belt.cog_vf - 0.45 * Vec3::Y,
                Vec3::new(0.035, 0.025, 0.016),
                CollisionObjectKind::BreakableProp {
                    prop_id: 1,
                    mass_kg: 3_000.0,
                    very_soft: false,
                },
            ),
            (
                c_belt.cog_vf + 0.45 * Vec3::Y,
                Vec3::new(0.035, 0.025, 0.016),
                CollisionObjectKind::BreakableProp {
                    prop_id: 1,
                    mass_kg: 3_000.0,
                    very_soft: false,
                },
            ),
            (
                c_belt.cog_vf + (bp[3].point_vf - c_belt.cog_vf) * 0.55,
                Vec3::new(0.036, 0.024, 0.016),
                CollisionObjectKind::BreakableProp {
                    prop_id: 2,
                    mass_kg: 333.3,
                    very_soft: false,
                },
            ),
            (
                c_belt.cog_vf + (bp[5].point_vf - c_belt.cog_vf) * 0.55,
                Vec3::new(0.036, 0.024, 0.016),
                CollisionObjectKind::BreakableProp {
                    prop_id: 2,
                    mass_kg: 333.3,
                    very_soft: false,
                },
            ),
        ];
        if reverse {
            boxes.reverse();
        }
        for (center, half, kind) in boxes {
            s_mix.add_synthetic_oriented_box(center, half, 0.0, 31, kind);
        }
        let (mut p2, mut v2, mut w2, mut f2, mut t2) = (
            c_belt.cog_vf,
            -2.637 * Vec3::Y,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let mut b2 = BTreeSet::new();
        let rep2 = step_chassis_collision(
            &s_mix,
            &c_belt.chassis,
            c_belt.cog_vf,
            c_belt.mass,
            c_belt.inertia_diag,
            FIXED_DT,
            &mut p2,
            Quat::IDENTITY,
            &mut v2,
            &mut w2,
            &mut f2,
            &mut t2,
            &mut VehicleDamageState::default(),
            &mut b2,
            &mut Vec::new(),
            &mut 1,
        );
        assert_eq!(rep2.active_contacts, 4);
        assert!(
            !b2.contains(&1) && (rep2.peak_impulse_ns - 2_181.30).abs() < 0.25,
            "reverse={reverse}: cancelling null pair must be stripped leaving prop #1 at 2181.30 N·s: peak={:.3}, broken={b2:?}",
            rep2.peak_impulse_ns
        );
    }

    // 3. Ill-conditioned shallow wedge (`±0.035 rad`, `kappa ~ 915`) must converge to exact zero
    //    residual in BOTH Stage 1 compression (0.5 m/s) AND Stage 2 cross-prop rebound projection
    //    (+3.5 m/s against a 100,000 kg rear prop).
    let build_wedge_stage = |with_rear_100t: bool| {
        let mut s = stage_from_root(empty_chunk());
        for i in [3usize, 5] {
            let side = if i == 3 { 1.0f32 } else { -1.0 };
            let yaw = -side * 0.035;
            let normal = Quat::from_rotation_z(yaw) * (-side * Vec3::X);
            let half = Vec3::new(0.012, 0.032, 0.015);
            let face = c_belt.cog_vf + (bp[i].point_vf - c_belt.cog_vf) * 0.50;
            s.add_synthetic_oriented_box(face - half.x * normal, half, yaw, 31, kind_1t);
        }
        if with_rear_100t {
            s.add_synthetic_oriented_box(
                c_belt.cog_vf + 0.45 * Vec3::Y,
                Vec3::new(0.035, 0.025, 0.016),
                0.0,
                31,
                CollisionObjectKind::BreakableProp {
                    prop_id: 2,
                    mass_kg: 100_000.0,
                    very_soft: false,
                },
            );
        }
        s
    };

    // 3a. Stage 1 shallow-wedge compression at 0.5 m/s crawl.
    let s_w1 = build_wedge_stage(false);
    let (mut pw1, mut vw1, mut ww1, mut fw1, mut tw1) = (
        c_belt.cog_vf,
        -0.5 * Vec3::Y,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut bw1 = BTreeSet::new();
    let rep_w1 = step_chassis_collision(
        &s_w1,
        &c_belt.chassis,
        c_belt.cog_vf,
        c_belt.mass,
        c_belt.inertia_diag,
        FIXED_DT,
        &mut pw1,
        Quat::IDENTITY,
        &mut vw1,
        &mut ww1,
        &mut fw1,
        &mut tw1,
        &mut VehicleDamageState::default(),
        &mut bw1,
        &mut Vec::new(),
        &mut 1,
    );
    let vp_w1 = (-0.5 * Vec3::Y - vw1) * (c_belt.mass / 1_000.0);
    let expected_vy = -0.5 / (1.0 + 1_000.0 / c_belt.mass);
    assert_eq!(rep_w1.active_contacts, 2);
    assert!(
        (vw1.y - expected_vy).abs() < 1e-4 && (vw1 - vp_w1).length() < 1e-4,
        "shallow wedge compression must converge to exact v_y={expected_vy:.6}: got v={vw1:?}, vp={vp_w1:?}"
    );

    // 3b. Stage 2 cross-prop rebound projection into shallow wedge (+3.5 m/s into 100t rear prop).
    let s_w2 = build_wedge_stage(true);
    let (mut pw2, mut vw2, mut ww2, mut fw2, mut tw2) = (
        c_belt.cog_vf,
        3.5 * Vec3::Y,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut bw2 = BTreeSet::new();
    let rep_w2 = step_chassis_collision(
        &s_w2,
        &c_belt.chassis,
        c_belt.cog_vf,
        c_belt.mass,
        c_belt.inertia_diag,
        FIXED_DT,
        &mut pw2,
        Quat::IDENTITY,
        &mut vw2,
        &mut ww2,
        &mut fw2,
        &mut tw2,
        &mut VehicleDamageState::default(),
        &mut bw2,
        &mut Vec::new(),
        &mut 1,
    );
    assert_eq!(rep_w2.active_contacts, 3);
    // Exact rear 100t impulse is `1.08 * 3.5 / (1/1280 + 1/100000) = 4777.251 N·s`.
    let j_rear_exact = 1.08 * 3.5 / (c_belt.mass.recip() + 100_000.0_f32.recip());
    let dp_car = (vw2 - 3.5 * Vec3::Y) * c_belt.mass;
    let vp_wedge = (-dp_car - Vec3::Y * j_rear_exact) / 1_000.0;
    let rel_vy = vw2.y - vp_wedge.y;
    assert!(
        (rep_w2.peak_impulse_ns - j_rear_exact).abs() < 0.05 && rel_vy.abs() < 1e-3,
        "cross-prop shallow wedge projection must reach zero relative approach: peak={:.3} (expected {j_rear_exact:.3}), rel_vy={rel_vy:.6}",
        rep_w2.peak_impulse_ns
    );
}

#[test]
fn r7_singular_active_hessian_cycle_and_micro_radian_wedge_mode_preserved() {
    // 1. Binary-aligned 3-face radial cycle on one 1,000 kg prop (`||Kd||_inf = 4.4e-16`):
    //    initial dual active set has rank 1 < 2; LM semismooth Newton must converge cleanly
    //    to the canonical 2,000.00 N·s impulse instead of falling back to 2,326.12 N·s.
    let mut c_bin = base_cfg();
    c_bin.cog_vf = Vec3::ZERO;
    c_bin.chassis.beltline_z = 0.0;
    c_bin.chassis.half_width = 0.75;
    c_bin.chassis.front_y = -0.75 - 0.12;
    let bp_bin = build_chassis_probes(&c_bin.chassis, c_bin.cog_vf);
    let kind_1t = CollisionObjectKind::BreakableProp {
        prop_id: 1,
        mass_kg: 1_000.0,
        very_soft: false,
    };
    let mut s_cyc = stage_from_root(empty_chunk());
    for ix in [3usize, 5] {
        let face = bp_bin[ix].point_vf * 0.5;
        let n = -face.normalize();
        let half = Vec3::new(1.0 / 64.0, 1.0 / 32.0, 1.0 / 64.0);
        s_cyc.add_synthetic_oriented_box(face - n * half.x, half, n.y.atan2(n.x), 31, kind_1t);
    }
    s_cyc.add_synthetic_oriented_box(
        Vec3::Y * 0.4,
        Vec3::new(1.0 / 32.0, 1.0 / 64.0, 1.0 / 64.0),
        0.0,
        31,
        kind_1t,
    );
    let (mut pos, mut v, mut w, mut f, mut t) = (
        Vec3::ZERO,
        Vec3::new(-0.392_307_82, 2.615_385_3, 0.0),
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let mut broken = BTreeSet::new();
    let rep = step_chassis_collision(
        &s_cyc,
        &c_bin.chassis,
        c_bin.cog_vf,
        c_bin.mass,
        c_bin.inertia_diag,
        FIXED_DT,
        &mut pos,
        Quat::IDENTITY,
        &mut v,
        &mut w,
        &mut f,
        &mut t,
        &mut VehicleDamageState::default(),
        &mut broken,
        &mut Vec::new(),
        &mut 1,
    );
    assert_eq!(rep.active_contacts, 3);
    assert!(
        broken.is_empty() && (rep.total_impulse_ns - 2_000.0).abs() < 0.05,
        "3-face radial cycle must strip cancelling cycle to 2000.00 N·s without knockdown: total={:.3}, broken={broken:?}",
        rep.total_impulse_ns
    );

    // 2. Micro-radian shallow wedges (`±3e-6`, `±2e-6`, `±1e-6 rad`, where `kappa(K) ~ 1.4e11..1.3e12`
    //    yet `kappa(B) ~ 3.8e5..1.1e6`): unsquared SVD must preserve the real closing mode so
    //    car velocity converges to `v_y ≈ -33.684 m/s` instead of dropping to `J = 0, v_y = -60 m/s`.
    let mut c_w = base_cfg();
    c_w.chassis.beltline_z = c_w.cog_vf.z;
    let bp_w = build_chassis_probes(&c_w.chassis, c_w.cog_vf);
    let expected_vy = -60.0 / (1.0 + 1_000.0 / c_w.mass);
    for angle in [3e-6_f32, 2e-6, 1e-6] {
        let mut s_w = stage_from_root(empty_chunk());
        for i in [3usize, 5] {
            let side = if i == 3 { 1.0f32 } else { -1.0 };
            let yaw = -side * angle;
            let normal = Quat::from_rotation_z(yaw) * (-side * Vec3::X);
            let half = Vec3::new(0.012, 0.032, 0.015);
            let face = (bp_w[i].point_vf - c_w.cog_vf) * 0.50;
            s_w.add_synthetic_oriented_box(face - half.x * normal, half, yaw, 31, kind_1t);
        }
        let (mut pw, mut vw, mut ww, mut fw, mut tw) = (
            Vec3::ZERO,
            -60.0 * Vec3::Y,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let mut bw = BTreeSet::new();
        let rep_w = step_chassis_collision(
            &s_w,
            &c_w.chassis,
            c_w.cog_vf,
            c_w.mass,
            c_w.inertia_diag,
            FIXED_DT,
            &mut pw,
            Quat::IDENTITY,
            &mut vw,
            &mut ww,
            &mut fw,
            &mut tw,
            &mut VehicleDamageState::default(),
            &mut bw,
            &mut Vec::new(),
            &mut 1,
        );
        assert_eq!(rep_w.active_contacts, 2);
        assert!(
            (vw.y - expected_vy).abs() < 0.05 && bw.contains(&1),
            "angle={angle:e}: unsquared SVD must preserve micro-radian wedge mode (expected v_y={expected_vy:.4}, got {:.4}, broken={bw:?})",
            vw.y
        );
    }

    // 3. Rotated three-coplanar-wrench cycle (`yaw = 0.23`, `wz in {-0.08, 0, +0.08}`):
    //    `f32` raycast quantization (`sigma_3 / sigma_1 ~ 6e-7`) must not trigger a giant
    //    angular-noise impulse (`8e8 N·s`) or false knockdown at a 0.5 m/s crawl.
    let mut c_rot = base_cfg();
    c_rot.cog_vf.y += 0.05;
    c_rot.chassis.beltline_z = c_rot.cog_vf.z;
    let yaw = 0.23f32;
    let q_rot = Quat::from_rotation_z(yaw);
    let cog_rot = c_rot.cog_vf + Vec3::new(0.15, 0.17, 0.25);
    let bp_rot = build_chassis_probes(&c_rot.chassis, c_rot.cog_vf);
    let mut s_rot = stage_from_root(empty_chunk());
    for i in [3usize, 5] {
        let side = if i == 3 { 1.0f32 } else { -1.0 };
        let local_yaw = -side * std::f32::consts::FRAC_PI_6;
        let normal = Quat::from_rotation_z(local_yaw) * (-side * Vec3::X);
        let half = Vec3::new(0.012, 0.032, 0.015);
        let face = (bp_rot[i].point_vf - c_rot.cog_vf) * 0.50;
        let center_local = face - half.x * normal;
        s_rot.add_synthetic_oriented_box(
            cog_rot + q_rot * center_local,
            half,
            yaw + local_yaw,
            31,
            kind_1t,
        );
    }
    s_rot.add_synthetic_oriented_box(
        cog_rot + q_rot * (0.45 * Vec3::Y),
        Vec3::new(0.035, 0.025, 0.016),
        yaw,
        31,
        kind_1t,
    );
    for (v_local, j_limit) in [(-0.5 * Vec3::Y, 700.0f32), (0.25 * Vec3::Y, 250.0f32)] {
        for wz in [-0.08f32, 0.0, 0.08] {
            let (mut pr, mut vr, mut wr, mut fr, mut tr) = (
                cog_rot,
                q_rot * v_local,
                Vec3::new(0.0, 0.0, wz),
                Vec3::ZERO,
                Vec3::ZERO,
            );
            let mut br = BTreeSet::new();
            let rep_r = step_chassis_collision(
                &s_rot,
                &c_rot.chassis,
                c_rot.cog_vf,
                c_rot.mass,
                c_rot.inertia_diag,
                FIXED_DT,
                &mut pr,
                q_rot,
                &mut vr,
                &mut wr,
                &mut fr,
                &mut tr,
                &mut VehicleDamageState::default(),
                &mut br,
                &mut Vec::new(),
                &mut 1,
            );
            assert_eq!(rep_r.active_contacts, 3);
            assert!(
                br.is_empty() && rep_r.total_impulse_ns < j_limit,
                "rotated 3-coplanar cycle v={v_local:?} wz={wz}: f32 quantization must not cause giant impulse/knockdown: total={:.2}, broken={br:?}",
                rep_r.total_impulse_ns
            );
        }
    }
}

#[test]
fn r8_tangent_pure_yaw_radial_cycle_and_side_speed_micro_wedge() {
    let kind_1t = CollisionObjectKind::BreakableProp {
        prop_id: 1,
        mass_kg: 1_000.0,
        very_soft: false,
    };

    // 1. Rotated 3-face radial cycle under pure yaw (`v = 0, wz = ±0.08`) across 8 yaws:
    //    Oettli-Prager geometric uncertainty filter must reject `f32` `r x n` noise instead of
    //    manufacturing billion-N·s impulses or false knockdowns.
    let mut c_rad = base_cfg();
    c_rad.cog_vf = Vec3::ZERO;
    c_rad.chassis.beltline_z = 0.0;
    c_rad.chassis.half_width = 0.75;
    c_rad.chassis.front_y = -0.75 - 0.12;
    let bp_rad = build_chassis_probes(&c_rad.chassis, c_rad.cog_vf);
    for cog_rad in [Vec3::new(0.15, 0.17, 0.25), Vec3::new(1_000.0, -2_500.0, 40.0)] {
        for yaw in [0.0f32, 0.07, 0.13, 0.23, 0.31, 0.46, -0.17, 1.07] {
            let q = Quat::from_rotation_z(yaw);
            let mut s = stage_from_root(empty_chunk());
            for ix in [3usize, 5] {
                let face = bp_rad[ix].point_vf * 0.5;
                let n = -face.normalize();
                let half = Vec3::new(1.0 / 64.0, 1.0 / 32.0, 1.0 / 64.0);
                s.add_synthetic_oriented_box(
                    cog_rad + q * (face - half.x * n),
                    half,
                    yaw + n.y.atan2(n.x),
                    31,
                    kind_1t,
                );
            }
            s.add_synthetic_oriented_box(
                cog_rad + q * (Vec3::Y * 0.4),
                Vec3::new(1.0 / 32.0, 1.0 / 64.0, 1.0 / 64.0),
                yaw,
                31,
                kind_1t,
            );
            for wz in [-0.08f32, 0.08] {
                let (mut p, mut v, mut w, mut f, mut t) = (
                    cog_rad,
                    Vec3::ZERO,
                    Vec3::new(0.0, 0.0, wz),
                    Vec3::ZERO,
                    Vec3::ZERO,
                );
                let mut broken = BTreeSet::new();
                let rep = step_chassis_collision(
                    &s,
                    &c_rad.chassis,
                    c_rad.cog_vf,
                    c_rad.mass,
                    c_rad.inertia_diag,
                    FIXED_DT,
                    &mut p,
                    q,
                    &mut v,
                    &mut w,
                    &mut f,
                    &mut t,
                    &mut VehicleDamageState::default(),
                    &mut broken,
                    &mut Vec::new(),
                    &mut 1,
                );
                assert_eq!(rep.active_contacts, 3);
                assert!(
                    broken.is_empty() && rep.total_impulse_ns < 1.0 && (w.z - wz).abs() < 1e-4,
                    "pure tangent cog={cog_rad:?} yaw={yaw} wz={wz} manufactured impulse/knockdown: J={:.4}, w_z={:.6}, broken={broken:?}",
                    rep.total_impulse_ns,
                    w.z
                );
            }
        }
    }

    // 2. Micro-radian wedges (`1.2e-5, 9e-6, 1e-6 rad`) with lateral speed (`v_x = 0.04, v_y = -0.02`):
    //    lateral approach must never mask the real closing wedge mode.
    let mut c_w = base_cfg();
    c_w.chassis.beltline_z = c_w.cog_vf.z;
    let bp_w = build_chassis_probes(&c_w.chassis, c_w.cog_vf);
    let expected_vy = -0.02 / (1.0 + 1_000.0 / c_w.mass);
    for angle in [1.2e-5_f32, 9e-6, 1e-6] {
        let mut s = stage_from_root(empty_chunk());
        for i in [3usize, 5] {
            let side = if i == 3 { 1.0f32 } else { -1.0 };
            let yaw = -side * angle;
            let normal = Quat::from_rotation_z(yaw) * (-side * Vec3::X);
            let half = Vec3::new(0.012, 0.032, 0.015);
            let face = (bp_w[i].point_vf - c_w.cog_vf) * 0.50;
            s.add_synthetic_oriented_box(face - half.x * normal, half, yaw, 31, kind_1t);
        }
        for vx in [0.0f32, 0.04] {
            let (mut p, mut v, mut w, mut f, mut t) = (
                Vec3::ZERO,
                Vec3::new(vx, -0.02, 0.0),
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
            );
            let mut broken = BTreeSet::new();
            let rep = step_chassis_collision(
                &s,
                &c_w.chassis,
                c_w.cog_vf,
                c_w.mass,
                c_w.inertia_diag,
                FIXED_DT,
                &mut p,
                Quat::IDENTITY,
                &mut v,
                &mut w,
                &mut f,
                &mut t,
                &mut VehicleDamageState::default(),
                &mut broken,
                &mut Vec::new(),
                &mut 1,
            );
            assert_eq!(rep.active_contacts, 2);
            assert!(
                (v.y - expected_vy).abs() < 1e-4 && broken.contains(&1),
                "angle={angle:e} vx={vx}: lateral motion masked wedge mode: v_y={:.6} (expected {expected_vy:.6}), broken={broken:?}",
                v.y
            );
        }
    }
}

#[test]
fn r9_all_separating_passivity_rotated_45deg_wedge_trk_far_origin_and_two_wedges() {
    // Helper: write a minimal classic `.col` + `.trk` single-mesh prop fixture under `target/`.
    let build_trk_stage = |label: &str, faces: &[(Vec3, Vec3, Vec3)], cog: Vec3, rot: Quat| {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/section2c_r9_fixtures");
        std::fs::create_dir_all(&dir).unwrap();
        let base = dir.join(label);
        let mut col = b"OC7R".to_vec();
        for n in [16u32, 0, 0] {
            col.extend(n.to_le_bytes());
        }
        col.extend([1u8, 3, 0, 0]);
        for n in [0u32, 0, 0, 0] {
            col.extend(n.to_le_bytes());
        }
        std::fs::write(base.with_extension("col"), col).unwrap();

        let mut payload = Vec::new();
        payload.extend(1u32.to_le_bytes());
        payload.extend(b"R9_PROP.KSH\0");
        payload.extend(8u32.to_le_bytes()); // 1,000 kg class
        payload.extend([31u8, 0]);
        payload.extend(0u32.to_le_bytes());
        payload.extend(((4 * faces.len()) as u32).to_le_bytes());
        for &(p, t1, t2) in faces {
            for v in [p - t1 - t2, p + t1 - t2, p - t1 + t2, p + t1 + t2] {
                for c in v.to_array() {
                    payload.extend(c.to_le_bytes());
                }
            }
        }
        payload.extend(((2 * faces.len()) as u32).to_le_bytes());
        for i in 0..faces.len() as u32 {
            for tri in [[0u32, 1, 2], [1, 3, 2]] {
                payload.push(31);
                for k in tri {
                    payload.extend((k + 4 * i).to_le_bytes());
                }
            }
        }
        for n in [1u32, 42] {
            payload.extend(n.to_le_bytes());
        }
        for c in cog.to_array() {
            payload.extend(c.to_le_bytes());
        }
        for c in [1.0f32, 1.0, 1.0] {
            payload.extend(c.to_le_bytes());
        }
        for c in rot.to_array() {
            payload.extend(c.to_le_bytes());
        }
        let mut trk = Vec::new();
        for n in [8u32, 3, 0x16, payload.len() as u32] {
            trk.extend(n.to_le_bytes());
        }
        trk.extend(payload);
        std::fs::write(base.with_extension("trk"), trk).unwrap();
        let stage = StageCollision::load_stage(&base, "dry", "new", SurfaceDatabase::default())
            .unwrap();
        let _ = std::fs::remove_file(base.with_extension("col"));
        let _ = std::fs::remove_file(base.with_extension("trk"));
        stage
    };

    let mut c_rad = base_cfg();
    c_rad.cog_vf = Vec3::ZERO;
    c_rad.chassis.beltline_z = 0.0;
    c_rad.chassis.half_width = 0.75;
    c_rad.chassis.front_y = -0.75 - 0.12;
    c_rad.chassis.rear_y = 0.75 + 0.10;

    // 1. All four raw contacts strictly separating on a `.trk` prop at `z = 40` with pitch `1.2e-5`:
    //    must apply zero impulse, never increase KE, and never knock down the prop.
    {
        let t = 2.0_f32.powi(-20);
        let h = 1.0 / 16.0;
        let mut faces = Vec::new();
        for longitudinal in [-1.0f32, 1.0] {
            for side in [1.0f32, -1.0] {
                faces.push((
                    Vec3::new(side * 0.375, longitudinal * 0.375, 0.0),
                    Vec3::new(-longitudinal * side * t, 1.0, 0.0) * h,
                    Vec3::Z * h,
                ));
            }
        }
        let cog = Vec3::new(0.0, 0.0, 40.0);
        let q = Quat::from_rotation_y(1.2e-5);
        let s = build_trk_stage("r9_all_sep", &faces, cog, Quat::IDENTITY);
        let v0 = Vec3::new(0.0, -0.02, 0.0);
        let w0 = Vec3::new(0.0, 0.08, 0.0);
        let (mut p, mut v, mut w, mut f, mut trq) = (cog, v0, w0, Vec3::ZERO, Vec3::ZERO);
        let mut broken = BTreeSet::new();
        let rep = step_chassis_collision(
            &s,
            &c_rad.chassis,
            c_rad.cog_vf,
            c_rad.mass,
            c_rad.inertia_diag,
            FIXED_DT,
            &mut p,
            q,
            &mut v,
            &mut w,
            &mut f,
            &mut trq,
            &mut VehicleDamageState::default(),
            &mut broken,
            &mut Vec::new(),
            &mut 1,
        );
        assert_eq!(rep.active_contacts, 4);
        assert!(
            rep.total_impulse_ns < 1e-6 && broken.is_empty(),
            "all-separating contacts applied impulse: J={}, broken={broken:?}",
            rep.total_impulse_ns
        );
    }

    // 2. Classic `.trk` radial 3-face prop translated to `(1000, -2500, 40)` under pure yaw `0.08`:
    //    `f64` local-edge `PropColTri` preserves exact normal without 3.7° world-translation tilt.
    {
        let faces = [
            (Vec3::new(0.375, -0.375, 0.0), Vec3::new(1.0, 1.0, 0.0) * (7.0 / 16384.0), Vec3::Z / 64.0),
            (Vec3::new(-0.375, -0.375, 0.0), Vec3::new(1.0, -1.0, 0.0) / 128.0, Vec3::Z / 64.0),
            (Vec3::Y * 0.375, Vec3::X / 64.0, Vec3::Z / 64.0),
        ];
        for (idx, cog) in [Vec3::ZERO, Vec3::new(1000.0, -2500.0, 40.0)].into_iter().enumerate() {
            let s = build_trk_stage(&format!("r9_far_rad_{idx}"), &faces, cog, Quat::IDENTITY);
            let (mut p, mut v, mut w, mut f, mut trq) =
                (cog, Vec3::ZERO, Vec3::Z * 0.08, Vec3::ZERO, Vec3::ZERO);
            let mut broken = BTreeSet::new();
            let rep = step_chassis_collision(
                &s,
                &c_rad.chassis,
                c_rad.cog_vf,
                c_rad.mass,
                c_rad.inertia_diag,
                FIXED_DT,
                &mut p,
                Quat::IDENTITY,
                &mut v,
                &mut w,
                &mut f,
                &mut trq,
                &mut VehicleDamageState::default(),
                &mut broken,
                &mut Vec::new(),
                &mut 1,
            );
            assert_eq!(rep.active_contacts, 3);
            assert!(
                broken.is_empty() && (w.z - 0.08).abs() < 1e-4,
                "translated .trk radial prop cog={cog:?} falsely broke: J={}, wz={}, broken={broken:?}",
                rep.total_impulse_ns,
                w.z
            );
        }
    }

    // 3. Two `.trk` wedges sharing the dominant X axis (`t = 2^-20`, `v = (0, -0.04, -0.001)`):
    //    double-double residual prevents front-wedge X cancellation from hiding rear Z closure.
    {
        let t = 2.0_f32.powi(-20);
        let h = 1.0 / 16.0;
        let faces = [
            (Vec3::new(0.375, -0.375, 0.0), Vec3::new(t, 1.0, 0.0) * h, Vec3::Z * h),
            (Vec3::new(-0.375, -0.375, 0.0), Vec3::new(-t, 1.0, 0.0) * h, Vec3::Z * h),
            (Vec3::new(0.375, 0.375, 0.0), Vec3::Y * h, Vec3::new(t, 0.0, 1.0) * h),
            (Vec3::new(-0.375, 0.375, 0.0), Vec3::Y * h, Vec3::new(-t, 0.0, 1.0) * h),
        ];
        let s = build_trk_stage("r9_two_wedges", &faces, Vec3::ZERO, Quat::IDENTITY);
        let (mut p, mut v, mut w, mut f, mut trq) = (
            Vec3::ZERO,
            Vec3::new(0.0, -0.04, -0.001),
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let mut broken = BTreeSet::new();
        let rep = step_chassis_collision(
            &s,
            &c_rad.chassis,
            c_rad.cog_vf,
            c_rad.mass,
            c_rad.inertia_diag,
            FIXED_DT,
            &mut p,
            Quat::IDENTITY,
            &mut v,
            &mut w,
            &mut f,
            &mut trq,
            &mut VehicleDamageState::default(),
            &mut broken,
            &mut Vec::new(),
            &mut 1,
        );
        assert_eq!(rep.active_contacts, 4);
        assert!(
            v.z > -0.00065 && w.x > 4e-5,
            "shared-axis front wedge masked rear Z wedge: v={v:?}, w={w:?}"
        );
    }

    // 4. `1e-6 rad` micro-wedge rotated by ±45° with `vx = 0.0, 0.04`: `O(3)`-invariant block
    //    certification keeps closing mode active at every yaw.
    {
        let mut c_w = base_cfg();
        c_w.chassis.beltline_z = c_w.cog_vf.z;
        let bp_w = build_chassis_probes(&c_w.chassis, c_w.cog_vf);
        let expected_vy = -0.02 / (1.0 + 1_000.0 / c_w.mass);
        let kind_1t = CollisionObjectKind::BreakableProp {
            prop_id: 1,
            mass_kg: 1_000.0,
            very_soft: false,
        };
        for yaw in [0.0f32, 0.25, 0.45, std::f32::consts::FRAC_PI_4, -std::f32::consts::FRAC_PI_4] {
            let q = Quat::from_rotation_z(yaw);
            let mut s = stage_from_root(empty_chunk());
            for i in [3usize, 5] {
                let side = if i == 3 { 1.0f32 } else { -1.0 };
                let part_yaw = -side * 1e-6;
                let n_local = Quat::from_rotation_z(part_yaw) * (-side * Vec3::X);
                let half = Vec3::new(0.012, 0.032, 0.015);
                let face = (bp_w[i].point_vf - c_w.cog_vf) * 0.50;
                s.add_synthetic_oriented_box(
                    q * (face - half.x * n_local),
                    half,
                    yaw + part_yaw,
                    31,
                    kind_1t,
                );
            }
            for vx in [0.0f32, 0.04] {
                let (mut p, mut v, mut w, mut f, mut trq) = (
                    Vec3::ZERO,
                    q * Vec3::new(vx, -0.02, 0.0),
                    Vec3::ZERO,
                    Vec3::ZERO,
                    Vec3::ZERO,
                );
                let mut broken = BTreeSet::new();
                let rep = step_chassis_collision(
                    &s,
                    &c_w.chassis,
                    c_w.cog_vf,
                    c_w.mass,
                    c_w.inertia_diag,
                    FIXED_DT,
                    &mut p,
                    q,
                    &mut v,
                    &mut w,
                    &mut f,
                    &mut trq,
                    &mut VehicleDamageState::default(),
                    &mut broken,
                    &mut Vec::new(),
                    &mut 1,
                );
                let local_vy = (q.conjugate() * v).y;
                assert_eq!(rep.active_contacts, 2);
                assert!(
                    (local_vy - expected_vy).abs() < 5e-4 && broken.contains(&1),
                    "rotated 1e-6 wedge yaw={yaw} vx={vx}: local_vy={local_vy:.6} (expected {expected_vy:.6}), broken={broken:?}"
                );
            }
        }
    }
}

// ============================================================================
// Property-Based Metamorphic & Invariant Suites (`proptest!`)
// ============================================================================

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn prop_mirrored_wall_strike_and_panel_handoff_symmetry(
        speed in 6.0f32..28.0,
        vx_in in -10.0f32..10.0,
        yaw in -0.5f32..0.5,
    ) {
        let c = base_cfg();
        let mut s = stage_from_root(empty_chunk());
        let y = c.chassis.front_y + 0.18;
        s.add_synthetic_prop_box(
            Vec3::new(-12.0, y - 0.3, -4.0),
            Vec3::new(12.0, y, 4.0),
            31,
            CollisionObjectKind::RigidProp,
        );
        let (rl, vl, wl, _, _, _) = body_step(&s, c.cog_vf, Quat::from_rotation_z(yaw), Vec3::new(vx_in, -speed, 0.0));
        let (rr, vr, wr, _, _, _) = body_step(&s, c.cog_vf, Quat::from_rotation_z(-yaw), Vec3::new(-vx_in, -speed, 0.0));
        prop_assert!((vl.x + vr.x).abs() < 1e-3);
        prop_assert!((vl.y - vr.y).abs() < 1e-3);
        prop_assert!((wl.z + wr.z).abs() < 1e-3);
        prop_assert!((rl.wheel_corner_impulses_ns[0] - rr.wheel_corner_impulses_ns[1]).abs() < 1e-1);
        prop_assert!((rl.wheel_corner_impulses_ns[1] - rr.wheel_corner_impulses_ns[0]).abs() < 1e-1);

        // Mirrored door detachment handoff preserves polar vs axial sign rules.
        let mirror_p = |v: Vec3| Vec3::new(-v.x, v.y, v.z);
        let mirror_a = |v: Vec3| Vec3::new(v.x, -v.y, -v.z);
        let dl = DynamicPropBody::new_detached_panel(
            1, DoorLeft, Vec3::ZERO, Vec3::Z, Quat::from_rotation_z(yaw),
            Vec3::new(vx_in, -speed, 0.0), Vec3::new(0.4, 0.3, 0.2), &c.chassis,
        );
        let dr = DynamicPropBody::new_detached_panel(
            2, DoorRight, Vec3::ZERO, Vec3::Z, Quat::from_rotation_z(-yaw),
            mirror_p(Vec3::new(vx_in, -speed, 0.0)), mirror_a(Vec3::new(0.4, 0.3, 0.2)), &c.chassis,
        );
        prop_assert!((dr.pos_phys - mirror_p(dl.pos_phys)).length() < 1e-4);
        prop_assert!((dr.vel_phys - mirror_p(dl.vel_phys)).length() < 1e-4);
        prop_assert!((dr.ang_vel_phys - mirror_a(dl.ang_vel_phys)).length() < 1e-4);
    }

    #[test]
    fn prop_resting_contact_and_reset_determinism_stay_bounded_and_bitwise_identical(
        throttle in 0.0f32..1.0,
        steer in -1.0f32..1.0,
        brake in 0.0f32..0.8,
    ) {
        let flat = flat_test_stage(0);
        let cfg = base_cfg();
        let inp = CarInputs {
            throttle,
            steer,
            brake,
            auto_shift: true,
            ..CarInputs::default()
        };
        let mut sim = new_sim(cfg, &flat);
        for _ in 0..45 {
            sim.step_fixed_once(&flat, inp);
        }
        let fp1 = sim.state.fingerprint();
        prop_assert!(sim.state.cog_pos_phys.is_finite());
        prop_assert!(sim.state.linear_vel_phys.length() < 120.0);

        sim.reset(&flat);
        for _ in 0..45 {
            sim.step_fixed_once(&flat, inp);
        }
        let fp2 = sim.state.fingerprint();
        prop_assert_eq!(fp1, fp2);
    }

    #[test]
    fn prop_same_prop_opposing_and_overlapping_breakables_never_diverge(
        speed in 0.1f32..3.2,
        prop_mass in 50.0f32..50_000.0,
        wx in -1.0f32..1.0,
        wz in -1.0f32..1.0,
    ) {
        let mut c = base_cfg();
        c.chassis.beltline_z = c.cog_vf.z;
        let kind = CollisionObjectKind::BreakableProp {
            prop_id: 1,
            mass_kg: prop_mass,
            very_soft: false,
        };
        let mut s = stage_from_root(empty_chunk());
        let half = Vec3::new(1.1, 0.425, 1.5);
        s.add_synthetic_prop_box(c.cog_vf - half, c.cog_vf + half, 31, kind);

        let v0 = Vec3::new(0.0, -speed, 0.0);
        let w0 = Vec3::new(wx, 0.0, wz);
        let (mut pos, mut v, mut w, mut f, mut t) = (c.cog_vf, v0, w0, Vec3::ZERO, Vec3::ZERO);
        let mut dmg = VehicleDamageState::default();
        let mut broken = BTreeSet::new();
        let rep = step_chassis_collision(
            &s,
            &c.chassis,
            c.cog_vf,
            c.mass,
            c.inertia_diag,
            FIXED_DT,
            &mut pos,
            Quat::IDENTITY,
            &mut v,
            &mut w,
            &mut f,
            &mut t,
            &mut dmg,
            &mut broken,
            &mut Vec::new(),
            &mut 1,
        );
        prop_assert!(v.is_finite() && w.is_finite() && rep.total_impulse_ns.is_finite());
        // Post-impact car kinetic energy cannot exceed initial kinetic energy (bounded dissipation).
        let ke = |vel: Vec3, ang: Vec3| {
            0.5 * c.mass * vel.length_squared()
                + 0.5 * (c.inertia_diag.x * ang.x * ang.x
                    + c.inertia_diag.y * ang.y * ang.y
                    + c.inertia_diag.z * ang.z * ang.z)
        };
        prop_assert!(
            ke(v, w) <= ke(v0, w0) + 1.0,
            "overlapping breakable box increased car KE: before={:.2}, after={:.2}",
            ke(v0, w0),
            ke(v, w)
        );
        // Scalar impulse sum must stay within a tight physical bound derived from linear momentum
        // plus angular momentum divided by minimum contact lever arm (~0.22 m on `half = 0.425 m`,
        // with `ANGULAR_IMPULSE_SCALE = 0.6`).
        let p_bound =
            c.mass * speed * 1.5 + (c.inertia_diag.max_element() * w0.length()) / 0.10 + 100.0;
        prop_assert!(
            rep.total_impulse_ns <= p_bound,
            "overlapping breakable impulse blew up: total={:.2} > bound={:.2}",
            rep.total_impulse_ns,
            p_bound
        );

        // Pure translation into an overlapping 1,000 kg box below knockdown speed (<= 3.0 m/s)
        // must remain tightly proportional to the inelastic momentum transfer and never knock down.
        let speed_crawl = speed.min(3.0);
        let j_inel_1t = speed_crawl / (c.mass.recip() + 1_000.0_f32.recip());
        let mut s_crawl = stage_from_root(empty_chunk());
        s_crawl.add_synthetic_prop_box(
            c.cog_vf - half,
            c.cog_vf + half,
            31,
            CollisionObjectKind::BreakableProp {
                prop_id: 1,
                mass_kg: 1_000.0,
                very_soft: false,
            },
        );
        let (mut pc, mut vc, mut wc, mut fc, mut tc) = (
            c.cog_vf,
            Vec3::new(0.0, -speed_crawl, 0.0),
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let mut dmg_c = VehicleDamageState::default();
        let mut broken_c = BTreeSet::new();
        let rep_c = step_chassis_collision(
            &s_crawl,
            &c.chassis,
            c.cog_vf,
            c.mass,
            c.inertia_diag,
            FIXED_DT,
            &mut pc,
            Quat::IDENTITY,
            &mut vc,
            &mut wc,
            &mut fc,
            &mut tc,
            &mut dmg_c,
            &mut broken_c,
            &mut Vec::new(),
            &mut 1,
        );
        prop_assert!(
            rep_c.total_impulse_ns <= j_inel_1t * 1.2 + 1.0 && broken_c.is_empty(),
            "crawl overlapping 1t box at {speed_crawl:.2} m/s manufactured knockdown/impulse: total={:.2}, j_inel={:.2}, broken={broken_c:?}",
            rep_c.total_impulse_ns,
            j_inel_1t
        );
    }
}

#[test]
fn r10_coincident_prop_tie_priority_and_far_origin_wall_vs_nearer_prop() {
    const PROP: CollisionObjectKind = CollisionObjectKind::BreakableProp {
        prop_id: 1,
        mass_kg: 120.0,
        very_soft: false,
    };
    let make_tri_stage = |verts: [[f32; 3]; 3], min: [f32; 3], max: [f32; 3]| {
        let root = ColChunk {
            file_offset: 0,
            version: 4,
            kind: 3,
            tree_path: 0,
            vertices: verts.to_vec(),
            bvh_nodes: vec![BvhNode {
                aabb: Aabb { min, max },
                flags_raw: 1,
                kind: BvhNodeKind::Leaf {
                    first_tri: 0,
                    tri_count: 1,
                },
            }],
            triangles: vec![ColTriangle {
                indices: [0, 1, 2],
                flags_raw: 0,
                material_maps: [0; 2],
                packed_uvs: [0; 6],
            }],
            has_brake_wall: false,
            brake_wall: None,
            water_volumes: vec![],
            wet_water_volumes: vec![],
        };
        StageCollision::from_parts(
            ColFile {
                root,
                subchunks: vec![],
            },
            None,
            SurfaceDatabase::default(),
        )
    };

    // 1. Coincident prop top face and terrain plane must keep prop tie priority both at origin
    //    and 1,000 m away (`t = 0.7` evaluated in matched `f64` precision).
    for z0 in [0.0f32, 1_000.0] {
        let mut s = make_tri_stage(
            [[-1.0, -1.0, z0], [1.0, -1.0, z0], [0.0, 1.0, z0]],
            [-1.0, -1.0, z0],
            [1.0, 1.0, z0],
        );
        s.add_synthetic_prop_box(
            Vec3::new(-1.0, -1.0, z0 - 1.0),
            Vec3::new(1.0, 1.0, z0),
            31,
            PROP,
        );
        let hit = s
            .raycast_chassis_segment(
                Vec3::new(0.0, 0.0, z0 + 7.0),
                Vec3::new(0.0, 0.0, z0 - 3.0),
                &BTreeSet::new(),
            )
            .expect("coincident hit");
        assert_eq!(hit.object_kind, PROP, "z0={z0}: prop must win coincident tie");
    }

    // 2. Translating a terrain wall (`y - 0.75`) and a nearer breakable prop (`y - 0.74995`) to
    //    `y = -2500 m` must keep the nearer breakable prop winning the chassis ray and knockdown.
    let step_at = |y: f32| {
        let p = y - 0.75;
        let mut s = make_tri_stage(
            [[-0.125, p, -0.125], [0.125, p, -0.125], [0.0, p, 0.125]],
            [-0.125, p, -0.125],
            [0.125, p, 0.125],
        );
        s.add_synthetic_oriented_box(
            Vec3::new(0.0, y - 0.78125, 0.0),
            Vec3::new(0.0625, 0.0313, 0.0625),
            0.0,
            31,
            PROP,
        );
        let mut cfg = base_cfg();
        cfg.cog_vf = Vec3::ZERO;
        cfg.chassis.front_y = -0.91;
        cfg.chassis.bottom_z = -0.5;
        cfg.chassis.beltline_z = 0.0;
        cfg.chassis.roof_z = 0.6;
        cfg.chassis.half_width = 0.75;
        let mut pos = y * Vec3::Y;
        let (mut v, mut w, mut f, mut t) =
            (-5.0 * Vec3::Y, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
        let mut knocked = BTreeSet::new();
        let rep = step_chassis_collision(
            &s,
            &cfg.chassis,
            cfg.cog_vf,
            cfg.mass,
            cfg.inertia_diag,
            FIXED_DT,
            &mut pos,
            Quat::IDENTITY,
            &mut v,
            &mut w,
            &mut f,
            &mut t,
            &mut VehicleDamageState::default(),
            &mut knocked,
            &mut Vec::new(),
            &mut 1,
        );
        (rep, v, knocked)
    };
    let (rep_near, v_near, broken_near) = step_at(0.0);
    let (rep_far, v_far, broken_far) = step_at(-2_500.0);
    assert_eq!((rep_near.active_contacts, rep_far.active_contacts), (1, 1));
    assert_eq!(broken_near, BTreeSet::from([1]));
    assert_eq!(broken_far, broken_near, "far-origin terrain f32 drift inverted nearer prop hit");
    assert!((v_near - v_far).length() < 1e-4, "v_near={v_near:?}, v_far={v_far:?}");
}

#[test]
fn r11_raycast_no_world_shift_phantom_exact_tilted_endpoints_and_yaw_invariant_four_face() {
    let make_tri_stage = |verts: [Vec3; 3]| {
        let min = verts[0].min(verts[1]).min(verts[2]).to_array();
        let max = verts[0].max(verts[1]).max(verts[2]).to_array();
        let root = ColChunk {
            file_offset: 0,
            version: 4,
            kind: 3,
            tree_path: 0,
            vertices: verts.map(|v| v.to_array()).to_vec(),
            bvh_nodes: vec![BvhNode {
                aabb: Aabb { min, max },
                flags_raw: 1,
                kind: BvhNodeKind::Leaf {
                    first_tri: 0,
                    tri_count: 1,
                },
            }],
            triangles: vec![ColTriangle {
                indices: [0, 1, 2],
                flags_raw: 0,
                material_maps: [0; 2],
                packed_uvs: [0; 6],
            }],
            has_brake_wall: false,
            brake_wall: None,
            water_volumes: vec![],
            wet_water_volumes: vec![],
        };
        StageCollision::from_parts(
            ColFile {
                root,
                subchunks: vec![],
            },
            None,
            SurfaceDatabase::default(),
        )
    };

    // 1. Translating a 32 m triangle by +1024 m must not admit a ray `2^-12 m` outside its edge.
    for shift in [0.0f32, 1_024.0] {
        let verts = [
            Vec3::new(shift - 16.0, -8.0, 0.0),
            Vec3::new(shift + 16.0, -8.0, 0.0),
            Vec3::new(shift + 16.0, 8.0, 0.0),
        ];
        let x = shift + 16.0 + 2.0_f32.powi(-12);
        let a = Vec3::new(x, 0.0, 1.0);
        let b = Vec3::new(x, 0.0, -1.0);
        let mut s = make_tri_stage(verts);
        assert!(
            s.raycast_segment(a, b).is_none(),
            "shift={shift}: phantom terrain hit 2^-12 m outside edge"
        );
        let center = Vec3::new(x, 0.0, -0.5);
        s.add_synthetic_prop_box(
            center - Vec3::splat(0.125),
            center + Vec3::splat(0.125),
            31,
            CollisionObjectKind::RigidProp,
        );
        let hit = s
            .raycast_chassis_segment(a, b, &BTreeSet::new())
            .expect("prop hit behind missed triangle edge");
        assert_eq!(hit.object_kind, CollisionObjectKind::RigidProp);
    }

    // 2. Closed tilted segments ending exactly on a triangle interior point or vertex must hit.
    let v_int = [
        Vec3::new(0.786_867_14, 0.870_601_65, 1.162_099_8),
        Vec3::new(-0.446_193_7, -1.399_265_3, 0.449_285_5),
        Vec3::new(0.838_624_95, -0.686_716_1, -0.864_334_1),
    ];
    let s_int = make_tri_stage(v_int);
    assert!(
        s_int
            .raycast_segment(
                Vec3::new(-1.285_449_5, 0.423_496_72, 1.420_216_1),
                Vec3::new(0.491_541_4, -0.086_194_515, 0.477_287_77),
            )
            .is_some(),
        "exact tilted interior endpoint missed"
    );
    let v_vtx = [
        Vec3::new(-0.110_696_67, -0.463_446_14, 1.390_298_4),
        Vec3::new(-1.005_589_8, 1.197_944_2, 1.256_102_3),
        Vec3::new(1.596_172_1, 1.284_541_4, -0.034_698_963),
    ];
    let s_vtx = make_tri_stage(v_vtx);
    assert!(
        s_vtx
            .raycast_segment(Vec3::new(-0.391_038_24, -0.875_283_8, 1.327_910_2), v_vtx[0])
            .is_some(),
        "exact tilted vertex endpoint missed"
    );
}

#[test]
fn r12_col_bvh_refit_small_axis_slab_and_grazing_closed_endpoints() {
    let make_stage = |verts: [Vec3; 3], aabb: Aabb| {
        let root = ColChunk {
            file_offset: 0,
            version: 4,
            kind: 3,
            tree_path: 0,
            vertices: verts.map(|v| v.to_array()).to_vec(),
            bvh_nodes: vec![BvhNode {
                aabb,
                flags_raw: 1,
                kind: BvhNodeKind::Leaf {
                    first_tri: 0,
                    tri_count: 1,
                },
            }],
            triangles: vec![ColTriangle {
                indices: [0, 1, 2],
                flags_raw: 0,
                material_maps: [0; 2],
                packed_uvs: [0; 6],
            }],
            has_brake_wall: false,
            brake_wall: None,
            water_volumes: vec![],
            wet_water_volumes: vec![],
        };
        StageCollision::from_parts(
            ColFile {
                root,
                subchunks: vec![],
            },
            None,
            SurfaceDatabase::default(),
        )
    };

    // 1. Shipped `.col` underbounded leaf AABB (`track-10_O.col` subchunk 0xc668 leaf 63):
    //    vertex x = -1122.0463 lies 1 ULP outside stored leaf max.x = -1122.0464.
    let v_col = [
        Vec3::new(-1125.6293, -1430.1088, -27.056284),
        Vec3::new(-1122.0463, -1434.9208, -27.566336),
        Vec3::new(-1130.8481, -1433.9038, -27.137),
    ];
    let s_col = make_stage(
        v_col,
        Aabb {
            min: [-1136.1313, -1442.5356, -27.966593],
            max: [-1122.0464, -1427.2173, -27.056284],
        },
    );
    let hit_col = s_col
        .raycast_segment(
            Vec3::new(-1122.0463, -1434.9208, -27.441336),
            Vec3::new(-1122.0463, -1434.9208, -27.691336),
        )
        .expect("load-time BVH refit must retain shipped underbounded leaf vertex hits");
    assert!((hit_col.t - 0.5).abs() < 1e-6);

    // 2. Nonzero shallow axis (`dir.x = 2^-41 < 1e-12`) crosses the AABB slab cleanly.
    let e = 2.0_f32.powi(-42);
    let s_slab = make_stage(
        [Vec3::ZERO, Vec3::X, Vec3::Y],
        Aabb {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 0.0],
        },
    );
    let hit_slab = s_slab
        .raycast_segment(Vec3::new(-e, 0.25, 1.0), Vec3::new(e, 0.25, -0.5))
        .expect("shallow nonzero X axis must cross AABB slab");
    assert!((hit_slab.t - 2.0 / 3.0).abs() < 1e-6);

    // 3. Grazing dyadic closed endpoint (`angle ~ 2^-20`, `t_f64 = 1.0000000000050688`).
    let v_gr = [
        Vec3::new(-0.8502178, 0.040966988, -0.4929104),
        Vec3::new(-0.771245, 0.83341694, -0.50212383),
        Vec3::new(-0.24618816, -0.7138977, -0.23925495),
    ];
    let s_gr = make_stage(
        v_gr,
        Aabb {
            min: v_gr[0].min(v_gr[1]).min(v_gr[2]).to_array(),
            max: v_gr[0].max(v_gr[1]).max(v_gr[2]).to_array(),
        },
    );
    assert!(
        s_gr.raycast_segment(
            Vec3::new(-0.75844, -0.74208665, -0.4225874),
            Vec3::new(-0.6794672, 0.050363302, -0.4317999),
        )
        .is_some(),
        "exact grazing closed endpoint must hit via orient3d classification"
    );
}

#[test]
fn r13_grazing_same_side_rejection_and_exact_endpoint_prop_tie() {
    type Int3 = [i128; 3];
    let add = |a: Int3, b: Int3| -> Int3 { std::array::from_fn(|i| a[i] + b[i]) };
    let sub = |a: Int3, b: Int3| -> Int3 { std::array::from_fn(|i| a[i] - b[i]) };
    let scale = |a: Int3, k: i128| -> Int3 { a.map(|x| x * k) };
    let cross = |[a, b, c]: Int3, [d, e, f]: Int3| -> Int3 {
        [b * f - c * e, c * d - a * f, a * e - b * d]
    };
    let dot = |a: Int3, b: Int3| -> i128 { (0..3).map(|i| a[i] * b[i]).sum() };
    const INV_UNIT: f32 = 8_388_608.0;
    let exact_f32 = |p: Int3| -> Vec3 {
        let rv = Vec3::from_array(p.map(|x| x as f32 / INV_UNIT));
        assert_eq!(rv.to_array().map(|x| (x * INV_UNIT) as i128), p);
        rv
    };
    let grazing = |x1: i128, x2: i128, d: i128| -> ([Vec3; 3], Vec3, Vec3, i128, i128) {
        let v0 = [-999_991, -132_863, 223_009];
        let e1 = scale([x1, 832_040, 514_229], 4);
        let e2 = scale([x2, 1_346_269, 832_040], 4);
        let n = cross(e1, e2);
        assert_eq!(n[0].abs(), 16);
        let b0 = add(v0, add(e1, e2).map(|x| x / 4));
        let b = add(b0, [d, 0, 0]);
        let bump = -n[0].signum() * n[2].signum();
        let a = sub(b0, add(e1, [0, 0, bump]));
        let (sa, sb) = (dot(n, sub(a, v0)), dot(n, sub(b, v0)));
        (
            [v0, add(v0, e1), add(v0, e2)].map(exact_f32),
            exact_f32(a),
            exact_f32(b),
            sa,
            sb,
        )
    };
    let make_stage = |v: [Vec3; 3]| {
        let aabb = Aabb {
            min: v[0].min(v[1]).min(v[2]).to_array(),
            max: v[0].max(v[1]).max(v[2]).to_array(),
        };
        let col = ColFile {
            root: ColChunk {
                file_offset: 0,
                version: 4,
                kind: 3,
                tree_path: 0,
                vertices: v.map(|p| p.to_array()).to_vec(),
                bvh_nodes: vec![BvhNode {
                    aabb,
                    flags_raw: 1,
                    kind: BvhNodeKind::Leaf {
                        first_tri: 0,
                        tri_count: 1,
                    },
                }],
                triangles: vec![ColTriangle {
                    indices: [0, 1, 2],
                    flags_raw: 0,
                    material_maps: [0, 0],
                    packed_uvs: [0; 6],
                }],
                has_brake_wall: false,
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
            },
            subchunks: Vec::new(),
        };
        StageCollision::from_parts(col, None, SurfaceDatabase::default())
    };

    // 1. Same-side grazing segments (`sa * sb > 0`, `t_exact = 1 + ~1.8e-12`) whose raw `f64`
    //    Möller–Trumbore `t` rounds inside `[0, 1]` must still be rejected by two-sided `orient3d`.
    for i in -10..=10 {
        for j in -10..=10 {
            if i == 0 && j == 0 {
                continue;
            }
            let (v, a, b, sa, sb) = grazing(i * 28_871, j * 29_789, 1);
            assert!(sa * sb > 0);
            let stage = make_stage(v);
            assert!(
                stage.raycast_segment(a, b).is_none(),
                "i={i} j={j}: same-side grazing ray produced phantom terrain hit"
            );
        }
    }

    // 2. Exact grazing closed-endpoint tie (`sb == 0`, `t_exact = 1.0`) between terrain and a
    //    prop face at `b` must snap terrain `t = 1.0` so the prop tie-break is never masked.
    for i in -10..=10 {
        for j in -10..=10 {
            if i == 0 && j == 0 {
                continue;
            }
            let (v, a, b, sa, sb) = grazing(i * 28_871, j * 29_789, 0);
            assert!(sa != 0 && sb == 0);
            let mut stage = make_stage(v);
            let d = Vec3::splat(0.25);
            let (bottom, top) = if a.z < b.z {
                (b - Vec3::new(d.x, d.y, 0.0), b + d)
            } else {
                (b - d, b + Vec3::new(d.x, d.y, 0.0))
            };
            stage.add_synthetic_prop_box(bottom, top, 31, CollisionObjectKind::RigidProp);
            let hit = stage
                .raycast_chassis_segment(a, b, &BTreeSet::new())
                .expect("exact endpoint tie must hit prop");
            assert_eq!(
                (hit.object_kind, hit.surface.t),
                (CollisionObjectKind::RigidProp, 1.0),
                "i={i} j={j}: grazing terrain masked prop at exact endpoint tie"
            );
        }
    }

    // 3. Z-rotated synthetic prop coincident at `z = 0` must preserve exact `z = 0.0` (zero
    //    quaternion-squaring Z-drift) and win the exact `t = 1.0` endpoint tie over terrain.
    let v_flat = [
        Vec3::new(-1.0, -1.0, 0.0),
        Vec3::new(1.0, -1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ];
    for yaw in [0.1_f32, 0.2, 0.3, 0.5, 0.7, 1.0] {
        let mut stage = make_stage(v_flat);
        stage.add_synthetic_oriented_box(
            Vec3::new(0.0, 0.0, -0.5),
            Vec3::new(0.7, 0.7, 0.5),
            yaw,
            31,
            CollisionObjectKind::RigidProp,
        );
        let hit = stage
            .raycast_chassis_segment(Vec3::Z, Vec3::ZERO, &BTreeSet::new())
            .expect("coincident Z-rotated prop must hit at z = 0");
        assert_eq!(
            hit.object_kind,
            CollisionObjectKind::RigidProp,
            "yaw={yaw}: Z-rotated prop lost exact z=0 endpoint tie to terrain"
        );
    }
}
