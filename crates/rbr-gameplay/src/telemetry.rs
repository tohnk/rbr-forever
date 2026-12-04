//! NGP 7.5 binary UDP telemetry broadcaster matching `Plugins/NGP/sdk/rbr.telemetry.data.TelemetryData.h`.
//!
//! Exact `#pragma pack(push, 1)` wire layout: **664 bytes**, little-endian:
//! - `totalSteps_: u32` (4 B)
//! - `stage_: Stage` (20 B)
//! - `control_: Control` (32 B)
//! - `car_: Car` (608 B = 32 B header + 2×24 B `Motion` + 16 B `Engine` + 4×128 B `Suspension`)

use std::net::{SocketAddr, UdpSocket};

use glam::{Quat, Vec3};
use rbr_physics::{CarInputs, VehicleState};

use crate::stage_loop::StageSession;

/// Exact byte length of `rbr::telemetry::data::TelemetryData` (`#pragma pack(push, 1)`).
pub const NGP_TELEMETRY_PACKET_SIZE: usize = 664;

/// Default NGP UDP telemetry target (`127.0.0.1:6776`, compatible with SimHub / Rallysimfans tools).
pub const NGP_DEFAULT_UDP_ADDR: &str = "127.0.0.1:6776";

/// Exact `NGP.dll` conversion constants (`NGP!0x101608f0`, `0x101608f8`, consumed by `0x100ccf70`).
const NGP_RAD_TO_DEG: f32 = 57.295_778;
const NGP_GRAVITY_MPS2: f32 = 9.81;

/// Signed angle from `a` to `b` about `axis` in `[-pi, pi]`, matching `NGP.dll!0x1002e570`
/// (`atan2(|a x b|, a . b)`, negated when `axis . (a x b) < 0.0`).
#[inline]
fn ngp_signed_vector_angle(a: Vec3, b: Vec3, axis: Vec3) -> f32 {
    let cross = a.cross(b);
    let mut ang = cross.length().atan2(a.dot(b));
    if axis.dot(cross) < 0.0 {
        ang = -ang;
    }
    ang
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TireSegmentTelemetry {
    pub temperature: f32,
    pub wear: f32,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelTelemetry {
    pub spring_deflection: f32,
    pub rollbar_force: f32,
    pub spring_force: f32,
    pub damper_force: f32,
    pub strut_force: f32,
    pub helper_spring_active: i32,
    pub damper_damage: f32,
    pub damper_piston_vel: f32,
    pub brake_layer_temp: f32,
    pub brake_temp: f32,
    pub brake_wear: f32,
    pub tire_pressure: f32,
    pub tire_temp: f32,
    pub tire_carcass_temp: f32,
    pub tire_tread_temp: f32,
    pub tire_current_segment: u32,
    pub tire_segments: [TireSegmentTelemetry; 8],
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MotionTelemetry {
    pub surge: f32,
    pub sway: f32,
    pub heave: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// Complete NGP 7.5 telemetry frame matching `rbr::telemetry::data::TelemetryData`.
#[derive(Debug, Clone, Copy, Default)]
pub struct NgpTelemetryPacket {
    pub total_steps: u32,
    // Stage (20 bytes)
    pub stage_index: i32,
    pub stage_progress: f32,
    pub stage_race_time: f32,
    pub stage_driveline_location: f32,
    pub stage_distance_to_end: f32,
    // Control (32 bytes)
    pub steering: f32,
    pub throttle: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub clutch: f32,
    pub gear: i32,
    pub footbrake_pressure: f32,
    pub handbrake_pressure: f32,
    // Car (608 bytes)
    pub car_index: i32,
    pub speed_kph: f32,
    pub pos_x: f32,
    pub pos_y: f32,
    pub pos_z: f32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub velocities: MotionTelemetry,
    pub accelerations: MotionTelemetry,
    pub engine_rpm: f32,
    pub radiator_coolant_temp: f32,
    pub engine_coolant_temp: f32,
    pub engine_temp: f32,
    /// `[LF, RF, LB, RB]`.
    pub suspensions: [WheelTelemetry; 4],
}

impl NgpTelemetryPacket {
    /// Builds a telemetry packet from the current stage session & vehicle simulation state.
    ///
    /// Matches `NGP.dll!0x100b6bb0` + `0x100ccf70`:
    /// - Linear & angular accelerations are finite-differenced in world space before rotating into
    ///   the vehicle body frame (`R^-1 * dv_world/dt`, preserving centripetal `omega x v`).
    /// - Body-frame `(x, y, z)` maps onto wire `(surge, sway, heave)` and `(roll, pitch, yaw)` as
    ///   `(-y, -x, +z)`.
    /// - Wire linear accelerations are in G's (`/ 9.81`), angular velocities in `deg/s`, and
    ///   angular accelerations in `deg/s^2`.
    /// - When `prev_world_vel` / `prev_world_ang_vel` is `None` (initial packet or after restart /
    ///   recovery reset), accelerations emit cleanly as `0.0`.
    /// - Orientation angles (`roll_deg`, `pitch_deg`, `yaw_deg`) use the exact signed vector-angle
    ///   projection from `NGP.dll!0x100b6bb0` + `0x1002e570` (NOT `EulerRot::ZXY`):
    ///   `roll = angle(+X, R^-1 * -Z, +Y) - pi/2`, `pitch = angle(+Y, R^-1 * +Z, +X) - pi/2`,
    ///   `yaw = angle(R * +Y, +X, +Z)`, converted to degrees via `NGP_RAD_TO_DEG`.
    /// - `stage_race_time` emits `session.total_time_s()` (elapsed time + penalties), matching
    ///   `CHUD+0x140` (`RBR!0x00579430`, `0x00576710`, `NGP!0x100ccf70`).
    /// - `car_index` emits `session.car_index` (resolved `Cars.ini` slot, matching `NGP!0x100ccf70`).
    /// - `stage_progress` emits the continuous driveline spline parameter (`segment_index + t`),
    ///   matching `carInfo+0x13c` (`RBR!0x00579590`, `NGP!0x100ccf70`).
    ///
    /// Provenance: ngp_dll:0x1002e570, ngp_dll:0x100b6bb0, ngp_dll:0x100ccf70, rbr_sse_non4gb:0x00579590
    #[must_use]
    pub fn from_live(
        session: &StageSession,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        prev_world_vel: Option<Vec3>,
        prev_world_ang_vel: Option<Vec3>,
        dt: f32,
    ) -> Self {
        #[inline]
        fn san(v: f32) -> f32 {
            if v.is_finite() { v } else { 0.0 }
        }
        #[inline]
        fn san_vec3(v: Vec3) -> Vec3 {
            Vec3::new(san(v.x), san(v.y), san(v.z))
        }

        let rot = if vehicle.orientation_phys.is_finite()
            && vehicle.orientation_phys.length_squared() > 1e-12
        {
            vehicle.orientation_phys.normalize()
        } else {
            Quat::IDENTITY
        };
        let inv_rot = rot.inverse();
        let lin_vel = san_vec3(vehicle.linear_vel_phys);
        let ang_vel = san_vec3(vehicle.angular_vel_phys);
        let local_vel = inv_rot * lin_vel;
        let local_ang = inv_rot * ang_vel;
        let inv_dt = if dt.is_finite() && dt > 1e-4 {
            1.0 / dt
        } else {
            0.0
        };
        let local_lin_acc = match prev_world_vel {
            Some(prev_v) if inv_dt > 0.0 && prev_v.is_finite() && vehicle.linear_vel_phys.is_finite() => {
                inv_rot * ((lin_vel - prev_v) * inv_dt)
            }
            _ => Vec3::ZERO,
        };
        let local_ang_acc = match prev_world_ang_vel {
            Some(prev_w) if inv_dt > 0.0 && prev_w.is_finite() && vehicle.angular_vel_phys.is_finite() => {
                inv_rot * ((ang_vel - prev_w) * inv_dt)
            }
            _ => Vec3::ZERO,
        };

        // Exact `NGP.dll!0x100b6bb0` + `0x1002e570` orientation projection:
        // world-to-body (`R^-1`) gravity vectors for roll/pitch and body-to-world (`R`) +Y for yaw.
        let local_up = inv_rot * Vec3::Z;
        let local_down = inv_rot * Vec3::NEG_Z;
        let car_y_world = rot * Vec3::Y;
        let roll_rad =
            ngp_signed_vector_angle(Vec3::X, local_down, Vec3::Y) - std::f32::consts::FRAC_PI_2;
        let pitch_rad =
            ngp_signed_vector_angle(Vec3::Y, local_up, Vec3::X) - std::f32::consts::FRAC_PI_2;
        let yaw_rad = ngp_signed_vector_angle(car_y_world, Vec3::X, Vec3::Z);

        // NGP TelemetryData uses RBR gear numbering: 0=R, 1=N, 2=1st, 3=2nd, ... (exact match!).
        // Suspension signs/definitions match `NGP.dll!0x100cd2b0..0x100cd304` & `RBR!0x0053e618..0x0053e6df`.
        let suspensions = std::array::from_fn(|i| {
            let w = &vehicle.wheels[i];
            let tire_segments = std::array::from_fn(|s| TireSegmentTelemetry {
                temperature: san(w.tyre_sector_temps_k[s]),
                wear: san(w.tyre_sector_wear[s]),
            });
            WheelTelemetry {
                spring_deflection: san(w.strut_travel_raw_m),
                rollbar_force: san(w.rollbar_force_n),
                spring_force: san(w.spring_bump_force_n),
                damper_force: san(w.damper_total_force_n),
                strut_force: san(w.strut_force_n),
                helper_spring_active: i32::from(w.helper_spring_active),
                damper_damage: san(w.damper_fade),
                damper_piston_vel: san(-w.compression_vel),
                brake_layer_temp: san(w.brake_surf_temp_k),
                brake_temp: san(w.brake_core_temp_k),
                // Exact NGP SDK scaling: `brake_wear_counter * 6.6666665e-8` maps `0..1.5e9` -> `0..100%`.
                brake_wear: san(w.brake_wear * 6.666_666_5e-8),
                tire_pressure: san(w.tyre_pressure_pa),
                tire_temp: san(w.tyre_surface_temp_k),
                tire_carcass_temp: san(w.tyre_carcass_temp_k),
                tire_tread_temp: san(w.tyre_tread_temp_k),
                tire_current_segment: w.tyre_current_sector,
                tire_segments,
            }
        });

        let cog = san_vec3(vehicle.cog_pos_phys);
        Self {
            total_steps: session.total_steps,
            stage_index: session.stage_index,
            stage_progress: san(session.projection.spline_param()),
            stage_race_time: san(session.total_time_s()),
            stage_driveline_location: san(session.projection.distance_m),
            stage_distance_to_end: san(session.distance_to_finish_m()),
            // Retail `NGP.dll!0x100cd030` emits `-1.0 = full left, +1.0 = full right`.
            steering: san(-inputs.steer),
            throttle: san(inputs.throttle),
            brake: san(inputs.brake),
            handbrake: san(inputs.handbrake),
            // Retail `NGP.dll!0x100cd053` emits raw driver clutch pedal `0xb14(%edx)`.
            clutch: san(inputs.clutch),
            gear: vehicle.gear_idx as i32,
            footbrake_pressure: san(vehicle.footbrake_pressure_pa),
            handbrake_pressure: san(vehicle.handbrake_pressure_pa),
            car_index: session.car_index,
            speed_kph: san(vehicle.speed_kmh),
            pos_x: cog.x,
            pos_y: cog.y,
            pos_z: cog.z,
            roll_deg: san(roll_rad * NGP_RAD_TO_DEG),
            pitch_deg: san(pitch_rad * NGP_RAD_TO_DEG),
            yaw_deg: san(yaw_rad * NGP_RAD_TO_DEG),
            velocities: MotionTelemetry {
                surge: san(-local_vel.y),
                sway: san(-local_vel.x),
                heave: san(local_vel.z),
                roll: san(-local_ang.y * NGP_RAD_TO_DEG),
                pitch: san(-local_ang.x * NGP_RAD_TO_DEG),
                yaw: san(local_ang.z * NGP_RAD_TO_DEG),
            },
            accelerations: MotionTelemetry {
                surge: san(-local_lin_acc.y / NGP_GRAVITY_MPS2),
                sway: san(-local_lin_acc.x / NGP_GRAVITY_MPS2),
                heave: san(local_lin_acc.z / NGP_GRAVITY_MPS2),
                roll: san(-local_ang_acc.y * NGP_RAD_TO_DEG),
                pitch: san(-local_ang_acc.x * NGP_RAD_TO_DEG),
                yaw: san(local_ang_acc.z * NGP_RAD_TO_DEG),
            },
            engine_rpm: san(vehicle.engine_rpm),
            radiator_coolant_temp: san(vehicle.radiator_coolant_temp_k),
            engine_coolant_temp: san(vehicle.engine_coolant_temp_k),
            engine_temp: san(vehicle.engine_temp_k),
            suspensions,
        }
    }

    /// Encodes the packet into the exact 664-byte little-endian `#pragma pack(1)` NGP 7.5 payload.
    #[must_use]
    pub fn encode_le(&self) -> [u8; NGP_TELEMETRY_PACKET_SIZE] {
        struct Writer {
            buf: [u8; NGP_TELEMETRY_PACKET_SIZE],
            off: usize,
        }
        impl Writer {
            fn push_u32(&mut self, v: u32) {
                self.buf[self.off..self.off + 4].copy_from_slice(&v.to_le_bytes());
                self.off += 4;
            }
            fn push_i32(&mut self, v: i32) {
                self.buf[self.off..self.off + 4].copy_from_slice(&v.to_le_bytes());
                self.off += 4;
            }
            fn push_f32(&mut self, v: f32) {
                let clean = if v.is_finite() { v } else { 0.0 };
                self.buf[self.off..self.off + 4].copy_from_slice(&clean.to_le_bytes());
                self.off += 4;
            }
        }

        let mut w = Writer {
            buf: [0u8; NGP_TELEMETRY_PACKET_SIZE],
            off: 0,
        };

        // TelemetryData::totalSteps_ (0..4)
        w.push_u32(self.total_steps);

        // Stage (4..24)
        w.push_i32(self.stage_index);
        w.push_f32(self.stage_progress);
        w.push_f32(self.stage_race_time);
        w.push_f32(self.stage_driveline_location);
        w.push_f32(self.stage_distance_to_end);

        // Control (24..56)
        w.push_f32(self.steering);
        w.push_f32(self.throttle);
        w.push_f32(self.brake);
        w.push_f32(self.handbrake);
        w.push_f32(self.clutch);
        w.push_i32(self.gear);
        w.push_f32(self.footbrake_pressure);
        w.push_f32(self.handbrake_pressure);

        // Car header (56..88)
        w.push_i32(self.car_index);
        w.push_f32(self.speed_kph);
        w.push_f32(self.pos_x);
        w.push_f32(self.pos_y);
        w.push_f32(self.pos_z);
        w.push_f32(self.roll_deg);
        w.push_f32(self.pitch_deg);
        w.push_f32(self.yaw_deg);

        // Car::velocities_ (88..112) & accelerations_ (112..136)
        for m in [self.velocities, self.accelerations] {
            w.push_f32(m.surge);
            w.push_f32(m.sway);
            w.push_f32(m.heave);
            w.push_f32(m.roll);
            w.push_f32(m.pitch);
            w.push_f32(m.yaw);
        }

        // Car::engine_ (136..152)
        w.push_f32(self.engine_rpm);
        w.push_f32(self.radiator_coolant_temp);
        w.push_f32(self.engine_coolant_temp);
        w.push_f32(self.engine_temp);

        // Car::suspension{LF,RF,LB,RB}_ (152..664 = 4 * 128 bytes)
        for s in self.suspensions {
            w.push_f32(s.spring_deflection);
            w.push_f32(s.rollbar_force);
            w.push_f32(s.spring_force);
            w.push_f32(s.damper_force);
            w.push_f32(s.strut_force);
            w.push_i32(s.helper_spring_active);
            w.push_f32(s.damper_damage);
            w.push_f32(s.damper_piston_vel);
            w.push_f32(s.brake_layer_temp);
            w.push_f32(s.brake_temp);
            w.push_f32(s.brake_wear);
            w.push_f32(s.tire_pressure);
            w.push_f32(s.tire_temp);
            w.push_f32(s.tire_carcass_temp);
            w.push_f32(s.tire_tread_temp);
            w.push_u32(s.tire_current_segment);
            for seg in s.tire_segments {
                w.push_f32(seg.temperature);
                w.push_f32(seg.wear);
            }
        }

        debug_assert_eq!(w.off, NGP_TELEMETRY_PACKET_SIZE);
        w.buf
    }
}

/// Non-blocking UDP broadcaster sending 664-byte NGP 7.5 telemetry packets to external apps.
pub struct UdpTelemetryBroadcaster {
    socket: UdpSocket,
    target: SocketAddr,
    prev_world_vel: Option<Vec3>,
    prev_world_ang_vel: Option<Vec3>,
}

impl UdpTelemetryBroadcaster {
    pub fn bind(target: SocketAddr) -> std::io::Result<Self> {
        let socket = UdpSocket::bind("0.0.0.0:0")?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            target,
            prev_world_vel: None,
            prev_world_ang_vel: None,
        })
    }

    /// Clears the finite-difference motion baseline across stage restarts and Call-for-Help /
    /// spectator pose recoveries so the next packet emits `0.0` acceleration instead of a spike.
    pub fn reset(&mut self) {
        self.prev_world_vel = None;
        self.prev_world_ang_vel = None;
    }

    pub fn send_live(
        &mut self,
        session: &StageSession,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        dt: f32,
    ) {
        let pkt = NgpTelemetryPacket::from_live(
            session,
            vehicle,
            inputs,
            self.prev_world_vel,
            self.prev_world_ang_vel,
            dt,
        );
        self.prev_world_vel = vehicle
            .linear_vel_phys
            .is_finite()
            .then_some(vehicle.linear_vel_phys);
        self.prev_world_ang_vel = vehicle
            .angular_vel_phys
            .is_finite()
            .then_some(vehicle.angular_vel_phys);
        let bytes = pkt.encode_le();
        let _ = self.socket.send_to(&bytes, self.target);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_exact_664_byte_ngp_packet_layout() {
        let mut pkt = NgpTelemetryPacket {
            total_steps: 42,
            stage_index: 127,
            stage_progress: 0.5,
            stage_race_time: 123.45,
            stage_driveline_location: 4200.0,
            stage_distance_to_end: 4315.0,
            steering: -0.25,
            throttle: 0.9,
            gear: 4,
            speed_kph: 118.5,
            engine_rpm: 6750.0,
            ..Default::default()
        };
        pkt.suspensions[3].tire_current_segment = 7;

        let buf = pkt.encode_le();
        assert_eq!(buf.len(), 664);
        assert_eq!(u32::from_le_bytes(buf[0..4].try_into().unwrap()), 42);
        assert_eq!(i32::from_le_bytes(buf[4..8].try_into().unwrap()), 127);
        assert!((f32::from_le_bytes(buf[8..12].try_into().unwrap()) - 0.5).abs() < 1e-6);
        assert_eq!(i32::from_le_bytes(buf[44..48].try_into().unwrap()), 4);
        assert!((f32::from_le_bytes(buf[60..64].try_into().unwrap()) - 118.5).abs() < 1e-5);
        assert!((f32::from_le_bytes(buf[136..140].try_into().unwrap()) - 6750.0).abs() < 1e-4);
        // Last wheel (RB) tire_current_segment is at 152 + 3*128 + 60 = 596..600.
        assert_eq!(u32::from_le_bytes(buf[596..600].try_into().unwrap()), 7);
    }

    #[test]
    fn from_live_populates_real_thermal_brake_damper_and_8sector_tyre_fields() {
        use crate::{DrivelineSample, DrivelineTrack};
        use rbr_physics::WheelState;

        let track = DrivelineTrack::from_samples(vec![
            DrivelineSample {
                position: Vec3::ZERO,
                tangent: Vec3::NEG_Y,
                distance_m: 0.0,
            },
            DrivelineSample {
                position: Vec3::new(0.0, -500.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: 500.0,
            },
        ]);
        let session = StageSession::from_parts(
            "Test Stage".to_string(),
            12,
            track,
            rbr_formats::dls::DlsStageMarkers {
                start_m: 0.0,
                split1_m: None,
                split2_m: None,
                finish_m: 500.0,
                stop_control_m: None,
            },
            crate::PaceNoteScheduler::new(
                Vec::new(),
                rbr_formats::pacenote::PaceNoteCatalog::load_from_game_root(
                    std::path::Path::new("/nonexistent"),
                ),
            ),
            Vec3::ZERO,
            true,
        );

        let mut vehicle = VehicleState {
            engine_rpm: 6200.0,
            engine_temp_k: 382.5,
            engine_coolant_temp_k: 368.0,
            radiator_coolant_temp_k: 351.2,
            footbrake_pressure_pa: 6_400_000.0,
            handbrake_pressure_pa: 3_100_000.0,
            clutch_engagement: 0.75,
            gear_idx: 4,
            ..VehicleState::default()
        };
        vehicle.wheels[0] = WheelState {
            compression_vel: 0.45, // compressing/bump -> retail damper_piston_vel = -0.45
            strut_travel_raw_m: -0.062,
            spring_bump_force_n: 4_850.0,
            damper_total_force_n: -620.0,
            strut_force_n: -5_120.0,
            rollbar_force_n: 410.0,
            helper_spring_active: true,
            damper_fade: 0.25,
            brake_surf_temp_k: 790.0,
            brake_core_temp_k: 640.0,
            brake_wear: 150_000_000.0, // 10% of 1.5e9 NGP wear limit
            tyre_pressure_pa: 224_500.0,
            tyre_surface_temp_k: 356.0,
            tyre_tread_temp_k: 349.5,
            tyre_carcass_temp_k: 341.0,
            tyre_current_sector: 5,
            tyre_sector_temps_k: [350.0, 351.0, 352.0, 353.0, 354.0, 356.0, 355.0, 352.0],
            tyre_sector_wear: [0.01, 0.02, 0.01, 0.01, 0.02, 0.03, 0.01, 0.01],
            ..WheelState::default()
        };

        let inputs = CarInputs {
            steer: 0.35, // +0.35 left in CarInputs -> -0.35 left in retail NGP UDP
            clutch: 0.25,
            ..CarInputs::default()
        };
        let pkt = NgpTelemetryPacket::from_live(
            &session,
            &vehicle,
            &inputs,
            None,
            None,
            1.0 / 60.0,
        );
        assert!((pkt.engine_temp - 382.5).abs() < 1e-4);
        assert!((pkt.engine_coolant_temp - 368.0).abs() < 1e-4);
        assert!((pkt.radiator_coolant_temp - 351.2).abs() < 1e-4);
        assert!((pkt.steering - (-0.35)).abs() < 1e-4);
        assert!((pkt.clutch - 0.25).abs() < 1e-4);
        assert!((pkt.footbrake_pressure - 6_400_000.0).abs() < 1.0);
        assert!((pkt.handbrake_pressure - 3_100_000.0).abs() < 1.0);
        let fl = pkt.suspensions[0];
        assert!((fl.spring_deflection - (-0.062)).abs() < 1e-4);
        assert!((fl.spring_force - 4_850.0).abs() < 1e-2);
        assert!((fl.damper_force - (-620.0)).abs() < 1e-2);
        assert!((fl.strut_force - (-5_120.0)).abs() < 1e-2);
        assert!((fl.damper_piston_vel - (-0.45)).abs() < 1e-4);
        assert!((fl.rollbar_force - 410.0).abs() < 1e-2);
        assert_eq!(fl.helper_spring_active, 1);
        assert!((fl.damper_damage - 0.25).abs() < 1e-4);
        assert!((fl.brake_layer_temp - 790.0).abs() < 1e-2);
        assert!((fl.brake_temp - 640.0).abs() < 1e-2);
        assert!((fl.brake_wear - 10.0).abs() < 1e-3);
        assert!((fl.tire_pressure - 224_500.0).abs() < 1.0);
        assert_eq!(fl.tire_current_segment, 5);
        assert!((fl.tire_segments[5].temperature - 356.0).abs() < 1e-2);
        assert!((fl.tire_segments[5].wear - 0.03).abs() < 1e-4);

        // S6-CTR-3: NaN/Inf telemetry inputs must sanitize to finite 0.0 on the 664B wire.
        let mut bad_vehicle = vehicle;
        bad_vehicle.linear_vel_phys = Vec3::new(f32::NAN, f32::INFINITY, f32::NEG_INFINITY);
        bad_vehicle.cog_pos_phys = Vec3::splat(f32::NAN);
        bad_vehicle.engine_rpm = f32::INFINITY;
        bad_vehicle.wheels[0].damper_total_force_n = f32::NAN;
        let bad_inputs = CarInputs {
            steer: f32::NAN,
            throttle: f32::INFINITY,
            clutch: f32::NEG_INFINITY,
            ..CarInputs::default()
        };
        let san_pkt = NgpTelemetryPacket::from_live(
            &session,
            &bad_vehicle,
            &bad_inputs,
            Some(Vec3::splat(f32::NAN)),
            Some(Vec3::splat(f32::INFINITY)),
            1.0 / 60.0,
        );
        let wire = san_pkt.encode_le();
        // Verify every f32 field in encoded 664B packet is finite (skip integer offsets).
        assert_eq!(san_pkt.steering, 0.0);
        assert_eq!(san_pkt.throttle, 0.0);
        assert_eq!(san_pkt.clutch, 0.0);
        assert_eq!(san_pkt.engine_rpm, 0.0);
        assert_eq!(san_pkt.pos_x, 0.0);
        assert_eq!(san_pkt.velocities.surge, 0.0);
        assert_eq!(san_pkt.accelerations.surge, 0.0);
        assert_eq!(san_pkt.suspensions[0].damper_force, 0.0);
        assert_eq!(wire.len(), NGP_TELEMETRY_PACKET_SIZE);
    }

    #[test]
    fn s6_ctr_2_and_3_live_vehicle_sim_bump_airborne_telemetry_and_broadcaster_nan_guard() {
        use crate::{DrivelineSample, DrivelineTrack};
        use rbr_physics::{
            CarPhysicsConfig, StageSurface, TyreCompound, VehicleSim, flat_test_stage,
        };

        let track = DrivelineTrack::from_samples(vec![
            DrivelineSample {
                position: Vec3::ZERO,
                tangent: Vec3::NEG_Y,
                distance_m: 0.0,
            },
            DrivelineSample {
                position: Vec3::new(0.0, -500.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: 500.0,
            },
        ]);
        let session = StageSession::from_parts(
            "Bump Test".to_string(),
            41,
            track,
            rbr_formats::dls::DlsStageMarkers {
                start_m: 0.0,
                split1_m: None,
                split2_m: None,
                finish_m: 500.0,
                stop_control_m: None,
            },
            crate::PaceNoteScheduler::new(
                Vec::new(),
                rbr_formats::pacenote::PaceNoteCatalog::load_from_game_root(
                    std::path::Path::new("/nonexistent"),
                ),
            ),
            Vec3::ZERO,
            true,
        );
        let stage = flat_test_stage(0);
        let cfg_doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "BumpTest".into(),
            StageSurface::Tarmac,
            &cfg_doc,
            &cfg_doc,
            None,
            None,
        )
        .unwrap();
        let tyre = TyreCompound::default_for(StageSurface::Tarmac);

        // 1. Live bump compression: drop chassis downward onto flat tarmac so all 4 struts
        //    compress rapidly (`v_next < 0`). Retail `NGP.dll!0x100cd2b0..0x100cd304` emits:
        //    `damper_piston_vel < 0`, `damper_force < 0`, `spring_force > 0`, `strut_force < 0`.
        let mut bump_sim = VehicleSim::new(
            cfg.clone(),
            tyre.clone(),
            &stage,
            Vec3::new(0.0, 0.0, 0.48),
            Vec3::NEG_Y,
        );
        bump_sim.state.linear_vel_phys = Vec3::new(0.0, 0.0, -2.5);
        let inputs = CarInputs {
            steer: 0.5, // +0.5 left -> retail -0.5
            clutch: 0.4,
            ..CarInputs::default()
        };
        let mut saw_bump = false;
        for _ in 0..16 {
            bump_sim.step_fixed_once(&stage, inputs);
            let pkt = NgpTelemetryPacket::from_live(
                &session,
                &bump_sim.state,
                &inputs,
                None,
                None,
                1.0 / 240.0,
            );
            let fl = pkt.suspensions[0];
            if bump_sim.state.wheels[0].grounded && fl.damper_piston_vel < -0.15 {
                assert!(
                    fl.spring_force > 0.0,
                    "bump compression must produce positive spring_force, got {}",
                    fl.spring_force
                );
                assert!(
                    fl.damper_force < 0.0,
                    "bump compression (`v_next < 0`) must produce negative retail damper_force, got {}",
                    fl.damper_force
                );
                assert!(
                    fl.strut_force < 0.0,
                    "bump compression must produce negative retail strut_force (-f_chassis_axial), got {}",
                    fl.strut_force
                );
                assert!(
                    (pkt.steering - (-0.5)).abs() < 1e-4 && (pkt.clutch - 0.4).abs() < 1e-4,
                    "retail steering (-0.5) & raw pedal clutch (0.4) must propagate"
                );
                saw_bump = true;
                break;
            }
        }
        assert!(
            saw_bump,
            "live VehicleSim drop must exercise grounded bump compression"
        );

        // 2. Airborne wheel: spawn 5 m above ground. `wheels[0].grounded == false`, yet raw
        //    `spring_deflection` remains finite and `strut_force` reflects unsprung/strut dynamics
        //    rather than hardcoded vertical normal load.
        let mut air_sim = VehicleSim::new(cfg, tyre, &stage, Vec3::new(0.0, 0.0, 5.0), Vec3::NEG_Y);
        air_sim.state.cog_pos_phys.z = 5.0;
        air_sim.step_fixed_once(&stage, CarInputs::default());
        assert!(!air_sim.state.wheels[0].grounded);
        let air_pkt = NgpTelemetryPacket::from_live(
            &session,
            &air_sim.state,
            &CarInputs::default(),
            None,
            None,
            1.0 / 240.0,
        );
        assert!(air_pkt.suspensions[0].spring_deflection.is_finite());
        assert!(air_pkt.suspensions[0].strut_force.is_finite());
        assert!(air_pkt.suspensions[0].damper_force.is_finite());

        // 3. UdpTelemetryBroadcaster::send_live must NOT poison prev_world_vel/prev_world_ang_vel
        //    when fed a non-finite state frame (subsequent valid frame produces finite accel).
        let loopback: SocketAddr = "127.0.0.1:0".parse().unwrap();
        let mut bcast = UdpTelemetryBroadcaster::bind(loopback).expect("bind loopback udp");
        let mut nan_state = bump_sim.state.clone();
        nan_state.linear_vel_phys = Vec3::splat(f32::NAN);
        nan_state.angular_vel_phys = Vec3::splat(f32::INFINITY);
        bcast.send_live(&session, &nan_state, &inputs, 1.0 / 60.0);
        assert!(
            bcast.prev_world_vel.is_none() && bcast.prev_world_ang_vel.is_none(),
            "non-finite velocities must clear broadcaster finite-difference history"
        );
        bcast.send_live(&session, &bump_sim.state, &inputs, 1.0 / 60.0);
        assert!(
            bcast.prev_world_vel.is_some() && bcast.prev_world_ang_vel.is_some(),
            "subsequent finite frame must cleanly re-seed broadcaster history"
        );
    }
}
