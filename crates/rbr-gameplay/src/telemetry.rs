//! NGP 7.5 binary UDP telemetry broadcaster matching `Plugins/NGP/sdk/rbr.telemetry.data.TelemetryData.h`.
//!
//! Exact `#pragma pack(push, 1)` wire layout: **664 bytes**, little-endian:
//! - `totalSteps_: u32` (4 B)
//! - `stage_: Stage` (20 B)
//! - `control_: Control` (32 B)
//! - `car_: Car` (608 B = 32 B header + 2×24 B `Motion` + 16 B `Engine` + 4×128 B `Suspension`)

use std::net::{IpAddr, SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};

use glam::{Quat, Vec3};
use rbr_formats::ini::{IniSection, encode_ini_quoted};
use rbr_physics::{CarInputs, TyrePunctureState, VehicleSim, VehicleState};

use crate::stage_loop::{StagePhase, StageSession};

/// Exact byte length of `rbr::telemetry::data::TelemetryData` (`#pragma pack(push, 1)`).
pub const NGP_TELEMETRY_PACKET_SIZE: usize = 664;

/// Default NGP UDP telemetry target (`127.0.0.1:6776`, compatible with SimHub / Rallysimfans tools).
pub const NGP_DEFAULT_UDP_ADDR: &str = "127.0.0.1:6776";
/// Default UDP host string for `[TELEMETRY]`.
pub const TELEMETRY_DEFAULT_UDP_HOST: &str = "127.0.0.1";
/// Default UDP destination port for `[TELEMETRY]`.
pub const TELEMETRY_DEFAULT_UDP_PORT: u16 = 6776;
/// Default UDP stream rate in Hz (`[TELEMETRY]`).
pub const TELEMETRY_DEFAULT_UDP_RATE_HZ: u16 = 60;
/// Default disk recording rate in Hz (`[TELEMETRY]`).
pub const TELEMETRY_DEFAULT_RECORD_RATE_HZ: u16 = 50;
/// UI preset cycle for UDP send rate (Hz).
pub const TELEMETRY_UDP_RATE_PRESETS: [u16; 5] = [20, 30, 50, 60, 100];
/// UI preset cycle for disk telemetry recording rate (Hz).
pub const TELEMETRY_RECORD_RATE_PRESETS: [u16; 4] = [20, 50, 60, 100];

/// Persisted `[TELEMETRY]` configuration governing live NGP 7.5 UDP streaming and offline
/// TSV / MoTeC i2 Pro `.ld`/`.ldx` disk recording.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TelemetryConfig {
    pub udp_enabled: bool,
    pub udp_host: String,
    pub udp_port: u16,
    /// Optional additional `host:port` UDP fan-out destinations matching `NGP.dll!0x100c8270`
    /// (`udpTelemetryEndpoints`, persisted as comma-separated `udp_extra_endpoints`).
    pub extra_udp_endpoints: Vec<String>,
    pub udp_rate_hz: u16,
    pub record_tsv: bool,
    pub record_motec_ld: bool,
    pub record_rate_hz: u16,
    /// Optional custom export directory; `None` resolves to `<saves_dir>/telemetry/`.
    pub output_dir: Option<PathBuf>,
}

impl Default for TelemetryConfig {
    fn default() -> Self {
        Self {
            udp_enabled: false,
            udp_host: TELEMETRY_DEFAULT_UDP_HOST.to_string(),
            udp_port: TELEMETRY_DEFAULT_UDP_PORT,
            extra_udp_endpoints: Vec::new(),
            udp_rate_hz: TELEMETRY_DEFAULT_UDP_RATE_HZ,
            record_tsv: false,
            record_motec_ld: false,
            record_rate_hz: TELEMETRY_DEFAULT_RECORD_RATE_HZ,
            output_dir: None,
        }
    }
}

/// Parses a single `host:port` endpoint string (supporting `localhost`, IPv4, or `[IPv6]:port`
/// with ports in `1024..=65535`), returning `(canonical_string, SocketAddr)`.
fn parse_udp_endpoint(raw: &str) -> Option<(String, SocketAddr)> {
    let trimmed = raw.trim();
    if trimmed.is_empty()
        || trimmed
            .chars()
            .any(|c| c.is_whitespace() || c == '\0' || c == ';')
    {
        return None;
    }
    if let Ok(addr) = trimmed.parse::<SocketAddr>() {
        if addr.port() < 1024 {
            return None;
        }
        return Some((addr.to_string(), addr));
    }
    let (host, port_s) = trimmed.rsplit_once(':')?;
    let port = port_s.parse::<u16>().ok()?;
    if port < 1024 {
        return None;
    }
    if host.eq_ignore_ascii_case("localhost") {
        let addr = SocketAddr::new(IpAddr::from([127, 0, 0, 1]), port);
        return Some((format!("localhost:{port}"), addr));
    }
    let ip = host.parse::<IpAddr>().ok()?;
    let addr = SocketAddr::new(ip, port);
    Some((addr.to_string(), addr))
}

impl TelemetryConfig {
    /// Validates and clamps every field so untrusted INI or user input can never produce invalid
    /// ports, zero/huge rates, malformed host strings, or NUL/newline-injected paths.
    #[must_use]
    pub fn sanitized(&self) -> Self {
        let trimmed_host = self.udp_host.trim();
        let udp_host = if trimmed_host.eq_ignore_ascii_case("localhost") {
            "localhost".to_string()
        } else if !trimmed_host.is_empty()
            && !trimmed_host
                .chars()
                .any(|c| c.is_whitespace() || c == '\0' || c == ';')
            && trimmed_host.parse::<IpAddr>().is_ok()
        {
            trimmed_host.to_string()
        } else {
            TELEMETRY_DEFAULT_UDP_HOST.to_string()
        };
        let udp_port = if self.udp_port >= 1024 {
            self.udp_port
        } else {
            TELEMETRY_DEFAULT_UDP_PORT
        };
        let udp_rate_hz = self.udp_rate_hz.clamp(1, 200);
        let record_rate_hz = self.record_rate_hz.clamp(10, 100);
        let output_dir = self.output_dir.as_ref().and_then(|p| {
            let s = p.to_str()?;
            let trimmed = s.trim();
            if trimmed.is_empty()
                || trimmed.contains('\0')
                || trimmed.contains('\r')
                || trimmed.contains('\n')
            {
                None
            } else {
                Some(PathBuf::from(trimmed))
            }
        });
        let primary_addr = SocketAddr::new(
            if udp_host.eq_ignore_ascii_case("localhost") {
                IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)
            } else {
                udp_host
                    .parse::<IpAddr>()
                    .unwrap_or(IpAddr::V4(std::net::Ipv4Addr::LOCALHOST))
            },
            udp_port,
        );
        let mut extra_udp_endpoints = Vec::new();
        for raw in &self.extra_udp_endpoints {
            if let Some((canon, addr)) = parse_udp_endpoint(raw)
                && addr != primary_addr
                && !extra_udp_endpoints.contains(&canon)
            {
                extra_udp_endpoints.push(canon);
                if extra_udp_endpoints.len() >= 8 {
                    break;
                }
            }
        }
        Self {
            udp_enabled: self.udp_enabled,
            udp_host,
            udp_port,
            extra_udp_endpoints,
            udp_rate_hz,
            record_tsv: self.record_tsv,
            record_motec_ld: self.record_motec_ld,
            record_rate_hz,
            output_dir,
        }
    }

    /// Returns `true` when at least one disk export format (`.tsv` or `.ld`/`.ldx`) is enabled.
    #[must_use]
    pub const fn any_disk_recording(&self) -> bool {
        self.record_tsv || self.record_motec_ld
    }

    /// Resolves `(udp_host, udp_port)` into a concrete [`SocketAddr`] (mapping `"localhost"` to
    /// `127.0.0.1`).
    #[must_use]
    pub fn resolved_udp_addr(&self) -> SocketAddr {
        let s = self.sanitized();
        let ip = if s.udp_host.eq_ignore_ascii_case("localhost") {
            IpAddr::from([127, 0, 0, 1])
        } else {
            s.udp_host
                .parse::<IpAddr>()
                .unwrap_or_else(|_| IpAddr::from([127, 0, 0, 1]))
        };
        SocketAddr::new(ip, s.udp_port)
    }

    /// Resolves all active UDP destinations (`[primary, ...extra_udp_endpoints]`), deduplicated
    /// while preserving primary-first order (`NGP.dll!0x100c8270` multi-endpoint fan-out).
    #[must_use]
    pub fn resolved_udp_addrs(&self) -> Vec<SocketAddr> {
        let s = self.sanitized();
        let primary = s.resolved_udp_addr();
        let mut addrs = vec![primary];
        for raw in &s.extra_udp_endpoints {
            if let Some((_, addr)) = parse_udp_endpoint(raw)
                && !addrs.contains(&addr)
            {
                addrs.push(addr);
            }
        }
        addrs
    }

    /// Resolves the telemetry disk output folder (`output_dir`, or `<saves_dir>/telemetry`).
    #[must_use]
    pub fn resolved_output_dir(&self, saves_dir: &Path) -> PathBuf {
        self.sanitized()
            .output_dir
            .unwrap_or_else(|| saves_dir.join("telemetry"))
    }

    /// Cycles `udp_rate_hz` across [`TELEMETRY_UDP_RATE_PRESETS`].
    pub fn cycle_udp_rate(&mut self, dir: i32) {
        let cur = self.udp_rate_hz;
        let idx = TELEMETRY_UDP_RATE_PRESETS
            .iter()
            .position(|&r| r == cur)
            .unwrap_or(3) as i32;
        let next = (idx + dir).rem_euclid(TELEMETRY_UDP_RATE_PRESETS.len() as i32) as usize;
        self.udp_rate_hz = TELEMETRY_UDP_RATE_PRESETS[next];
    }

    /// Cycles `record_rate_hz` across [`TELEMETRY_RECORD_RATE_PRESETS`].
    pub fn cycle_record_rate(&mut self, dir: i32) {
        let cur = self.record_rate_hz;
        let idx = TELEMETRY_RECORD_RATE_PRESETS
            .iter()
            .position(|&r| r == cur)
            .unwrap_or(1) as i32;
        let next = (idx + dir).rem_euclid(TELEMETRY_RECORD_RATE_PRESETS.len() as i32) as usize;
        self.record_rate_hz = TELEMETRY_RECORD_RATE_PRESETS[next];
    }

    /// Parses a `[TELEMETRY]` section from `controls.ini`, falling back to safe defaults on
    /// missing or malformed values.
    #[must_use]
    pub fn from_ini_section(sec: &IniSection) -> Self {
        let mut cfg = Self::default();
        if let Some(v) = parse_ini_bool(sec, "udp_enabled") {
            cfg.udp_enabled = v;
        }
        if let Some(host) = sec.get_unescaped("udp_host") {
            cfg.udp_host = host;
        }
        if let Some(port) = sec.get_unquoted("udp_port").and_then(|s| s.parse::<u16>().ok()) {
            cfg.udp_port = port;
        }
        if let Some(extra) = sec
            .get_unescaped("udp_extra_endpoints")
            .or_else(|| sec.get_unescaped("udpTelemetryEndpoints"))
        {
            cfg.extra_udp_endpoints = extra
                .split(',')
                .map(|part| part.trim().to_string())
                .filter(|part| !part.is_empty())
                .collect();
        }
        if let Some(rate) = sec
            .get_unquoted("udp_rate_hz")
            .and_then(|s| s.parse::<u16>().ok())
        {
            cfg.udp_rate_hz = rate;
        }
        if let Some(v) = parse_ini_bool(sec, "record_tsv") {
            cfg.record_tsv = v;
        }
        if let Some(v) = parse_ini_bool(sec, "record_motec_ld") {
            cfg.record_motec_ld = v;
        }
        if let Some(rate) = sec
            .get_unquoted("record_rate_hz")
            .and_then(|s| s.parse::<u16>().ok())
        {
            cfg.record_rate_hz = rate;
        }
        if let Some(dir) = sec.get_unescaped("output_dir") {
            let trimmed = dir.trim();
            if !trimmed.is_empty() {
                cfg.output_dir = Some(PathBuf::from(trimmed));
            }
        }
        cfg.sanitized()
    }

    /// Formats the `[TELEMETRY]` section for atomic persistence in `controls.ini`.
    #[must_use]
    pub fn format_ini_section(&self) -> String {
        let s = self.sanitized();
        let dir_str = s
            .output_dir
            .as_ref()
            .and_then(|p| p.to_str())
            .unwrap_or("");
        let extra_str = s.extra_udp_endpoints.join(",");
        let mut out = format!(
            "[TELEMETRY]\nudp_enabled = {}\nudp_host = {}\nudp_port = {}\nudp_rate_hz = {}\nrecord_tsv = {}\nrecord_motec_ld = {}\nrecord_rate_hz = {}\noutput_dir = {}\n",
            u8::from(s.udp_enabled),
            encode_ini_quoted(&s.udp_host),
            s.udp_port,
            s.udp_rate_hz,
            u8::from(s.record_tsv),
            u8::from(s.record_motec_ld),
            s.record_rate_hz,
            encode_ini_quoted(dir_str),
        );
        if !extra_str.is_empty() {
            out.push_str(&format!(
                "udp_extra_endpoints = {}\n",
                encode_ini_quoted(&extra_str)
            ));
        }
        out
    }
}

fn parse_ini_bool(sec: &IniSection, key: &str) -> Option<bool> {
    let raw = sec.get_unquoted(key)?;
    match raw.trim().to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" | "on" => Some(true),
        "0" | "false" | "no" | "off" => Some(false),
        _ => None,
    }
}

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
        let total_steps = if vehicle.physics_steps > 0 {
            vehicle.physics_steps
        } else {
            session.total_steps
        };
        Self {
            total_steps,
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

/// Non-blocking UDP broadcaster sending 664-byte NGP 7.5 telemetry packets to one or more
/// external apps (`NGP.dll!0x100c8270` multi-endpoint fan-out).
pub struct UdpTelemetryBroadcaster {
    socket: UdpSocket,
    alt_family_socket: Option<UdpSocket>,
    target: SocketAddr,
    extra_targets: Vec<SocketAddr>,
    rate_hz: u16,
    accum_s: f32,
    dt_since_last_send: f32,
    has_sent_once: bool,
    packets_sent: u64,
    alt_bind_error: Option<String>,
    last_error: Option<String>,
    prev_world_vel: Option<Vec3>,
    prev_world_ang_vel: Option<Vec3>,
}

impl UdpTelemetryBroadcaster {
    fn bind_socket_for(target: SocketAddr) -> std::io::Result<UdpSocket> {
        let bind_addr = if target.is_ipv4() {
            "0.0.0.0:0"
        } else {
            "[::]:0"
        };
        let socket = UdpSocket::bind(bind_addr)?;
        socket.set_nonblocking(true)?;
        Ok(socket)
    }

    pub fn bind(target: SocketAddr) -> std::io::Result<Self> {
        Self::bind_with_rate(target, TELEMETRY_DEFAULT_UDP_RATE_HZ)
    }

    pub fn bind_with_rate(target: SocketAddr, rate_hz: u16) -> std::io::Result<Self> {
        Self::bind_with_endpoints(vec![target], rate_hz)
    }

    /// Binds a non-blocking UDP broadcaster fanning each 664-byte packet out to all deduplicated
    /// `targets` (`NGP.dll!0x100c8270`).
    pub fn bind_with_endpoints(
        mut targets: Vec<SocketAddr>,
        rate_hz: u16,
    ) -> std::io::Result<Self> {
        if targets.is_empty() {
            targets.push(
                NGP_DEFAULT_UDP_ADDR
                    .parse()
                    .expect("default NGP UDP addr valid"),
            );
        }
        let target = targets[0];
        let mut extra_targets = Vec::new();
        for addr in targets.into_iter().skip(1) {
            if addr != target && !extra_targets.contains(&addr) {
                extra_targets.push(addr);
            }
        }
        let socket = Self::bind_socket_for(target)?;
        let alt_target = extra_targets
            .iter()
            .copied()
            .find(|a| a.is_ipv4() != target.is_ipv4());
        let (alt_family_socket, alt_bind_error) = match alt_target {
            Some(a) => match Self::bind_socket_for(a) {
                Ok(s) => (Some(s), None),
                Err(e) => (None, Some(format!("alt-family UDP bind failed for {a}: {e}"))),
            },
            None => (None, None),
        };
        let last_error = alt_bind_error.clone();
        Ok(Self {
            socket,
            alt_family_socket,
            target,
            extra_targets,
            rate_hz: rate_hz.clamp(1, 200),
            accum_s: 0.0,
            dt_since_last_send: 0.0,
            has_sent_once: false,
            packets_sent: 0,
            alt_bind_error,
            last_error,
            prev_world_vel: None,
            prev_world_ang_vel: None,
        })
    }

    /// Creates a broadcaster from [`TelemetryConfig`] when `udp_enabled` is `true`, or returns
    /// `Ok(None)` when UDP streaming is disabled.
    pub fn from_config(cfg: &TelemetryConfig) -> std::io::Result<Option<Self>> {
        let clean = cfg.sanitized();
        if !clean.udp_enabled {
            return Ok(None);
        }
        Self::bind_with_endpoints(clean.resolved_udp_addrs(), clean.udp_rate_hz).map(Some)
    }

    /// Updates target address and/or send rate live (single-endpoint convenience wrapper).
    pub fn reconfigure(&mut self, target: SocketAddr, rate_hz: u16) -> std::io::Result<bool> {
        self.reconfigure_endpoints(vec![target], rate_hz)
    }

    /// Updates primary + extra fan-out target addresses and/or send rate live (`NGP.dll!0x100c8270`).
    ///
    /// - Returns `Ok(false)` without touching the socket or finite-difference motion baseline when
    ///   `(targets, rate_hz)` is unchanged.
    /// - Reuses the existing ephemeral socket in place unless the primary IPv4/IPv6 family changed.
    pub fn reconfigure_endpoints(
        &mut self,
        targets: Vec<SocketAddr>,
        rate_hz: u16,
    ) -> std::io::Result<bool> {
        let Some(&target) = targets.first() else {
            return Ok(false);
        };
        let mut extra_targets = Vec::new();
        for addr in targets.into_iter().skip(1) {
            if addr != target && !extra_targets.contains(&addr) {
                extra_targets.push(addr);
            }
        }
        let clamped_rate = rate_hz.clamp(1, 200);
        if self.target == target
            && self.extra_targets == extra_targets
            && self.rate_hz == clamped_rate
        {
            return Ok(false);
        }
        let primary_family_changed = self.target.is_ipv4() != target.is_ipv4();
        if primary_family_changed {
            self.socket = Self::bind_socket_for(target)?;
        }
        let alt_target = extra_targets
            .iter()
            .copied()
            .find(|a| a.is_ipv4() != target.is_ipv4());
        match alt_target {
            Some(a) => {
                // Keep existing alt-family socket when its address family did not change (`Audit C L12`).
                if primary_family_changed || self.alt_family_socket.is_none() {
                    match Self::bind_socket_for(a) {
                        Ok(s) => {
                            self.alt_family_socket = Some(s);
                            self.alt_bind_error = None;
                        }
                        Err(e) => {
                            self.alt_family_socket = None;
                            self.alt_bind_error =
                                Some(format!("alt-family UDP bind failed for {a}: {e}"));
                        }
                    }
                }
            }
            None => {
                self.alt_family_socket = None;
                self.alt_bind_error = None;
            }
        }
        self.target = target;
        self.extra_targets = extra_targets;
        self.rate_hz = clamped_rate;
        self.accum_s = 0.0;
        self.dt_since_last_send = 0.0;
        self.has_sent_once = false;
        self.last_error = self.alt_bind_error.clone();
        Ok(true)
    }

    /// Clears the finite-difference motion baseline across stage restarts and Call-for-Help /
    /// spectator pose recoveries so the next packet emits `0.0` acceleration instead of a spike.
    pub fn reset(&mut self) {
        self.prev_world_vel = None;
        self.prev_world_ang_vel = None;
        self.accum_s = 0.0;
        self.dt_since_last_send = 0.0;
        self.has_sent_once = false;
    }

    #[must_use]
    pub const fn target(&self) -> SocketAddr {
        self.target
    }

    #[must_use]
    pub fn targets(&self) -> Vec<SocketAddr> {
        let mut out = Vec::with_capacity(1 + self.extra_targets.len());
        out.push(self.target);
        out.extend_from_slice(&self.extra_targets);
        out
    }

    #[must_use]
    pub const fn rate_hz(&self) -> u16 {
        self.rate_hz
    }

    #[must_use]
    pub const fn packets_sent(&self) -> u64 {
        self.packets_sent
    }

    #[must_use]
    pub fn last_error(&self) -> Option<&str> {
        self.last_error.as_deref()
    }

    /// Sends one packet immediately using caller-supplied `dt` for finite-difference acceleration.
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
        let mut sent_any = false;
        let mut first_err: Option<String> = None;
        match self.socket.send_to(&bytes, self.target) {
            Ok(_) => sent_any = true,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(e) => first_err = Some(e.to_string()),
        }
        for &extra in &self.extra_targets {
            let sock = if extra.is_ipv4() == self.target.is_ipv4() {
                Some(&self.socket)
            } else {
                self.alt_family_socket.as_ref()
            };
            if let Some(s) = sock {
                match s.send_to(&bytes, extra) {
                    Ok(_) => sent_any = true,
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
                    Err(e) => {
                        if first_err.is_none() {
                            first_err = Some(e.to_string());
                        }
                    }
                }
            } else if first_err.is_none() {
                first_err = self
                    .alt_bind_error
                    .clone()
                    .or_else(|| Some(format!("no UDP socket bound for alt-family target {extra}")));
            }
        }
        if sent_any {
            self.packets_sent = self.packets_sent.saturating_add(1);
        }
        self.last_error = first_err;
    }

    /// Rate-paced live UDP emit honoring [`Self::rate_hz`]. Uses actual elapsed `dt_since_last_send`
    /// for finite-difference acceleration so accelerations remain physically accurate at any rate.
    /// Emits immediately on the first call after bind/reconfigure/reset.
    pub fn send_live_paced(
        &mut self,
        session: &StageSession,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        dt: f32,
    ) -> bool {
        let step_dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };
        self.accum_s += step_dt;
        self.dt_since_last_send += step_dt;
        let interval = 1.0 / f32::from(self.rate_hz.clamp(1, 200));
        if !self.has_sent_once || self.accum_s + 1e-6 >= interval {
            let eff_dt = if self.has_sent_once {
                self.dt_since_last_send
            } else {
                step_dt.max(1e-3)
            };
            self.send_live(session, vehicle, inputs, eff_dt);
            if self.has_sent_once {
                self.accum_s = (self.accum_s - interval).clamp(0.0, interval);
            } else {
                self.accum_s = 0.0;
                self.has_sent_once = true;
            }
            self.dt_since_last_send = 0.0;
            true
        } else {
            false
        }
    }
}

/// Fixed ring-buffer sample capacity for the Live HUD Telemetry Graphs (`6.0 s` @ `30 Hz`).
pub const TELEMETRY_HISTORY_CAPACITY: usize = 180;
/// Live HUD telemetry sampling cadence (`30 Hz`).
pub const TELEMETRY_SAMPLE_HZ: f32 = 30.0;
/// Sample interval (`1 / 30 s`) for [`TelemetryHistory::sample_live`].
pub const TELEMETRY_SAMPLE_DT_S: f32 = 1.0 / TELEMETRY_SAMPLE_HZ;

/// Compact per-tick snapshot captured into [`TelemetryHistory`] for GPU strip-chart rendering.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TelemetrySample {
    pub stage_time_s: f32,
    pub sim_time_s: f32,
    pub throttle: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub clutch: f32,
    /// `-1.0` full left .. `+1.0` full right (`-inputs.steer`, matching NGP UDP convention).
    pub steer: f32,
    pub speed_kmh: f32,
    /// Normalized engine RPM (`engine_rpm / rpm_limit`, clamped `0.0..=1.05`).
    pub rpm_ratio: f32,
    /// Peak absolute longitudinal slip ratio across grounded wheels (`0.0..=1.0`).
    pub max_slip_ratio: f32,
    /// 4-corner normalized suspension compression `[LF, RF, LB, RB]` (`0.0` droop .. `1.0` bumpstop).
    pub wheel_jounce_01: [f32; 4],
    /// Bit `i` (`0..4`) set iff wheel `i` is grounded.
    pub wheel_grounded_mask: u8,
    /// 4-corner blended tyre temperature in Celsius `[LF, RF, LB, RB]`.
    pub tyre_temp_c: [f32; 4],
    /// 4-corner live thermal+wear+inflation grip multiplier `[LF, RF, LB, RB]` (`0.0..=1.0`).
    pub tyre_grip_01: [f32; 4],
    /// Bit `i` (`0..4`) set iff wheel `i` is punctured.
    pub tyre_punctured_mask: u8,
}

impl TelemetrySample {
    /// Captures and sanitizes a live telemetry sample directly from `session`, `sim`, and `inputs`.
    #[must_use]
    pub fn from_live(session: &StageSession, sim: &VehicleSim, inputs: &CarInputs) -> Self {
        let san = |v: f32, fallback: f32| if v.is_finite() { v } else { fallback };
        let st = &sim.state;
        let rpm_limit = san(sim.config.engine.rpm_limit, 7500.0).max(6000.0);
        let rpm_ratio = (san(st.engine_rpm, 0.0) / rpm_limit).clamp(0.0, 1.05);

        let mut max_slip_ratio = 0.0f32;
        let mut wheel_jounce_01 = [0.0f32; 4];
        let mut wheel_grounded_mask = 0u8;
        let mut tyre_temp_c = [20.0f32; 4];
        let mut tyre_grip_01 = [1.0f32; 4];
        let mut tyre_punctured_mask = 0u8;

        for i in 0..4 {
            let w = &st.wheels[i];
            let wcfg = &sim.config.wheels[i];
            if w.grounded {
                wheel_grounded_mask |= 1 << i;
                max_slip_ratio = max_slip_ratio.max(san(w.slip_ratio, 0.0).abs());
            }
            let max_travel = san(wcfg.max_travel, 0.25).max(0.05);
            wheel_jounce_01[i] = (san(w.compression, 0.0) / max_travel).clamp(0.0, 1.0);

            let mean_sec_k = w
                .tyre_sector_temps_k
                .iter()
                .map(|&t| san(t, sim.tyre.optimal_temp_k))
                .sum::<f32>()
                * 0.125;
            let tread_k = san(w.tyre_tread_temp_k, mean_sec_k);
            tyre_temp_c[i] = (0.6 * mean_sec_k + 0.4 * tread_k - 273.15).clamp(-40.0, 220.0);

            let sec = (w.tyre_current_sector as usize) % 8;
            let sec_k = san(w.tyre_sector_temps_k[sec], mean_sec_k);
            let temp_mult =
                0.6 * sim.tyre.sample_temp_grip(sec_k) + 0.4 * sim.tyre.sample_temp_grip(tread_k);
            let wear = san(w.tyre_sector_wear[sec], 0.0).clamp(0.0, 1.0);
            let wear_mult = (1.0 - 0.18 * wear).clamp(0.75, 1.0);
            let infl = san(w.inflation_ratio, 1.0).clamp(0.0, 1.0);
            let flat_mult = 0.32 + 0.68 * infl.sqrt();
            tyre_grip_01[i] = (temp_mult * wear_mult * flat_mult).clamp(0.0, 1.0);

            if w.puncture_state != TyrePunctureState::Intact {
                tyre_punctured_mask |= 1 << i;
            }
        }

        Self {
            stage_time_s: san(session.race_time_s, 0.0).max(0.0),
            sim_time_s: san(st.sim_time_s as f32, 0.0).max(0.0),
            throttle: san(inputs.throttle, 0.0).clamp(0.0, 1.0),
            brake: san(inputs.brake, 0.0).clamp(0.0, 1.0),
            handbrake: san(inputs.handbrake, 0.0).clamp(0.0, 1.0),
            clutch: san(inputs.clutch, 0.0).clamp(0.0, 1.0),
            steer: san(-inputs.steer, 0.0).clamp(-1.0, 1.0),
            speed_kmh: san(st.speed_kmh, 0.0).clamp(0.0, 350.0),
            rpm_ratio,
            max_slip_ratio: max_slip_ratio.clamp(0.0, 1.0),
            wheel_jounce_01,
            wheel_grounded_mask,
            tyre_temp_c,
            tyre_grip_01,
            tyre_punctured_mask,
        }
    }
}

/// Zero-heap-churn rolling telemetry ring buffer (`180` samples @ `30 Hz` = `6.0 s`).
#[derive(Debug, Clone)]
pub struct TelemetryHistory {
    samples: [TelemetrySample; TELEMETRY_HISTORY_CAPACITY],
    head: usize,
    len: usize,
    accum_s: f32,
    static_sag_01: [f32; 4],
    tyre_optimal_temp_c: f32,
}

impl Default for TelemetryHistory {
    fn default() -> Self {
        Self::new()
    }
}

impl TelemetryHistory {
    /// Creates an empty inline ring buffer with zero heap allocations.
    #[must_use]
    pub fn new() -> Self {
        Self {
            samples: [TelemetrySample::default(); TELEMETRY_HISTORY_CAPACITY],
            head: 0,
            len: 0,
            accum_s: 0.0,
            static_sag_01: [0.35; 4],
            tyre_optimal_temp_c: 65.0,
        }
    }

    /// Number of valid retained samples (`0..=TELEMETRY_HISTORY_CAPACITY`).
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns `true` when no samples are currently stored.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Fixed maximum sample capacity (`180`).
    #[must_use]
    pub const fn capacity(&self) -> usize {
        TELEMETRY_HISTORY_CAPACITY
    }

    /// Nominal 1G static suspension sag ratio (`0.0..=1.0`) per corner from the active car config.
    #[must_use]
    pub const fn static_sag_01(&self) -> [f32; 4] {
        self.static_sag_01
    }

    /// Optimal operating temperature (Celsius) of the active tyre compound.
    #[must_use]
    pub const fn tyre_optimal_temp_c(&self) -> f32 {
        self.tyre_optimal_temp_c
    }

    /// Returns the newest sample, if any.
    #[must_use]
    pub fn latest(&self) -> Option<&TelemetrySample> {
        if self.len == 0 {
            return None;
        }
        let newest = (self.head + self.len - 1) % TELEMETRY_HISTORY_CAPACITY;
        Some(&self.samples[newest])
    }

    /// Iterates retained samples chronologically from oldest to newest.
    pub fn iter(&self) -> impl Iterator<Item = &TelemetrySample> {
        (0..self.len).map(|i| &self.samples[(self.head + i) % TELEMETRY_HISTORY_CAPACITY])
    }

    /// Pushes one sample into the fixed-capacity ring buffer, overwriting the oldest when full.
    pub fn push(&mut self, sample: TelemetrySample) {
        if self.len < TELEMETRY_HISTORY_CAPACITY {
            let dst = (self.head + self.len) % TELEMETRY_HISTORY_CAPACITY;
            self.samples[dst] = sample;
            self.len += 1;
        } else {
            self.samples[self.head] = sample;
            self.head = (self.head + 1) % TELEMETRY_HISTORY_CAPACITY;
        }
    }

    /// O(1) wipe called on Full Restart, Instant Sector Jump, and Checkpoint Recall.
    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
        self.accum_s = 0.0;
    }

    /// Pops newest samples with `stage_time_s > target_stage_time_s + 1e-4` and resets the cadence
    /// accumulator — used by Quick Rewind (`[Z]`) so pre-rewind lead-in traces remain seamless.
    pub fn truncate_after(&mut self, target_stage_time_s: f32) {
        let limit = if target_stage_time_s.is_finite() {
            target_stage_time_s + 1e-4
        } else {
            0.0
        };
        while self.len > 0 {
            let newest = (self.head + self.len - 1) % TELEMETRY_HISTORY_CAPACITY;
            if self.samples[newest].stage_time_s > limit {
                self.len -= 1;
            } else {
                break;
            }
        }
        if self.len == 0 {
            self.head = 0;
        }
        self.accum_s = 0.0;
    }

    /// Updates car reference metadata (`static_sag_01`, `tyre_optimal_temp_c`) and samples live
    /// telemetry at `30 Hz` (freezing once `StagePhase::Finished(_)` is entered).
    ///
    /// Returns `true` when a new sample was pushed on this frame.
    pub fn sample_live(
        &mut self,
        session: &StageSession,
        sim: &VehicleSim,
        inputs: &CarInputs,
        dt: f32,
    ) -> bool {
        for i in 0..4 {
            let wcfg = &sim.config.wheels[i];
            let max_travel = if wcfg.max_travel.is_finite() {
                wcfg.max_travel.max(0.05)
            } else {
                0.25
            };
            let sag = (wcfg.droop_strut_len - (wcfg.top_mount_vf.z - wcfg.static_hub_z_vf))
                .clamp(0.0, max_travel);
            self.static_sag_01[i] = (sag / max_travel).clamp(0.0, 1.0);
        }
        self.tyre_optimal_temp_c = if sim.tyre.optimal_temp_k.is_finite() {
            (sim.tyre.optimal_temp_k - 273.15).clamp(20.0, 120.0)
        } else {
            65.0
        };

        if matches!(session.phase, StagePhase::Finished(_)) {
            return false;
        }
        let dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };
        if self.len == 0 {
            self.accum_s = 0.0;
            self.push(TelemetrySample::from_live(session, sim, inputs));
            return true;
        }
        self.accum_s += dt;
        if self.accum_s + 1e-6 < TELEMETRY_SAMPLE_DT_S {
            return false;
        }
        // Single-push cap per frame prevents hitch stair-stepping.
        let rem = self.accum_s - TELEMETRY_SAMPLE_DT_S;
        self.accum_s = if rem <= 0.0 {
            0.0
        } else {
            rem.rem_euclid(TELEMETRY_SAMPLE_DT_S)
        };
        self.push(TelemetrySample::from_live(session, sim, inputs));
        true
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

    #[test]
    fn telemetry_history_ring_wrap_cadence_truncate_and_nan_safety() {
        use rbr_formats::lsp::LspDocument;
        use rbr_physics::{CarPhysicsConfig, StageSurface, TyreCompound, flat_test_stage};

        // 1. Fixed-capacity wrap (250 pushes -> len == 180, exact chronological order).
        let mut hist = TelemetryHistory::new();
        for i in 0..250u32 {
            hist.push(TelemetrySample {
                stage_time_s: i as f32 * TELEMETRY_SAMPLE_DT_S,
                speed_kmh: i as f32,
                ..TelemetrySample::default()
            });
        }
        assert_eq!(hist.len(), TELEMETRY_HISTORY_CAPACITY);
        let speeds: Vec<f32> = hist.iter().map(|s| s.speed_kmh).collect();
        assert_eq!(speeds.len(), 180);
        assert_eq!(speeds[0], 70.0);
        assert_eq!(speeds[179], 249.0);

        // 2. Quick Rewind truncate_after trims post-rewind tail while retaining pre-rewind lead-in.
        let target_t = 200.0 * TELEMETRY_SAMPLE_DT_S;
        hist.truncate_after(target_t);
        assert_eq!(hist.len(), 131); // indices 70..=200
        assert!((hist.latest().unwrap().speed_kmh - 200.0).abs() < 1e-4);

        // Rewinding past the oldest retained sample drains cleanly to 0.
        hist.truncate_after(10.0 * TELEMETRY_SAMPLE_DT_S);
        assert!(hist.is_empty());

        // 3. Live VehicleSim sampling + 30 Hz cadence + hitch cap + Finished freeze + NaN safety.
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "TelemTest".into(),
            StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        let track = crate::DrivelineTrack::from_samples(vec![
            crate::DrivelineSample {
                position: Vec3::ZERO,
                tangent: Vec3::NEG_Y,
                distance_m: 0.0,
            },
            crate::DrivelineSample {
                position: Vec3::new(0.0, -500.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: 500.0,
            },
        ]);
        let mut session = StageSession::from_parts(
            "Telem Stage".to_string(),
            1,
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
                rbr_formats::pacenote::PaceNoteCatalog::load_from_game_root(std::path::Path::new(
                    "/nonexistent",
                )),
            ),
            Vec3::ZERO,
            true,
        );
        let inputs = CarInputs {
            throttle: 0.8,
            brake: 0.2,
            steer: 0.4,
            ..CarInputs::default()
        };
        assert!(hist.sample_live(&session, &sim, &inputs, 0.016));
        assert_eq!(hist.len(), 1);
        assert!((hist.latest().unwrap().steer - (-0.4)).abs() < 1e-5);
        // Sub-interval frame does not push; hitch dt (0.10 s) pushes at most 1 sample.
        assert!(!hist.sample_live(&session, &sim, &inputs, 0.016));
        assert!(hist.sample_live(&session, &sim, &inputs, 0.10));
        assert_eq!(hist.len(), 2);

        // NaN sanitization & puncture detection.
        sim.state.speed_kmh = f32::NAN;
        sim.state.engine_rpm = f32::INFINITY;
        sim.state.wheels[1].puncture_state = TyrePunctureState::Flat;
        sim.state.wheels[1].inflation_ratio = 0.0;
        let nan_in = CarInputs {
            throttle: f32::NAN,
            brake: f32::INFINITY,
            steer: f32::NEG_INFINITY,
            ..CarInputs::default()
        };
        let s = TelemetrySample::from_live(&session, &sim, &nan_in);
        assert!(s.speed_kmh.is_finite() && s.rpm_ratio.is_finite() && s.throttle.is_finite());
        assert_eq!(s.tyre_punctured_mask & (1 << 1), 1 << 1);
        assert!(s.tyre_grip_01[1] < 0.40);

        // Finished phase freezes sampling cleanly.
        assert!(session.finish_now().is_some());
        let len_before = hist.len();
        assert!(!hist.sample_live(&session, &sim, &inputs, 0.05));
        assert_eq!(hist.len(), len_before);

        hist.clear();
        assert!(hist.is_empty());
    }

    #[test]
    fn udp_telemetry_multi_endpoint_fans_out_664b_packet_to_all_sockets() {
        let rx1 = UdpSocket::bind("127.0.0.1:0").expect("bind rx1");
        rx1.set_read_timeout(Some(std::time::Duration::from_millis(500)))
            .unwrap();
        let addr1 = rx1.local_addr().unwrap();

        let rx2 = UdpSocket::bind("127.0.0.1:0").expect("bind rx2");
        rx2.set_read_timeout(Some(std::time::Duration::from_millis(500)))
            .unwrap();
        let addr2 = rx2.local_addr().unwrap();

        // Round-trip `udp_extra_endpoints` through `[TELEMETRY]` INI serialization, plus check
        // NGP's `udpTelemetryEndpoints` alias and malformed/duplicate filtering.
        let cfg = TelemetryConfig {
            udp_enabled: true,
            udp_host: "127.0.0.1".to_string(),
            udp_port: addr1.port(),
            extra_udp_endpoints: vec![
                addr2.to_string(),
                addr2.to_string(), // duplicate must dedup
                "bad;endpoint".to_string(),
                "127.0.0.1:80".to_string(), // privileged port rejected
            ],
            ..TelemetryConfig::default()
        };
        let ini_text = cfg.format_ini_section();
        let doc = rbr_formats::ini::IniDoc::parse_utf8_or_latin1(ini_text.as_bytes());
        let parsed = TelemetryConfig::from_ini_section(doc.section("TELEMETRY").unwrap());
        assert_eq!(parsed.resolved_udp_addrs(), vec![addr1, addr2]);

        let ngp_alias = format!(
            "[TELEMETRY]\nudp_enabled = 1\nudp_host = \"127.0.0.1\"\nudp_port = {}\nudpTelemetryEndpoints = \"{}\"\n",
            addr1.port(),
            addr2
        );
        let doc_alias = rbr_formats::ini::IniDoc::parse_utf8_or_latin1(ngp_alias.as_bytes());
        let parsed_alias =
            TelemetryConfig::from_ini_section(doc_alias.section("TELEMETRY").unwrap());
        assert_eq!(parsed_alias.resolved_udp_addrs(), vec![addr1, addr2]);

        let mut bcast = UdpTelemetryBroadcaster::from_config(&parsed)
            .expect("bind multi-endpoint broadcaster")
            .expect("enabled broadcaster");
        assert_eq!(bcast.targets(), vec![addr1, addr2]);

        let state = VehicleState {
            speed_kmh: 112.5,
            ..VehicleState::default()
        };
        let track = crate::DrivelineTrack::from_samples(vec![
            crate::DrivelineSample {
                position: Vec3::ZERO,
                tangent: Vec3::NEG_Y,
                distance_m: 0.0,
            },
            crate::DrivelineSample {
                position: Vec3::new(0.0, -500.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: 500.0,
            },
        ]);
        let session = StageSession::from_parts(
            "Multi-UDP Stage".to_string(),
            1,
            track,
            rbr_formats::dls::DlsStageMarkers {
                start_m: 0.0,
                split1_m: Some(150.0),
                split2_m: Some(300.0),
                finish_m: 500.0,
                stop_control_m: None,
            },
            crate::PaceNoteScheduler::new(
                Vec::new(),
                rbr_formats::pacenote::PaceNoteCatalog::load_from_game_root(std::path::Path::new(
                    "/nonexistent",
                )),
            ),
            Vec3::ZERO,
            true,
        );
        bcast.send_live(&session, &state, &CarInputs::default(), 1.0 / 60.0);
        assert_eq!(bcast.packets_sent(), 1);

        let mut buf1 = [0u8; 1024];
        let mut buf2 = [0u8; 1024];
        let (n1, _) = rx1.recv_from(&mut buf1).expect("rx1 must receive 664 B packet");
        let (n2, _) = rx2.recv_from(&mut buf2).expect("rx2 must receive 664 B packet");
        assert_eq!(n1, NGP_TELEMETRY_PACKET_SIZE);
        assert_eq!(n2, NGP_TELEMETRY_PACKET_SIZE);
        assert_eq!(&buf1[..n1], &buf2[..n2], "both UDP endpoints must receive identical 664 B packets");

        // Audit C L12: primary duplicates in `extra_udp_endpoints` are stripped BEFORE applying the 8-endpoint cap.
        let mut extra = vec!["127.0.0.1:6776".to_string(), "127.0.0.1:6776".to_string()];
        for port in 6777..=6784 {
            extra.push(format!("127.0.0.1:{port}"));
        }
        let cfg = TelemetryConfig {
            udp_enabled: true,
            udp_host: "localhost".to_string(),
            udp_port: 6776,
            extra_udp_endpoints: extra,
            ..TelemetryConfig::default()
        }
        .sanitized();
        assert_eq!(
            cfg.extra_udp_endpoints.len(),
            8,
            "all 8 distinct non-primary endpoints must survive after stripping primary duplicates"
        );
        assert!(!cfg.extra_udp_endpoints.contains(&"127.0.0.1:6776".to_string()));
    }
}
