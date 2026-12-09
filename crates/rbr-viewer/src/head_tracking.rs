//! Cross-platform TrackIR / OpenTrack head-tracking controller (`RBR!0x004cd610..0x004cdc33`,
//! `0x0044a728`, `0x00486d00`, `0x004852de`, `0x00485e0e`).
//!
//! Provenance: rbr_sse_non4gb:0x004cd610, rbr_sse_non4gb:0x004cd680, rbr_sse_non4gb:0x004cd6f0, rbr_sse_non4gb:0x004cd750, rbr_sse_non4gb:0x004cd870, rbr_sse_non4gb:0x004cd890, rbr_sse_non4gb:0x00486d00
//!
//! Provides:
//! 1. Exact retail `CTrackIR::PollPose` (`0x004cd750`) raw-to-radians scaling
//!    (`yaw = clamp(raw * 8.138683e-5, -1, 1) * 45°`, `pitch = clamp(raw / 8192, -1, 1) * 10°`).
//! 2. Cross-platform opt-in [`OpenTrackUdpBackend`] (non-blocking UDP on `127.0.0.1:<port>`,
//!    standard 48-byte little-endian `[x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg]: [f64; 6]`)
//!    working identically on macOS, Linux, and Windows with zero extra Cargo dependencies.
//! 3. Windows native [`windows::NpClientBackend`] dynamically loading `NPClient64.dll`/`NPClient.dll`
//!    from `HKCU\Software\NaturalPoint\NATURALPOINT\NPClient Location`, registering RBR's official
//!    Profile ID `3401` (`0x0d49`) and data mask `0x06` (`NPPitch | NPYaw`), and deduplicating by
//!    `wPFrameSignature`.

use std::net::{SocketAddr, UdpSocket};

/// Official NaturalPoint TrackIR Program Profile ID registered by retail RBR (`0x004cd890`).
#[cfg_attr(not(any(target_os = "windows", test)), allow(dead_code))]
pub const RBR_TRACKIR_PROFILE_ID: u16 = 3401; // 0x0d49

/// Retail `NP_RequestData` bitmask (`NPPitch (0x02) | NPYaw (0x04)` at `0x004cd890`).
#[cfg_attr(not(any(target_os = "windows", test)), allow(dead_code))]
pub const RBR_TRACKIR_DATA_MASK: u16 = 0x0006;

/// Retail maximum head-tracking yaw angle (`PI / 4 = 45°`, `0x004cd610`, `[0x7349e4]`).
pub const RETAIL_TRACKIR_MAX_YAW_RAD: f32 = std::f32::consts::FRAC_PI_4;
/// Retail maximum head-tracking pitch angle (`10°`, `0x004cd610`, `[0x7349e0]`).
pub const RETAIL_TRACKIR_MAX_PITCH_RAD: f32 = 0.174_532_94;

/// Default OpenTrack UDP listener port (`127.0.0.1:4242`, opt-in).
pub const DEFAULT_OPENTRACK_UDP_PORT: u16 = 4242;

/// Latest head-tracking pose in radians / meters applied to interior cockpit & bonnet cameras
/// (`RBR!0x00486d00`, `0x004852de`, `0x00485e0e`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeadPose {
    pub yaw_rad: f32,
    pub pitch_rad: f32,
    pub roll_rad: f32,
    pub translation_m: [f32; 3],
}

impl HeadPose {
    /// Clamps head pose to retail `CTrackIR` bounds (`±45°` yaw, `±10°` pitch) and sanitizes NaN.
    #[must_use]
    pub fn clamped_retail(self) -> Self {
        let san = |v: f32, lim: f32| if v.is_finite() { v.clamp(-lim, lim) } else { 0.0 };
        Self {
            yaw_rad: san(self.yaw_rad, RETAIL_TRACKIR_MAX_YAW_RAD),
            pitch_rad: san(self.pitch_rad, RETAIL_TRACKIR_MAX_PITCH_RAD),
            roll_rad: san(self.roll_rad, 0.35),
            translation_m: [
                san(self.translation_m[0], 0.25),
                san(self.translation_m[1], 0.20),
                san(self.translation_m[2], 0.25),
            ],
        }
    }

    /// Sanitizes NaN/Inf without applying TrackIR's retail `±45°`/`±10°` clamp (used by
    /// `openRBRVR` full 6-DOF head tracking).
    #[must_use]
    pub fn unclamped_vr(self) -> Self {
        let san = |v: f32| if v.is_finite() { v } else { 0.0 };
        Self {
            yaw_rad: san(self.yaw_rad),
            pitch_rad: san(self.pitch_rad),
            roll_rad: san(self.roll_rad),
            translation_m: [
                san(self.translation_m[0]),
                san(self.translation_m[1]),
                san(self.translation_m[2]),
            ],
        }
    }

    #[must_use]
    pub fn subtract(self, origin: Self) -> Self {
        let delta = glam::Vec3::new(
            self.translation_m[0] - origin.translation_m[0],
            self.translation_m[1] - origin.translation_m[1],
            self.translation_m[2] - origin.translation_m[2],
        );
        // OpenTrack uses RH `-Z` forward (`eye = cam.eye + right*tx + up*ty - fwd*tz`) while
        // `+yaw` turns right (`R_ref = R_y(-origin.yaw)` maps `-Z` to `+X`), so its inverse into
        // the recentered cockpit frame is `R_y(+origin.yaw)` (`VR-R2-M1`).
        let rotated = glam::Quat::from_rotation_y(origin.yaw_rad) * delta;
        Self {
            yaw_rad: self.yaw_rad - origin.yaw_rad,
            pitch_rad: self.pitch_rad - origin.pitch_rad,
            roll_rad: self.roll_rad - origin.roll_rad,
            translation_m: rotated.to_array(),
        }
    }

    #[must_use]
    pub fn is_nonzero(self) -> bool {
        self.yaw_rad.abs() > 1e-5
            || self.pitch_rad.abs() > 1e-5
            || self.roll_rad.abs() > 1e-5
            || self.translation_m[0].abs() > 1e-5
            || self.translation_m[1].abs() > 1e-5
            || self.translation_m[2].abs() > 1e-5
    }
}

/// Exact retail `CTrackIR::PollPose` raw-to-radians conversion (`RBR!0x004cd7b2..0x004cd840`):
/// - `yaw_rad = clamp(raw_yaw * 8.138683e-5, -1.0, 1.0) * 0.78539819` (`1/12287`, `±45°`)
/// - `pitch_rad = clamp(raw_pitch * (1.0 / 8192.0), -1.0, 1.0) * 0.17453294` (`2^-13`, `±10°`)
///
/// Provenance: rbr_sse_non4gb:0x004cd750
#[must_use]
#[cfg_attr(not(any(target_os = "windows", test)), allow(dead_code))]
pub fn scale_np_raw_yaw_pitch(raw_yaw: f32, raw_pitch: f32) -> (f32, f32) {
    let ny = if raw_yaw.is_finite() {
        (raw_yaw * 8.138_683e-5_f32).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let np = if raw_pitch.is_finite() {
        (raw_pitch * (1.0_f32 / 8192.0)).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    (ny * RETAIL_TRACKIR_MAX_YAW_RAD, np * RETAIL_TRACKIR_MAX_PITCH_RAD)
}

/// Decodes a standard 48-byte little-endian OpenTrack UDP packet
/// `[x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg]: [f64; 6]` into an unclamped VR [`HeadPose`].
#[must_use]
pub fn decode_opentrack_udp_packet_raw(buf: &[u8]) -> Option<HeadPose> {
    if buf.len() < 48 {
        return None;
    }
    let read_f64 = |off: usize| -> f64 {
        let mut arr = [0u8; 8];
        arr.copy_from_slice(&buf[off..off + 8]);
        f64::from_le_bytes(arr)
    };
    let x_cm = read_f64(0);
    let y_cm = read_f64(8);
    let z_cm = read_f64(16);
    let yaw_deg = read_f64(24);
    let pitch_deg = read_f64(32);
    let roll_deg = read_f64(40);
    if !x_cm.is_finite()
        || !y_cm.is_finite()
        || !z_cm.is_finite()
        || !yaw_deg.is_finite()
        || !pitch_deg.is_finite()
        || !roll_deg.is_finite()
    {
        return None;
    }
    Some(
        HeadPose {
            yaw_rad: (yaw_deg as f32).to_radians(),
            pitch_rad: (pitch_deg as f32).to_radians(),
            roll_rad: (roll_deg as f32).to_radians(),
            translation_m: [(x_cm * 0.01) as f32, (y_cm * 0.01) as f32, (z_cm * 0.01) as f32],
        }
        .unclamped_vr(),
    )
}

/// Decodes a standard 48-byte little-endian OpenTrack UDP packet into a retail-clamped [`HeadPose`].
#[cfg(test)]
#[must_use]
pub fn decode_opentrack_udp_packet(buf: &[u8]) -> Option<HeadPose> {
    decode_opentrack_udp_packet_raw(buf).map(HeadPose::clamped_retail)
}

/// Trait implemented by cross-platform head-tracking backends (`OpenTrackUdpBackend`,
/// Windows `NpClientBackend`, and unit-test mocks).
pub trait HeadTrackerBackend: Send {
    fn poll(&mut self) -> Option<HeadPose>;
    #[cfg_attr(not(test), allow(dead_code))]
    fn name(&self) -> &str;
}

/// Cross-platform non-blocking OpenTrack UDP head-tracking receiver (macOS / Linux / Windows).
pub struct OpenTrackUdpBackend {
    socket: UdpSocket,
    label: String,
}

impl OpenTrackUdpBackend {
    pub fn bind_localhost(port: u16) -> std::io::Result<Self> {
        let addr = SocketAddr::from(([127, 0, 0, 1], port));
        let socket = UdpSocket::bind(addr)?;
        socket.set_nonblocking(true)?;
        let bound_port = socket.local_addr().map_or(port, |a| a.port());
        Ok(Self {
            socket,
            label: format!("OpenTrack UDP 127.0.0.1:{bound_port}"),
        })
    }

    #[cfg(test)]
    pub(crate) fn local_port(&self) -> u16 {
        self.socket.local_addr().map_or(0, |a| a.port())
    }
}

impl HeadTrackerBackend for OpenTrackUdpBackend {
    fn poll(&mut self) -> Option<HeadPose> {
        let mut buf = [0u8; 64];
        let mut latest = None;
        // Drain queued datagrams so head tracking always uses the freshest sample with zero lag.
        for _ in 0..32 {
            match self.socket.recv(&mut buf) {
                Ok(n) if n >= 48 => {
                    if let Some(p) = decode_opentrack_udp_packet_raw(&buf[..n]) {
                        latest = Some(p);
                    }
                }
                Ok(_) => {}
                Err(_) => break,
            }
        }
        latest
    }

    fn name(&self) -> &str {
        &self.label
    }
}

/// Retail `TRACKIRDATA` 68-byte (`0x44`) ABI structure (`RBR!0x004cd750`: `sub esp, 0x44`).
#[cfg(any(target_os = "windows", test))]
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct TrackIrData {
    pub w_np_status: u16,
    pub w_p_frame_signature: u16,
    pub dw_np_io_data: u32,
    pub f_np_roll: f32,
    pub f_np_pitch: f32,
    pub f_np_yaw: f32,
    pub f_np_x: f32,
    pub f_np_y: f32,
    pub f_np_z: f32,
    pub f_np_raw_x: f32,
    pub f_np_raw_y: f32,
    pub f_np_raw_z: f32,
    pub f_np_delta_x: f32,
    pub f_np_delta_y: f32,
    pub f_np_delta_z: f32,
    pub f_np_smooth_x: f32,
    pub f_np_smooth_y: f32,
    pub f_np_smooth_z: f32,
}

/// Win32 sign-extended `HKEY_CURRENT_USER` (`((HKEY)(ULONG_PTR)((LONG)0x80000001))` =
/// `0xFFFF_FFFF_8000_0001` on 64-bit Windows, `0x8000_0001` on 32-bit Windows).
#[cfg(any(target_os = "windows", test))]
pub(crate) const WIN32_HKEY_CURRENT_USER: isize = 0x8000_0001u32 as i32 as isize;

#[cfg(target_os = "windows")]
mod windows {
    use std::ffi::{CString, c_char, c_void};
    use std::ptr;

    use super::{
        HeadPose, HeadTrackerBackend, RBR_TRACKIR_DATA_MASK, RBR_TRACKIR_PROFILE_ID, TrackIrData,
        WIN32_HKEY_CURRENT_USER, scale_np_raw_yaw_pitch,
    };

    const KEY_READ: u32 = 0x0002_0019;

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn LoadLibraryA(lp_lib_file_name: *const c_char) -> *mut c_void;
        fn GetProcAddress(h_module: *mut c_void, lp_proc_name: *const c_char) -> *const c_void;
        fn FreeLibrary(h_lib_module: *mut c_void) -> i32;
    }

    #[link(name = "advapi32")]
    unsafe extern "system" {
        fn RegOpenKeyExA(
            h_key: isize,
            lp_sub_key: *const c_char,
            ul_options: u32,
            sam_desired: u32,
            phk_result: *mut isize,
        ) -> i32;
        fn RegQueryValueExA(
            h_key: isize,
            lp_value_name: *const c_char,
            lp_reserved: *mut u32,
            lp_type: *mut u32,
            lp_data: *mut u8,
            lpcb_data: *mut u32,
        ) -> i32;
        fn RegCloseKey(h_key: isize) -> i32;
    }

    type FnNpRegisterWindowHandle = unsafe extern "system" fn(*mut c_void) -> i32;
    type FnNpUnregisterWindowHandle = unsafe extern "system" fn() -> i32;
    type FnNpRegisterProfileId = unsafe extern "system" fn(u16) -> i32;
    type FnNpRequestData = unsafe extern "system" fn(u16) -> i32;
    type FnNpGetData = unsafe extern "system" fn(*mut TrackIrData) -> i32;
    type FnNpStartStop = unsafe extern "system" fn() -> i32;

    /// Windows native NaturalPoint TrackIR `NPClient64.dll`/`NPClient.dll` backend (`RBR!0x004cd890`).
    pub(super) struct NpClientBackend {
        dll: *mut c_void,
        np_get_data: FnNpGetData,
        np_stop_tx: FnNpStartStop,
        np_unregister: FnNpUnregisterWindowHandle,
        last_frame_sig: u16,
    }

    // SAFETY: Exclusively owned by `HeadTrackerController` on the main viewer thread.
    unsafe impl Send for NpClientBackend {}

    fn query_npclient_dir() -> Option<String> {
        let mut hkey: isize = 0;
        let rc = unsafe {
            RegOpenKeyExA(
                WIN32_HKEY_CURRENT_USER,
                c"Software\\NaturalPoint\\NATURALPOINT\\NPClient Location".as_ptr(),
                0,
                KEY_READ,
                &mut hkey,
            )
        };
        if rc != 0 || hkey == 0 {
            return None;
        }
        let mut buf = [0u8; 512];
        let mut len = buf.len() as u32;
        let mut ty = 0u32;
        let qrc = unsafe {
            RegQueryValueExA(
                hkey,
                c"Path".as_ptr(),
                ptr::null_mut(),
                &mut ty,
                buf.as_mut_ptr(),
                &mut len,
            )
        };
        unsafe {
            RegCloseKey(hkey);
        }
        if qrc != 0 || len == 0 {
            return None;
        }
        let end = buf[..len as usize]
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(len as usize);
        std::str::from_utf8(&buf[..end]).ok().map(|s| s.to_string())
    }

    impl NpClientBackend {
        pub(super) fn probe(hwnd_raw: isize) -> Option<Self> {
            if hwnd_raw == 0 {
                return None;
            }
            let dir = query_npclient_dir()?;
            let mut dll: *mut c_void = ptr::null_mut();
            let candidates = if cfg!(target_pointer_width = "64") {
                ["NPClient64.dll", "NPClient.dll"]
            } else {
                ["NPClient.dll", "NPClient64.dll"]
            };
            for fname in candidates {
                let full = if dir.ends_with('\\') || dir.ends_with('/') {
                    format!("{dir}{fname}")
                } else {
                    format!("{dir}\\{fname}")
                };
                if let Ok(cpath) = CString::new(full) {
                    dll = unsafe { LoadLibraryA(cpath.as_ptr()) };
                    if !dll.is_null() {
                        break;
                    }
                }
            }
            if dll.is_null() {
                return None;
            }
            macro_rules! resolve {
                ($sym:literal, $ty:ty) => {{
                    let p = unsafe { GetProcAddress(dll, $sym.as_ptr()) };
                    if p.is_null() {
                        unsafe { FreeLibrary(dll) };
                        return None;
                    }
                    unsafe { std::mem::transmute::<*const c_void, $ty>(p) }
                }};
            }
            let np_reg_hwnd = resolve!(c"NP_RegisterWindowHandle", FnNpRegisterWindowHandle);
            let np_unregister =
                resolve!(c"NP_UnregisterWindowHandle", FnNpUnregisterWindowHandle);
            let np_reg_profile = resolve!(c"NP_RegisterProgramProfileID", FnNpRegisterProfileId);
            let np_req_data = resolve!(c"NP_RequestData", FnNpRequestData);
            let np_get_data = resolve!(c"NP_GetData", FnNpGetData);
            let np_start_tx = resolve!(c"NP_StartDataTransmission", FnNpStartStop);
            let np_stop_tx = resolve!(c"NP_StopDataTransmission", FnNpStartStop);

            let hwnd = hwnd_raw as *mut c_void;
            // Retail `RBR!0x004cdbec` & `0x004cdc06`: require `NP_OK == 0` from both
            // `NP_RegisterWindowHandle` and `NP_StartDataTransmission`, tearing down on failure
            // so `OpenTrackUdpBackend` fallback runs cleanly.
            let rc_reg = unsafe { np_reg_hwnd(hwnd) };
            if rc_reg != 0 {
                unsafe { FreeLibrary(dll) };
                return None;
            }
            unsafe {
                let _ = np_reg_profile(RBR_TRACKIR_PROFILE_ID);
                let _ = np_req_data(RBR_TRACKIR_DATA_MASK);
            }
            let rc_start = unsafe { np_start_tx() };
            if rc_start != 0 {
                unsafe {
                    let _ = np_stop_tx();
                    let _ = np_unregister();
                    FreeLibrary(dll);
                }
                return None;
            }
            Some(Self {
                dll,
                np_get_data,
                np_stop_tx,
                np_unregister,
                last_frame_sig: 0,
            })
        }
    }

    impl HeadTrackerBackend for NpClientBackend {
        fn poll(&mut self) -> Option<HeadPose> {
            let mut data = TrackIrData::default();
            let rc = unsafe { (self.np_get_data)(&mut data) };
            if rc != 0 || data.w_np_status != 0 || data.w_p_frame_signature == self.last_frame_sig {
                return None;
            }
            self.last_frame_sig = data.w_p_frame_signature;
            let (yaw_rad, pitch_rad) = scale_np_raw_yaw_pitch(data.f_np_yaw, data.f_np_pitch);
            Some(HeadPose {
                yaw_rad,
                pitch_rad,
                roll_rad: 0.0,
                translation_m: [0.0; 3],
            })
        }

        fn name(&self) -> &str {
            "TrackIR NPClient (Profile 3401)"
        }
    }

    impl Drop for NpClientBackend {
        fn drop(&mut self) {
            unsafe {
                let _ = (self.np_stop_tx)();
                let _ = (self.np_unregister)();
                if !self.dll.is_null() {
                    FreeLibrary(self.dll);
                }
            }
        }
    }
}

/// Retail `openRBRVR.dll` 150-frame (`0x96`) auto-recenter countdown with 50-frame multi-pulse
/// cadence (`0x10064f6d..0x10064f9d`, `0x10065075..0x1006509e`: fires on frames `50`, `100`, `150`).
#[derive(Debug, Clone, Copy, Default)]
pub struct VrAutoRecenterTimer {
    active: bool,
    elapsed_frames: u32,
}

impl VrAutoRecenterTimer {
    pub const RETAIL_FRAMES: u32 = 150;
    pub const RETAIL_PULSE_INTERVAL: u32 = 50;

    pub fn arm(&mut self) {
        self.active = true;
        self.elapsed_frames = 0;
    }

    pub fn cancel(&mut self) {
        self.active = false;
        self.elapsed_frames = 0;
    }

    /// Ticks one rendered frame; returns `true` on frames `50`, `100`, and `150`, then disarms.
    pub fn tick(&mut self) -> bool {
        if !self.active {
            return false;
        }
        self.elapsed_frames = self.elapsed_frames.saturating_add(1);
        let fire = self
            .elapsed_frames
            .is_multiple_of(Self::RETAIL_PULSE_INTERVAL);
        if self.elapsed_frames >= Self::RETAIL_FRAMES {
            self.active = false;
            self.elapsed_frames = 0;
        }
        fire
    }
}

/// Manages active head-tracking backend and latches the last valid [`HeadPose`]
/// matching retail `CCamera::OnTrackIR` (`RBR!0x00486d00`) plus unclamped VR 6-DOF recentering.
pub struct HeadTrackerController {
    backend: Option<Box<dyn HeadTrackerBackend>>,
    raw_latched_pose: HeadPose,
    reference_pose: HeadPose,
    latched_pose: HeadPose,
    enabled: bool,
    vr_udp_probed: bool,
    #[cfg_attr(not(target_os = "windows"), allow(dead_code))]
    requested_enabled: bool,
    udp_port: u16,
}

impl Default for HeadTrackerController {
    fn default() -> Self {
        Self::disabled()
    }
}

impl HeadTrackerController {
    #[must_use]
    pub const fn disabled() -> Self {
        const ZERO: HeadPose = HeadPose {
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            translation_m: [0.0; 3],
        };
        Self {
            backend: None,
            raw_latched_pose: ZERO,
            reference_pose: ZERO,
            latched_pose: ZERO,
            enabled: false,
            vr_udp_probed: false,
            requested_enabled: false,
            udp_port: DEFAULT_OPENTRACK_UDP_PORT,
        }
    }

    /// Probes head tracking using an optional owned Win32 window handle (`hwnd`).
    /// On Windows, native `NPClient` registration waits until a real non-null `HWND` is supplied
    /// via [`Self::attach_window_hwnd`] (avoiding `GetDesktopWindow()`).
    #[must_use]
    pub fn probe_if_enabled(enabled: bool, udp_port: u16) -> Self {
        Self::probe_if_enabled_with_hwnd(enabled, udp_port, None)
    }

    #[must_use]
    pub fn probe_if_enabled_with_hwnd(enabled: bool, udp_port: u16, hwnd: Option<isize>) -> Self {
        if !enabled {
            return Self::disabled();
        }
        #[cfg(target_os = "windows")]
        if let Some(h) = hwnd.filter(|&h| h != 0)
            && let Some(np) = windows::NpClientBackend::probe(h)
        {
            return Self {
                backend: Some(Box::new(np)),
                raw_latched_pose: HeadPose::default(),
                reference_pose: HeadPose::default(),
                latched_pose: HeadPose::default(),
                enabled: true,
                vr_udp_probed: true,
                requested_enabled: true,
                udp_port,
            };
        }
        #[cfg(not(target_os = "windows"))]
        let _ = hwnd;
        if let Ok(udp) = OpenTrackUdpBackend::bind_localhost(udp_port) {
            return Self {
                backend: Some(Box::new(udp)),
                raw_latched_pose: HeadPose::default(),
                reference_pose: HeadPose::default(),
                latched_pose: HeadPose::default(),
                enabled: true,
                vr_udp_probed: true,
                requested_enabled: true,
                udp_port,
            };
        }
        Self {
            backend: None,
            raw_latched_pose: HeadPose::default(),
            reference_pose: HeadPose::default(),
            latched_pose: HeadPose::default(),
            enabled: false,
            vr_udp_probed: true,
            requested_enabled: true,
            udp_port,
        }
    }

    /// Lazily binds the OpenTrack UDP listener once when VR mode is enabled at runtime (via
    /// `6: DISPLAY` or `F10`) without requiring `RBR_HEAD_TRACKING=1` at launch (`VR-L4`).
    pub fn ensure_vr_opentrack_active(&mut self, udp_port: u16) {
        if self.enabled || self.vr_udp_probed {
            return;
        }
        self.vr_udp_probed = true;
        self.udp_port = udp_port;
        if let Ok(udp) = OpenTrackUdpBackend::bind_localhost(udp_port) {
            self.backend = Some(Box::new(udp));
            self.enabled = true;
        }
    }

    /// Re-probes Windows native TrackIR (`NPClient64.dll` / `NPClient.dll`) once winit creates
    /// the real viewer `HWND` (`RBR!0x004cdbd0..0x004cdbf5`), falling back to OpenTrack UDP.
    #[cfg_attr(not(target_os = "windows"), allow(dead_code))]
    pub fn attach_window_hwnd(&mut self, hwnd: isize) {
        if !self.requested_enabled || hwnd == 0 {
            return;
        }
        #[cfg(target_os = "windows")]
        {
            if let Some(np) = windows::NpClientBackend::probe(hwnd) {
                self.backend = Some(Box::new(np));
                self.enabled = true;
            } else if self.backend.is_none()
                && let Ok(udp) = OpenTrackUdpBackend::bind_localhost(self.udp_port)
            {
                self.backend = Some(Box::new(udp));
                self.enabled = true;
            }
        }
        #[cfg(not(target_os = "windows"))]
        {
            let _ = (hwnd, self.udp_port);
        }
    }

    /// Polls active backend and updates latched pose when a new sample arrives (`0x00486d00`).
    pub fn poll(&mut self) -> HeadPose {
        if !self.enabled {
            return HeadPose::default();
        }
        if let Some(backend) = self.backend.as_mut()
            && let Some(pose) = backend.poll()
        {
            self.raw_latched_pose = pose.unclamped_vr();
            self.latched_pose = self
                .raw_latched_pose
                .subtract(self.reference_pose)
                .clamped_retail();
        }
        self.latched_pose
    }

    /// Polls active backend in unclamped VR 6-DOF mode, subtracting the recenter origin.
    pub fn poll_vr(&mut self) -> HeadPose {
        if !self.enabled {
            return HeadPose::default();
        }
        if let Some(backend) = self.backend.as_mut()
            && let Some(pose) = backend.poll()
        {
            self.raw_latched_pose = pose.unclamped_vr();
            self.latched_pose = self
                .raw_latched_pose
                .subtract(self.reference_pose)
                .clamped_retail();
        }
        self.raw_latched_pose
            .subtract(self.reference_pose)
            .unclamped_vr()
    }

    #[cfg_attr(not(test), allow(dead_code))]
    #[must_use]
    pub const fn current_pose(&self) -> HeadPose {
        if self.enabled {
            self.latched_pose
        } else {
            HeadPose {
                yaw_rad: 0.0,
                pitch_rad: 0.0,
                roll_rad: 0.0,
                translation_m: [0.0; 3],
            }
        }
    }

    /// Sets the current raw pose as the zero-reference origin (`openRBRVR` Recenter parity).
    pub fn recenter(&mut self) {
        self.reference_pose = self.raw_latched_pose;
        self.latched_pose = HeadPose::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::UdpSocket;

    #[test]
    fn stage1d_b4_trackir_0x004cd750_scaling_and_abi_constants() {
        assert_eq!(RBR_TRACKIR_PROFILE_ID, 3401);
        assert_eq!(RBR_TRACKIR_DATA_MASK, 0x0006);
        assert_eq!(std::mem::size_of::<TrackIrData>(), 68);

        let (y0, p0) = scale_np_raw_yaw_pitch(0.0, 0.0);
        assert_eq!(y0, 0.0);
        assert_eq!(p0, 0.0);

        let (ymax, pmax) = scale_np_raw_yaw_pitch(20_000.0, 16_384.0);
        assert!((ymax - RETAIL_TRACKIR_MAX_YAW_RAD).abs() < 1e-6);
        assert!((pmax - RETAIL_TRACKIR_MAX_PITCH_RAD).abs() < 1e-6);

        let (ymid, pmid) = scale_np_raw_yaw_pitch(-6143.5, -4096.0);
        assert!((ymid + RETAIL_TRACKIR_MAX_YAW_RAD * 0.5).abs() < 1e-3);
        assert!((pmid + RETAIL_TRACKIR_MAX_PITCH_RAD * 0.5).abs() < 1e-5);
    }

    #[test]
    fn stage1d_b4_opentrack_udp_48_byte_packet_roundtrip_and_clamp() {
        let mut rx = OpenTrackUdpBackend::bind_localhost(0).expect("bind ephemeral UDP");
        let port = rx.local_port();
        let tx = UdpSocket::bind("127.0.0.1:0").expect("bind sender");
        let vals: [f64; 6] = [10.0, -5.0, 8.0, 30.0, -6.0, 4.0];
        let mut pkt = [0u8; 48];
        for (i, v) in vals.iter().enumerate() {
            pkt[i * 8..(i + 1) * 8].copy_from_slice(&v.to_le_bytes());
        }
        tx.send_to(&pkt, ("127.0.0.1", port)).expect("send udp");
        // Retry briefly for loopback delivery.
        let mut pose = None;
        for _ in 0..20 {
            if let Some(p) = rx.poll() {
                pose = Some(p);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        let pose = pose.expect("expected decoded OpenTrack UDP packet");
        assert!((pose.yaw_rad - 30.0f32.to_radians()).abs() < 1e-4);
        assert!((pose.pitch_rad + 6.0f32.to_radians()).abs() < 1e-4);
        assert!((pose.translation_m[0] - 0.10).abs() < 1e-4);
        assert!(rx.name().contains("OpenTrack UDP"));

        // Retail bounds clamp extreme pitch (`60° -> 10°`) and yaw (`120° -> 45°`).
        let extreme = HeadPose {
            yaw_rad: 120.0f32.to_radians(),
            pitch_rad: -60.0f32.to_radians(),
            roll_rad: 0.0,
            translation_m: [0.0; 3],
        }
        .clamped_retail();
        assert!((extreme.yaw_rad - RETAIL_TRACKIR_MAX_YAW_RAD).abs() < 1e-5);
        assert!((extreme.pitch_rad + RETAIL_TRACKIR_MAX_PITCH_RAD).abs() < 1e-5);

        let mut ctl = HeadTrackerController::disabled();
        assert_eq!(ctl.current_pose(), HeadPose::default());
        ctl.recenter();
        assert_eq!(ctl.current_pose(), HeadPose::default());

        // Regression A-H6: Win32 `HKEY_CURRENT_USER` must sign-extend to `-2147483647`
        // (`0xFFFF_FFFF_8000_0001` on 64-bit targets, never zero-extended `0x0000_0000_8000_0001`).
        assert_eq!(WIN32_HKEY_CURRENT_USER as i64, -2_147_483_647_i64);
        #[cfg(target_pointer_width = "64")]
        assert_eq!(WIN32_HKEY_CURRENT_USER as u64, 0xFFFF_FFFF_8000_0001_u64);

        // Verify retail clamped vs VR unclamped OpenTrack decode (`120° yaw` clamps to `45°` in
        // TrackIR retail mode, preserved at `120°` in VR mode).
        let big_vals: [f64; 6] = [40.0, 25.0, -30.0, 120.0, -40.0, 35.0];
        let mut big_pkt = [0u8; 48];
        for (i, v) in big_vals.iter().enumerate() {
            big_pkt[i * 8..(i + 1) * 8].copy_from_slice(&v.to_le_bytes());
        }
        let clamped_p = decode_opentrack_udp_packet(&big_pkt).expect("clamped decode");
        let raw_p = decode_opentrack_udp_packet_raw(&big_pkt).expect("raw decode");
        assert!((clamped_p.yaw_rad - RETAIL_TRACKIR_MAX_YAW_RAD).abs() < 1e-5);
        assert!((raw_p.yaw_rad - 120.0f32.to_radians()).abs() < 1e-4);
        assert!((raw_p.translation_m[0] - 0.40).abs() < 1e-4);

        // `HeadPose::subtract` rotates translation delta by `+origin.yaw_rad` (`VR-R2-M1`):
        // in OpenTrack RH (`-Z` forward, `+X` right), recentering turned `+90°` RIGHT points nose
        // along `+X` and right shoulder along `+Z`. Moving `+0.20 m` along `+X` (leaning forward)
        // yields `rel.translation_m = [0, 0, -0.20]` (`-fwd * (-0.20) = +0.20 * fwd`), and moving
        // `+0.20 m` along `+Z` (leaning right) yields `[+0.20, 0, 0]` (`+right * 0.20`).
        let origin = HeadPose {
            yaw_rad: std::f32::consts::FRAC_PI_2,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            translation_m: [0.1, 0.0, 0.0],
        };
        let lean_fwd = HeadPose {
            yaw_rad: std::f32::consts::FRAC_PI_2,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            translation_m: [0.3, 0.05, 0.0],
        };
        let rel_fwd = lean_fwd.subtract(origin);
        assert!(rel_fwd.translation_m[0].abs() < 1e-5, "expected 0 lateral, got {:?}", rel_fwd.translation_m);
        assert!((rel_fwd.translation_m[1] - 0.05).abs() < 1e-5);
        assert!((rel_fwd.translation_m[2] + 0.20).abs() < 1e-5, "expected -0.20 RH z (forward), got {:?}", rel_fwd.translation_m);

        let lean_right = HeadPose {
            yaw_rad: std::f32::consts::FRAC_PI_2,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            translation_m: [0.1, 0.0, 0.2],
        };
        let rel_right = lean_right.subtract(origin);
        assert!((rel_right.translation_m[0] - 0.20).abs() < 1e-5, "expected +0.20 right, got {:?}", rel_right.translation_m);
        assert!(rel_right.translation_m[2].abs() < 1e-5, "expected 0 z, got {:?}", rel_right.translation_m);

        // `VrAutoRecenterTimer` fires at retail frames 50, 100, and 150 (`VR-M6`).
        let mut timer = VrAutoRecenterTimer::default();
        timer.arm();
        let mut fired = Vec::new();
        for frame in 1..=200 {
            if timer.tick() {
                fired.push(frame);
            }
        }
        assert_eq!(fired, vec![50, 100, 150]);
    }
}
