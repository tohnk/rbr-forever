//! Signed constant-force steering-wheel Force Feedback backend (`RBR!0x004c8c60..0x004c8e31`
//! effect creation; live torque streaming `RBR!0x004c6b40`, `NGP.dll!0x100646b0`,
//! `NGP.dll!0x1003c410`, `NGP.dll!0x1008ddc0`; upstream torque producers `RBR!0x004e76c0` and
//! `NGP.dll!0x1003f640` live in `rbr-physics/src/vehicle.rs`; `RR-3`).
//!
//! Provenance: rbr_sse_non4gb:0x004c8c60, rbr_sse_non4gb:0x004c6b40, ngp_dll:0x100646b0, ngp_dll:0x1003c410, ngp_dll:0x1008ddc0
//!
//! Retail RBR drives force-feedback steering wheels through a single persistent signed
//! `GUID_ConstantForce` (`DICONSTANTFORCE::lMagnitude` in `-10_000..=+10_000`) updated at high
//! cadence rather than unsigned gamepad vibration motors. `gilrs` 0.11 only exposes
//! `BaseEffectType::{Weak, Strong}` (unsigned rumble), so this module provides:
//!
//! 1. Pure signed constant-force scaling & wire encoders (`[-10_000, +10_000]` DirectInput /
//!    Apple `ForceFeedback.framework`, `[-32_767, +32_767]` Linux `evdev` `FF_CONSTANT`, and
//!    USB HID PID 1.01 Set Constant Force packets).
//! 2. A lock-free [`ConstantForceController`] honoring `[NGP] ffbRate` (`0` = synchronous no-thread
//!    delivery, `1..=1000 Hz` async worker, default `1000 Hz`) streaming signed torque directly to
//!    a connected [`ConstantForceBackend`], while silencing immediately on pause, menu open, focus
//!    loss, or shutdown.
//! 3. Native OS constant-force wheel probes (`ForceFeedback.framework` on macOS via `dlopen`,
//!    `/dev/input/event*` `EVIOCSFF` `FF_CONSTANT` on Linux), cleanly returning disconnected when
//!    no constant-force steering wheel is attached so gamepads fall back to `gilrs` rumble.

use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

/// DirectInput / Apple `ForceFeedback.framework` full-scale signed constant-force magnitude
/// (`DI_FFNOMINALMAX` / `FF_FFNOMINALMAX`, `RBR!0x004c8c60`).
pub const DI_FF_NOMINALMAX: i32 = 10_000;

/// Default constant-force streaming cadence (Hz), matching retail `[NGP] ffbRate` (`1000 Hz`,
/// `NGP.dll!0x1008ddc0`).
pub const DEFAULT_FFB_RATE_HZ: u32 = 1_000;
/// Minimum allowed non-zero async constant-force update rate (Hz; `0` disables the background
/// thread for synchronous delivery, `NGP.dll!0x1008ddc0`, `0x10099705`, `0x10099817`).
pub const MIN_FFB_RATE_HZ: u32 = 1;
/// Maximum allowed constant-force update rate (Hz, `NGP.dll!0x1008ddc0`).
pub const MAX_FFB_RATE_HZ: u32 = 1_000;

/// Converts normalized signed steering FFB output (`-1.0..=+1.0`) to a signed DirectInput /
/// `ForceFeedback.framework` constant-force magnitude in `-10_000..=+10_000`.
///
/// Strictly preserves torque polarity (sign) and maps non-finite inputs safely to `0`.
#[cfg_attr(not(test), allow(dead_code))]
#[must_use]
pub fn compute_constant_force_magnitude(ffb_output: f32) -> i32 {
    if !ffb_output.is_finite() {
        return 0;
    }
    (ffb_output.clamp(-1.0, 1.0) * DI_FF_NOMINALMAX as f32)
        .round()
        .clamp(-DI_FF_NOMINALMAX as f32, DI_FF_NOMINALMAX as f32) as i32
}

/// Converts signed DirectInput magnitude (`-10_000..=+10_000`) to Linux `evdev`
/// `ff_constant_effect.level` (`-32_767..=+32_767`), preserving sign.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
#[must_use]
pub fn compute_linux_ff_level(di_magnitude: i32) -> i16 {
    let clamped = di_magnitude.clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX) as i64;
    ((clamped * 32_767) / i64::from(DI_FF_NOMINALMAX)) as i16
}

/// Retail 3-stage Force Feedback test phase (`RBR!0x004c5c30` / `0x004c5de0` / `0x004c5e30` / `0x004c5e70`).
///
/// Provenance: rbr_sse_non4gb:0x004c5c30, rbr_sse_non4gb:0x004c5de0, rbr_sse_non4gb:0x004c5e30, rbr_sse_non4gb:0x004c5e70
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FfbTestStage {
    #[default]
    Idle,
    /// `0.0..2.0 s`: constant signed force `-1.0` (`FFTEST_LEFT`).
    Left,
    /// `2.0..4.0 s`: constant signed force `+1.0` (`FFTEST_RIGHT`).
    Right,
    /// `4.0..6.0 s`: centering spring proportional to `-steer_norm` (`FFTEST_CENTER`).
    Center,
}

impl FfbTestStage {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::Left => "STAGE 1/3: LEFT (-100%)",
            Self::Right => "STAGE 2/3: RIGHT (+100%)",
            Self::Center => "STAGE 3/3: CENTER SPRING",
        }
    }
}

/// Retail 6-second 3-stage Force Feedback diagnostic sequence (`FF_TEST` -> `0x004c5de0`):
/// - `0..2 s`: `-1.0` full left constant force (`FFTEST_LEFT`)
/// - `2..4 s`: `+1.0` full right constant force (`FFTEST_RIGHT`)
/// - `4..6 s`: centering spring `-steer_norm` respecting `DIRECTION` polarity (`FFTEST_CENTER`)
/// - `>= 6 s`: commands `0` and returns to [`FfbTestStage::Idle`]
#[derive(Debug, Clone, Copy, Default)]
pub struct FfbTestSequence {
    elapsed_s: f32,
    active: bool,
}

impl FfbTestSequence {
    pub const STAGE_DURATION_S: f32 = 2.0;
    pub const TOTAL_DURATION_S: f32 = 6.0;

    pub fn start(&mut self) {
        self.elapsed_s = 0.0;
        self.active = true;
    }

    pub fn stop(&mut self) {
        self.elapsed_s = 0.0;
        self.active = false;
    }

    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[must_use]
    pub fn stage(&self) -> FfbTestStage {
        if !self.active {
            return FfbTestStage::Idle;
        }
        if self.elapsed_s < Self::STAGE_DURATION_S {
            FfbTestStage::Left
        } else if self.elapsed_s < Self::STAGE_DURATION_S * 2.0 {
            FfbTestStage::Right
        } else if self.elapsed_s < Self::TOTAL_DURATION_S {
            FfbTestStage::Center
        } else {
            FfbTestStage::Idle
        }
    }

    /// Advances the 3-stage FFB test sequence by `dt_s` and returns `Some((norm_force, di_mag))`
    /// while active, or `None` once finished/idle.
    pub fn step(
        &mut self,
        dt_s: f32,
        steer_norm: f32,
        ffb: &rbr_physics::FfbSettings,
    ) -> Option<(f32, i32)> {
        if !self.active {
            return None;
        }
        let dt = if dt_s.is_finite() { dt_s.clamp(0.0, 0.25) } else { 0.0 };
        let stage = self.stage();
        self.elapsed_s += dt;
        if stage == FfbTestStage::Idle {
            self.stop();
            return None;
        }
        // Exact retail `RBR!0x004c5de0`, `0x005407b2`, `0x004c5f90` (`A6-O3-3`): `FF_TEST`
        // diagnostic pulses run even when `FRCFEEDBK = OFF` (`!ffb.enabled`), still honoring
        // `ffb.gain` (`[0x1660ed8]`) and `ffb.invert` (`[0x1660edc]`).
        let gain = if ffb.gain.is_finite() {
            ffb.gain.clamp(0.0, 1.5)
        } else {
            1.0
        };
        let polarity = if ffb.invert { -1.0 } else { 1.0 };
        let steer = if steer_norm.is_finite() {
            steer_norm.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let raw_force = match stage {
            FfbTestStage::Left => -gain * polarity,
            FfbTestStage::Right => gain * polarity,
            // Exact retail `RBR!0x004c5c9c` + `0x004c5fc8` (`A6-O6-4`, `STAGE-B-S6-20`):
            // Stage 3 (`FFTEST_CENTER`) negates steering inside `0x004c5c30` when `DIRECTION = INVERSE`
            // (`0x01660edc == 0`) AND `0x004c5f90` negates the force a second time before `SetParameters`,
            // canceling `INVERSE` for Stage 3 (`-steer * gain` regardless of `ffb.invert`).
            FfbTestStage::Center => -steer * gain,
            FfbTestStage::Idle => 0.0,
        };
        let norm = raw_force.clamp(-1.0, 1.0);
        let di_mag = compute_constant_force_magnitude(norm);
        if self.elapsed_s >= Self::TOTAL_DURATION_S {
            self.stop();
            return None;
        }
        Some((norm, di_mag))
    }
}

/// Encodes a USB HID PID 1.01 Set Constant Force output report (Report ID `0x05`,
/// Effect Block Index `1`, signed 16-bit little-endian magnitude in `-10_000..=+10_000`).
#[allow(dead_code)]
#[must_use]
pub fn encode_hid_pid_constant_force(di_magnitude: i32) -> [u8; 4] {
    let mag = di_magnitude.clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX) as i16;
    let [lo, hi] = mag.to_le_bytes();
    [0x05, 0x01, lo, hi]
}

/// Retail `CFFBController` impact jolt & rumble timer state (`RBR!0x00491480` + 2 NGP mass-scaled
/// `data_patch`es, `0x00491520` `OnTyreNoise`, `0x004918c0` jolt emit, `0x00491930` rumble tick).
///
/// Provenance: rbr_sse_non4gb:0x00491480, rbr_sse_non4gb:0x00491520, rbr_sse_non4gb:0x004918c0, rbr_sse_non4gb:0x00491930
#[derive(Debug, Clone, Copy, Default)]
pub struct ImpactFfbState {
    /// Gamepad rumble hold timer (`[ecx+0x38]`, seconds).
    pub rumble_timer_s: f32,
    /// Pending one-frame heavy wheel impact jolt (`[ecx+0x70]`, `0.0..=1.0`), cleared on consume.
    pub heavy_jolt: f32,
    /// Cooldown preventing consecutive heavy wheel jolts (`[ecx+0x74]`, `0.5 s` after trigger).
    pub jolt_cooldown_s: f32,
}

impl ImpactFfbState {
    /// Retail `CFFBController::OnCarDamage` (`rbr_sse_non4gb:0x00491480`) with NGP 7.5 car-mass
    /// scaling (`NGP!0x10041489..b4`: `mass_scale = car_mass_kg * 0.000714`):
    /// - `impulse > 800 * mass_scale`: sets `rumble_timer_s = max(rumble_timer_s, clamp(impulse * 1e-4, 0.2, 0.7))`.
    /// - `impulse > 4000 * mass_scale && jolt_cooldown_s <= 0.0`: sets
    ///   `heavy_jolt = clamp((impulse - 4000 * mass_scale) / 7000.0, 0.0, 1.0)` and `jolt_cooldown_s = 0.5`.
    pub fn on_car_damage(&mut self, impulse_ns: f32, car_mass_kg: f32) {
        if !impulse_ns.is_finite() || impulse_ns <= 0.0 {
            return;
        }
        let safe_mass = if car_mass_kg.is_finite() && car_mass_kg > 100.0 {
            car_mass_kg
        } else {
            1400.0
        };
        let mass_scale = (safe_mass * 0.000_714).max(0.25);
        let rumble_thresh = 800.0 * mass_scale;
        if impulse_ns > rumble_thresh {
            let dur = (impulse_ns * 1.0e-4).clamp(0.2, 0.7);
            if dur > self.rumble_timer_s {
                self.rumble_timer_s = dur;
            }
        }
        let jolt_thresh = 4000.0 * mass_scale;
        if impulse_ns > jolt_thresh && self.jolt_cooldown_s <= 0.0 {
            self.heavy_jolt = ((impulse_ns - jolt_thresh) / 7000.0).clamp(0.0, 1.0);
            self.jolt_cooldown_s = 0.5;
        }
    }

    /// Retail `CFFBController::OnTyreNoise` (`rbr_sse_non4gb:0x00491520`): front wheels
    /// (`wheel_idx < 2`) with bump metric `> 2.5` raise `rumble_timer_s` to at least `0.3 s`.
    pub fn on_tyre_bump(&mut self, wheel_idx: usize, bump_metric: f32) {
        if wheel_idx < 2 && bump_metric.is_finite() && bump_metric > 2.5 && 0.3 > self.rumble_timer_s
        {
            self.rumble_timer_s = 0.3;
        }
    }

    /// Advances one frame (`RBR!0x004918c0` + `0x00491930`): consumes and clears `heavy_jolt`,
    /// decays `rumble_timer_s` & `jolt_cooldown_s`, and returns `(wheel_jolt_01, rumble_hold_gain)`.
    pub fn step(&mut self, dt_s: f32) -> (f32, f32) {
        let dt = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.25)
        } else {
            0.0
        };
        let jolt = self.heavy_jolt;
        self.heavy_jolt = 0.0;
        let rumble_gain = if self.rumble_timer_s > 0.0 {
            self.rumble_timer_s = (self.rumble_timer_s - dt).max(0.0);
            0.5
        } else {
            0.0
        };
        if self.jolt_cooldown_s > 0.0 {
            self.jolt_cooldown_s = (self.jolt_cooldown_s - dt).max(0.0);
        }
        (jolt, rumble_gain)
    }

    /// Clears all pending rumble timers and impact jolts (called on stop/pause/reset).
    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Trait implemented by native constant-force wheel backends (and mock drivers in unit tests).
pub trait ConstantForceBackend: Send {
    /// Human-readable hardware device name.
    fn device_name(&self) -> &str;

    /// Commands a signed constant-force level in `-10_000..=+10_000`.
    /// Returns `false` if the device was disconnected or errored irrecoverably.
    fn set_constant_force(&mut self, di_magnitude: i32) -> bool;

    /// Immediately silences / stops constant-force output (called on pause, focus loss, exit).
    fn stop(&mut self);

    /// Configures hardware autocenter spring (`RBR!0x004cb6f0`, `FF_AUTOCENTER` / `FFPROP_AUTOCENTER`).
    fn set_autocenter(&mut self, _enabled: bool) {}
}

struct BackendDriverState {
    backend: Box<dyn ConstantForceBackend>,
    was_active: bool,
    last_sent: i32,
}

impl BackendDriverState {
    fn sync_from_shared(&mut self, shared: &ConstantForceShared) -> bool {
        let active = shared.active.load(Ordering::Acquire);
        if active {
            let mag = shared
                .target_mag
                .load(Ordering::Relaxed)
                .clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX);
            if !self.was_active || mag != self.last_sent {
                if !self.backend.set_constant_force(mag) {
                    self.backend.stop();
                    shared.connected.store(false, Ordering::Release);
                    self.was_active = false;
                    self.last_sent = 0;
                    return false;
                }
                self.last_sent = mag;
                self.was_active = true;
                shared.updates_sent.fetch_add(1, Ordering::Relaxed);
            }
        } else if self.was_active {
            let _ = self.backend.set_constant_force(0);
            self.backend.stop();
            self.was_active = false;
            self.last_sent = 0;
        }
        true
    }

    fn shutdown_stop(&mut self) {
        let _ = self.backend.set_constant_force(0);
        self.backend.stop();
        self.was_active = false;
        self.last_sent = 0;
    }
}

struct ConstantForceShared {
    target_mag: AtomicI32,
    active: AtomicBool,
    rate_hz: AtomicU32,
    shutdown: AtomicBool,
    connected: AtomicBool,
    updates_sent: AtomicU64,
    wake_lock: Mutex<()>,
    wake_cv: Condvar,
}

/// Lock-free high-cadence controller for a connected directional constant-force steering wheel.
///
/// Honors retail `[NGP] ffbRate` (`NGP.dll!0x1008ddc0`, `0x10099390`, `0x10099705`, `0x10099817`):
/// - `0 Hz`: disables the background thread and drives the backend synchronously on the caller thread.
/// - `1..=1000 Hz`: streams signed torque on a dedicated worker with period `1_000_000 / hz` us.
/// - When no constant-force wheel is attached, no background thread is spawned (`is_connected() ==
///   false`) and callers cleanly fall back to `gilrs` rumble for gamepads.
pub struct ConstantForceController {
    shared: Arc<ConstantForceShared>,
    backend: Option<Arc<Mutex<BackendDriverState>>>,
    device_name: Option<String>,
    worker: Option<JoinHandle<()>>,
}

impl ConstantForceController {
    /// Creates an inert controller with no attached constant-force hardware (gamepad fallback mode).
    #[must_use]
    pub fn disconnected() -> Self {
        Self {
            shared: Arc::new(ConstantForceShared {
                target_mag: AtomicI32::new(0),
                active: AtomicBool::new(false),
                rate_hz: AtomicU32::new(DEFAULT_FFB_RATE_HZ),
                shutdown: AtomicBool::new(false),
                connected: AtomicBool::new(false),
                updates_sent: AtomicU64::new(0),
                wake_lock: Mutex::new(()),
                wake_cv: Condvar::new(),
            }),
            backend: None,
            device_name: None,
            worker: None,
        }
    }

    /// Probes the host OS for an attached constant-force steering wheel and starts streaming at
    /// `rate_hz` (`0` = synchronous / no thread, `1..=1000 Hz` = async worker) if one is present.
    #[must_use]
    pub fn probe_native(rate_hz: u32) -> Self {
        Self::probe_native_with_hwnd_and_name(rate_hz, None, None)
    }

    /// Probes the host OS using an explicit native window handle (`HWND` on Windows) so
    /// DirectInput8 `DISCL_EXCLUSIVE` attaches to the viewer's own window instead of
    /// `GetDesktopWindow()` (`RBR!0x004ccadb..0x004ccaec`), preferring a constant-force device
    /// matching `preferred_name` when multiple FF-capable devices are present (e.g. Linux evdev
    /// wheel + controller).
    #[must_use]
    pub fn probe_native_with_hwnd_and_name(
        rate_hz: u32,
        hwnd: Option<isize>,
        preferred_name: Option<&str>,
    ) -> Self {
        match probe_os_backend(hwnd, preferred_name) {
            Some(backend) => Self::with_backend(backend, rate_hz),
            None => Self::disconnected(),
        }
    }

    /// Attaches an explicit [`ConstantForceBackend`] (native or test mock).
    ///
    /// When `rate_hz == 0` (`NGP.dll!0x10099390`/`0x10099705`), no worker thread is spawned and
    /// constant-force commands execute synchronously inside [`Self::set_target_magnitude`] and
    /// [`Self::stop`]. For `rate_hz >= 1` (clamped to `1..=1000 Hz`), spawns the streaming worker.
    #[must_use]
    pub fn with_backend(backend: Box<dyn ConstantForceBackend>, rate_hz: u32) -> Self {
        let clamped_hz = rate_hz.min(MAX_FFB_RATE_HZ);
        let device_name = backend.device_name().to_string();
        let shared = Arc::new(ConstantForceShared {
            target_mag: AtomicI32::new(0),
            active: AtomicBool::new(false),
            rate_hz: AtomicU32::new(clamped_hz),
            shutdown: AtomicBool::new(false),
            connected: AtomicBool::new(true),
            updates_sent: AtomicU64::new(0),
            wake_lock: Mutex::new(()),
            wake_cv: Condvar::new(),
        });
        let backend_arc = Arc::new(Mutex::new(BackendDriverState {
            backend,
            was_active: false,
            last_sent: i32::MIN,
        }));

        if clamped_hz == 0 {
            return Self {
                shared,
                backend: Some(backend_arc),
                device_name: Some(device_name),
                worker: None,
            };
        }

        let worker_shared = Arc::clone(&shared);
        let worker_backend = Arc::clone(&backend_arc);
        let worker = thread::Builder::new()
            .name("rbr-ffb-constant-force".to_string())
            .spawn(move || {
                while !worker_shared.shutdown.load(Ordering::Acquire) {
                    let hz = worker_shared
                        .rate_hz
                        .load(Ordering::Relaxed)
                        .min(MAX_FFB_RATE_HZ);
                    if hz == 0 {
                        // Switched to synchronous mode (`[NGP] ffbRate = 0`): park cleanly until
                        // shutdown or a non-zero rate update.
                        if let Ok(guard) = worker_shared.wake_lock.lock() {
                            drop(worker_shared.wake_cv.wait(guard));
                        }
                        continue;
                    }
                    let keep_going = match worker_backend.lock() {
                        Ok(mut drv) => drv.sync_from_shared(&worker_shared),
                        Err(_) => false,
                    };
                    if !keep_going {
                        break;
                    }
                    let clamped_async_hz = hz.clamp(MIN_FFB_RATE_HZ, MAX_FFB_RATE_HZ);
                    let period_us = (1_000_000u64 / u64::from(clamped_async_hz)).max(1);
                    if let Ok(guard) = worker_shared.wake_lock.lock() {
                        drop(
                            worker_shared
                                .wake_cv
                                .wait_timeout(guard, Duration::from_micros(period_us)),
                        );
                    }
                }
                if let Ok(mut drv) = worker_backend.lock() {
                    drv.shutdown_stop();
                }
            })
            .ok();

        let connected = worker.is_some();
        shared.connected.store(connected, Ordering::Release);
        Self {
            shared,
            backend: connected.then_some(backend_arc),
            device_name: connected.then_some(device_name),
            worker,
        }
    }

    /// Returns `true` when a constant-force steering wheel backend is live and streaming.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        self.shared.connected.load(Ordering::Acquire)
    }

    /// Name of the connected constant-force wheel, if any.
    #[must_use]
    pub fn device_name(&self) -> Option<&str> {
        if self.is_connected() {
            self.device_name.as_deref()
        } else {
            None
        }
    }

    /// Active update cadence in Hz (`0` = synchronous/no worker thread, `1..=1000` = async Hz).
    #[must_use]
    pub fn rate_hz(&self) -> u32 {
        self.shared.rate_hz.load(Ordering::Relaxed)
    }

    /// Updates the constant-force streaming cadence (Hz), clamped to `0..=1000` (`0` = sync mode).
    pub fn set_rate_hz(&self, rate_hz: u32) {
        self.shared
            .rate_hz
            .store(rate_hz.min(MAX_FFB_RATE_HZ), Ordering::Relaxed);
        self.shared.wake_cv.notify_all();
    }

    fn is_synchronous_delivery(&self) -> bool {
        self.worker.is_none() || self.shared.rate_hz.load(Ordering::Relaxed) == 0
    }

    /// Publishes a new signed constant-force target (`-10_000..=+10_000`) with zero throttling.
    pub fn set_target_magnitude(&self, di_magnitude: i32) {
        let clamped = di_magnitude.clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX);
        self.shared.target_mag.store(clamped, Ordering::Relaxed);
        self.shared.active.store(true, Ordering::Release);
        if self.is_synchronous_delivery()
            && self.is_connected()
            && let Some(backend) = &self.backend
            && let Ok(mut drv) = backend.lock()
        {
            let _ = drv.sync_from_shared(&self.shared);
        }
    }

    /// Immediately zeroes target torque and instructs the backend/worker to stop constant-force output.
    pub fn stop(&self) {
        self.shared.target_mag.store(0, Ordering::Relaxed);
        self.shared.active.store(false, Ordering::Release);
        // Wake async worker immediately so low-Hz `[NGP] ffbRate` stops torque without waiting
        // out the full sleep period (`AX5-4`).
        self.shared.wake_cv.notify_all();
        if self.is_synchronous_delivery()
            && let Some(backend) = &self.backend
            && let Ok(mut drv) = backend.lock()
        {
            let _ = drv.sync_from_shared(&self.shared);
        }
    }

    /// Applies retail `FF_AUTOCENTER` (`RBR!0x004cb6f0` -> `DIPROP_AUTOCENTER` / `FFPROP_AUTOCENTER`
    /// / Linux `FF_AUTOCENTER`) to the connected constant-force wheel backend, if present.
    pub fn set_autocenter(&self, enabled: bool) {
        if let Some(backend) = &self.backend
            && let Ok(mut drv) = backend.lock()
        {
            drv.backend.set_autocenter(enabled);
        }
    }

    /// Most recently published signed constant-force magnitude (`-10_000..=+10_000`).
    #[cfg(test)]
    #[must_use]
    pub fn last_commanded_magnitude(&self) -> i32 {
        if self.shared.active.load(Ordering::Acquire) {
            self.shared.target_mag.load(Ordering::Relaxed)
        } else {
            0
        }
    }

    /// Total signed constant-force updates delivered to the backend.
    #[cfg(test)]
    #[must_use]
    pub fn updates_sent(&self) -> u64 {
        self.shared.updates_sent.load(Ordering::Relaxed)
    }
}

impl Drop for ConstantForceController {
    fn drop(&mut self) {
        self.shared.target_mag.store(0, Ordering::Relaxed);
        self.shared.active.store(false, Ordering::Release);
        self.shared.shutdown.store(true, Ordering::Release);
        self.shared.wake_cv.notify_all();
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        } else if let Some(backend) = &self.backend
            && let Ok(mut drv) = backend.lock()
        {
            drv.shutdown_stop();
        }
    }
}

/// Ranks an FFB hardware device name against an optional preferred steering device name
/// (`sim_rig.steer.device`, `A6-O1-1`, `A6-O1-9`): `3` = exact case-insensitive match, `2` = substring
/// match, `1` = fallback / no preference, `0` = empty.
#[must_use]
pub(crate) fn rank_ffb_device_match(device_name: &str, preferred_name: Option<&str>) -> u8 {
    let dev = device_name.trim().to_ascii_lowercase();
    if dev.is_empty() {
        return 0;
    }
    let Some(pref_raw) = preferred_name else {
        return 1;
    };
    let pref = pref_raw.trim().to_ascii_lowercase();
    if pref.is_empty() {
        return 1;
    }
    if dev == pref {
        3
    } else if dev.contains(&pref) || pref.contains(&dev) {
        2
    } else {
        1
    }
}

#[cfg(target_os = "macos")]
fn probe_os_backend(
    _hwnd: Option<isize>,
    preferred_name: Option<&str>,
) -> Option<Box<dyn ConstantForceBackend>> {
    macos::MacOsForceFeedbackBackend::probe(preferred_name)
        .map(|b| Box::new(b) as Box<dyn ConstantForceBackend>)
}

#[cfg(target_os = "linux")]
fn probe_os_backend(
    _hwnd: Option<isize>,
    preferred_name: Option<&str>,
) -> Option<Box<dyn ConstantForceBackend>> {
    linux::LinuxEvdevConstantForce::probe(preferred_name)
        .map(|b| Box::new(b) as Box<dyn ConstantForceBackend>)
}

#[cfg(target_os = "windows")]
fn probe_os_backend(
    hwnd: Option<isize>,
    preferred_name: Option<&str>,
) -> Option<Box<dyn ConstantForceBackend>> {
    let hwnd = hwnd.filter(|&h| h != 0)?;
    windows::WindowsDirectInputBackend::probe(hwnd, preferred_name)
        .map(|b| Box::new(b) as Box<dyn ConstantForceBackend>)
}

#[cfg(not(any(target_os = "macos", target_os = "linux", target_os = "windows")))]
fn probe_os_backend(
    _hwnd: Option<isize>,
    _preferred_name: Option<&str>,
) -> Option<Box<dyn ConstantForceBackend>> {
    None
}

/// Cross-platform DirectInput8 ABI layout & constants verified against `RichardBurnsRally_SSE.exe`
/// (`RBR!0x004c6b40`, `0x004c6c00`, `0x004c6e20`, `0x004c8c60`, `0x004cb6f0`, `0x00766610`).
#[cfg(any(target_os = "windows", test))]
#[cfg_attr(not(target_os = "windows"), allow(dead_code))]
mod dinput_abi {
    use std::ffi::c_void;

    #[repr(C)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub(super) struct DiGuid {
        pub data1: u32,
        pub data2: u16,
        pub data3: u16,
        pub data4: [u8; 8],
    }

    /// `IID_IDirectInput8W = {BF798031-483A-4DA2-AA99-5D64ED369700}`.
    pub(super) const IID_IDIRECTINPUT8W: DiGuid = DiGuid {
        data1: 0xBF79_8031,
        data2: 0x483A,
        data3: 0x4DA2,
        data4: [0xAA, 0x99, 0x5D, 0x64, 0xED, 0x36, 0x97, 0x00],
    };

    /// `GUID_ConstantForce = {13541C20-8E33-11D0-9AD0-00A0C9A06E35}` (`RBR!0x00766610`).
    pub(super) const GUID_CONSTANT_FORCE: DiGuid = DiGuid {
        data1: 0x1354_1C20,
        data2: 0x8E33,
        data3: 0x11D0,
        data4: [0x9A, 0xD0, 0x00, 0xA0, 0xC9, 0xA0, 0x6E, 0x35],
    };

    /// `GUID_XAxis = {A36D02E0-C9F3-11CF-BFC7-444553540000}`.
    pub(super) const GUID_XAXIS: DiGuid = DiGuid {
        data1: 0xA36D_02E0,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };

    pub(super) const DIRECTINPUT_VERSION: u32 = 0x0800;
    pub(super) const DI8DEVCLASS_GAMECTRL: u32 = 4;
    pub(super) const DIEDFL_ATTACHEDONLY_FF: u32 = 0x0101;
    pub(super) const DIDFT_AXIS_FFACTUATOR: u32 = 0x0100_0003;
    pub(super) const DIPROP_AUTOCENTER_ID: usize = 9;
    pub(super) const DIPH_DEVICE: u32 = 0;
    pub(super) const DISCL_EXCLUSIVE_BACKGROUND: u32 = 0x0000_0009;
    pub(super) const DISCL_EXCLUSIVE_FOREGROUND: u32 = 0x0000_0005;
    pub(super) const DIEFF_OBJECTIDS_CARTESIAN: u32 = 0x0000_0011;
    pub(super) const DIEP_DIRECTION: u32 = 0x0000_0040;
    pub(super) const DIEP_TYPESPECIFICPARAMS: u32 = 0x0000_0100;
    pub(super) const DIEP_START: u32 = 0x2000_0000;
    pub(super) const DIEP_NORESTART: u32 = 0x4000_0000;
    pub(super) const DIEP_RETAIL_SET_START: u32 =
        DIEP_DIRECTION | DIEP_TYPESPECIFICPARAMS | DIEP_START; // 0x2000_0140 (`0x004c6b92`)
    pub(super) const DIERR_INPUTLOST: i32 = 0x8007_001Eu32 as i32;
    pub(super) const DIERR_NOTACQUIRED: i32 = 0x8007_000Cu32 as i32;
    pub(super) const DI_INFINITE: u32 = 0xFFFF_FFFF;
    pub(super) const DIEB_NOTRIGGER: u32 = 0xFFFF_FFFF;

    #[repr(C)]
    #[derive(Debug, Clone, Copy)]
    pub(super) struct DiPropHeader {
        pub dw_size: u32,
        pub dw_header_size: u32,
        pub dw_obj: u32,
        pub dw_how: u32,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy)]
    pub(super) struct DiPropDword {
        pub diph: DiPropHeader,
        pub dw_data: u32,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy)]
    pub(super) struct DiConstantForce {
        pub l_magnitude: i32,
    }

    #[repr(C)]
    pub(super) struct DiEffect {
        pub dw_size: u32,
        pub dw_flags: u32,
        pub dw_duration: u32,
        pub dw_sample_period: u32,
        pub dw_gain: u32,
        pub dw_trigger_button: u32,
        pub dw_trigger_repeat_interval: u32,
        pub c_axes: u32,
        pub rgdw_axes: *mut u32,
        pub rgl_direction: *mut i32,
        pub lp_envelope: *mut c_void,
        pub cb_type_specific_params: u32,
        pub lpv_type_specific_params: *mut c_void,
        pub dw_start_delay: u32,
    }

    #[repr(C)]
    pub(super) struct DiObjectDataFormat {
        pub pguid: *const DiGuid,
        pub dw_ofs: u32,
        pub dw_type: u32,
        pub dw_flags: u32,
    }

    #[repr(C)]
    pub(super) struct DiDataFormat {
        pub dw_size: u32,
        pub dw_obj_size: u32,
        pub dw_flags: u32,
        pub dw_data_size: u32,
        pub dw_num_objs: u32,
        pub rgodf: *const DiObjectDataFormat,
    }

    #[repr(C)]
    pub(super) struct DiDeviceInstanceW {
        pub dw_size: u32,
        pub guid_instance: DiGuid,
        pub guid_product: DiGuid,
        pub dw_dev_type: u32,
        pub tsz_instance_name: [u16; 260],
        pub tsz_product_name: [u16; 260],
        pub guid_ff_driver: DiGuid,
        pub w_usage_page: u16,
        pub w_usage: u16,
    }

    #[repr(C)]
    pub(super) struct DiDeviceObjectInstanceW {
        pub dw_size: u32,
        pub guid_type: DiGuid,
        pub dw_ofs: u32,
        pub dw_type: u32,
        pub dw_flags: u32,
        pub tsz_name: [u16; 260],
        pub dw_ff_max_force: u32,
        pub dw_ff_force_resolution: u32,
        pub w_collection_number: u16,
        pub w_designator_index: u16,
        pub w_usage_page: u16,
        pub w_usage: u16,
        pub dw_dimension: u32,
        pub w_exponent: u16,
        pub w_report_id: u16,
    }

    #[must_use]
    pub(super) const fn make_autocenter_prop(enabled: bool) -> DiPropDword {
        DiPropDword {
            diph: DiPropHeader {
                dw_size: std::mem::size_of::<DiPropDword>() as u32,
                dw_header_size: std::mem::size_of::<DiPropHeader>() as u32,
                dw_obj: 0,
                dw_how: DIPH_DEVICE,
            },
            dw_data: if enabled { 1 } else { 0 },
        }
    }
}

// =================================================================================================
// Windows native backend: DirectInput8 COM (`dinput8.dll` dynamically loaded, zero extra crates)
// =================================================================================================
#[cfg(target_os = "windows")]
mod windows {
    use std::ffi::{c_char, c_void};
    use std::mem::size_of;
    use std::ptr;

    use super::dinput_abi::*;
    use super::{ConstantForceBackend, DI_FF_NOMINALMAX};

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetModuleHandleW(lp_module_name: *const u16) -> *mut c_void;
        fn LoadLibraryA(lp_lib_file_name: *const c_char) -> *mut c_void;
        fn GetProcAddress(h_module: *mut c_void, lp_proc_name: *const c_char) -> *const c_void;
        fn FreeLibrary(h_lib_module: *mut c_void) -> i32;
    }

    type FnDirectInput8Create = unsafe extern "system" fn(
        hinst: *mut c_void,
        dw_version: u32,
        riidltf: *const DiGuid,
        ppv_out: *mut *mut c_void,
        punk_outer: *mut c_void,
    ) -> i32;

    type FnComRelease = unsafe extern "system" fn(*mut c_void) -> u32;
    type FnEnumDevicesCb =
        unsafe extern "system" fn(*const DiDeviceInstanceW, *mut c_void) -> i32;
    type FnEnumObjectsCb =
        unsafe extern "system" fn(*const DiDeviceObjectInstanceW, *mut c_void) -> i32;

    type FnDiCreateDevice = unsafe extern "system" fn(
        *mut c_void,
        *const DiGuid,
        *mut *mut c_void,
        *mut c_void,
    ) -> i32;
    type FnDiEnumDevices =
        unsafe extern "system" fn(*mut c_void, u32, FnEnumDevicesCb, *mut c_void, u32) -> i32;

    type FnDevEnumObjects =
        unsafe extern "system" fn(*mut c_void, FnEnumObjectsCb, *mut c_void, u32) -> i32;
    type FnDevSetProperty =
        unsafe extern "system" fn(*mut c_void, *const c_void, *const DiPropHeader) -> i32;
    type FnDevVoid = unsafe extern "system" fn(*mut c_void) -> i32;
    type FnDevSetDataFormat =
        unsafe extern "system" fn(*mut c_void, *const DiDataFormat) -> i32;
    type FnDevSetCoop = unsafe extern "system" fn(*mut c_void, *mut c_void, u32) -> i32;
    type FnDevCreateEffect = unsafe extern "system" fn(
        *mut c_void,
        *const DiGuid,
        *const DiEffect,
        *mut *mut c_void,
        *mut c_void,
    ) -> i32;

    type FnEffSetParams = unsafe extern "system" fn(*mut c_void, *const DiEffect, u32) -> i32;
    type FnEffStart = unsafe extern "system" fn(*mut c_void, u32, u32) -> i32;
    type FnEffStop = unsafe extern "system" fn(*mut c_void) -> i32;

    unsafe fn vtable_fn<T: Copy>(obj: *mut c_void, slot: usize) -> T {
        let vt = unsafe { *(obj as *const *const *const c_void) };
        let fptr = unsafe { *vt.add(slot) };
        unsafe { std::mem::transmute_copy(&fptr) }
    }

    struct EnumDevCtx {
        candidates: Vec<(DiGuid, String)>,
    }

    unsafe extern "system" fn enum_ff_devices_cb(
        inst: *const DiDeviceInstanceW,
        ctx: *mut c_void,
    ) -> i32 {
        if inst.is_null() || ctx.is_null() {
            return 1; // DIENUM_CONTINUE
        }
        let d = unsafe { &*inst };
        let c = unsafe { &mut *(ctx as *mut EnumDevCtx) };
        let end = d
            .tsz_product_name
            .iter()
            .position(|&u| u == 0)
            .unwrap_or(d.tsz_product_name.len());
        let name = String::from_utf16_lossy(&d.tsz_product_name[..end]);
        c.candidates.push((d.guid_instance, name));
        1 // DIENUM_CONTINUE — collect all FFB devices to rank against preferred_name (`A6-O1-1`)
    }

    struct EnumObjCtx {
        found: bool,
        axis_type: u32,
    }

    unsafe extern "system" fn enum_ff_axis_cb(
        obj: *const DiDeviceObjectInstanceW,
        ctx: *mut c_void,
    ) -> i32 {
        if obj.is_null() || ctx.is_null() {
            return 1;
        }
        let o = unsafe { &*obj };
        let c = unsafe { &mut *(ctx as *mut EnumObjCtx) };
        c.found = true;
        c.axis_type = o.dw_type;
        0 // DIENUM_STOP
    }

    pub(super) struct WindowsDirectInputBackend {
        name: String,
        dll: *mut c_void,
        di8: *mut c_void,
        device: *mut c_void,
        effect: *mut c_void,
        axis_id: u32,
        playing: bool,
    }

    // SAFETY: All COM pointers are exclusively owned by this struct and only accessed while
    // serialized under `ConstantForceController`'s `Mutex` (matching `MacOsForceFeedbackBackend`).
    unsafe impl Send for WindowsDirectInputBackend {}

    impl WindowsDirectInputBackend {
        pub(super) fn probe(hwnd_raw: isize, preferred_name: Option<&str>) -> Option<Self> {
            if hwnd_raw == 0 {
                return None;
            }
            let dll = unsafe { LoadLibraryA(c"dinput8.dll".as_ptr()) };
            if dll.is_null() {
                return None;
            }
            let proc = unsafe { GetProcAddress(dll, c"DirectInput8Create".as_ptr()) };
            if proc.is_null() {
                unsafe {
                    FreeLibrary(dll);
                }
                return None;
            }
            let create_di8: FnDirectInput8Create = unsafe { std::mem::transmute(proc) };
            let hinst = unsafe { GetModuleHandleW(ptr::null()) };
            let mut di8: *mut c_void = ptr::null_mut();
            let hr = unsafe {
                create_di8(
                    hinst,
                    DIRECTINPUT_VERSION,
                    &IID_IDIRECTINPUT8W,
                    &mut di8,
                    ptr::null_mut(),
                )
            };
            if hr < 0 || di8.is_null() {
                unsafe {
                    FreeLibrary(dll);
                }
                return None;
            }

            let mut dev_ctx = EnumDevCtx {
                candidates: Vec::new(),
            };
            let enum_devs: FnDiEnumDevices = unsafe { vtable_fn(di8, 4) };
            let _ = unsafe {
                enum_devs(
                    di8,
                    DI8DEVCLASS_GAMECTRL,
                    enum_ff_devices_cb,
                    (&mut dev_ctx as *mut EnumDevCtx).cast::<c_void>(),
                    DIEDFL_ATTACHEDONLY_FF,
                )
            };
            let best = dev_ctx
                .candidates
                .into_iter()
                .enumerate()
                .max_by_key(|(idx, (_, name))| {
                    (
                        super::rank_ffb_device_match(name, preferred_name),
                        usize::MAX - *idx,
                    )
                })
                .map(|(_, pair)| pair);
            let Some((best_guid, best_name)) = best else {
                let rel: FnComRelease = unsafe { vtable_fn(di8, 2) };
                unsafe {
                    rel(di8);
                    FreeLibrary(dll);
                }
                return None;
            };

            let create_dev: FnDiCreateDevice = unsafe { vtable_fn(di8, 3) };
            let mut device: *mut c_void = ptr::null_mut();
            let hr_dev =
                unsafe { create_dev(di8, &best_guid, &mut device, ptr::null_mut()) };
            if hr_dev < 0 || device.is_null() {
                let rel: FnComRelease = unsafe { vtable_fn(di8, 2) };
                unsafe {
                    rel(di8);
                    FreeLibrary(dll);
                }
                return None;
            }
            let dev_ctx_name = best_name;

            let obj_fmt = DiObjectDataFormat {
                pguid: &GUID_XAXIS,
                dw_ofs: 0,
                dw_type: 0x00FF_FF02, // DIDFT_ANYINSTANCE | DIDFT_ABSAXIS
                dw_flags: 0,
            };
            let data_fmt = DiDataFormat {
                dw_size: size_of::<DiDataFormat>() as u32,
                dw_obj_size: size_of::<DiObjectDataFormat>() as u32,
                dw_flags: 1, // DIDF_ABSAXIS
                dw_data_size: 4,
                dw_num_objs: 1,
                rgodf: &obj_fmt,
            };
            let set_df: FnDevSetDataFormat = unsafe { vtable_fn(device, 11) };
            let _ = unsafe { set_df(device, &data_fmt) };

            let hwnd = hwnd_raw as *mut c_void;
            let set_coop: FnDevSetCoop = unsafe { vtable_fn(device, 13) };
            // Retail `RBR!0x004ccadb..0x004ccaec`: `DISCL_EXCLUSIVE | DISCL_FOREGROUND` (`0x5`)
            // on the viewer's own created `HWND`, falling back to `DISCL_EXCLUSIVE | DISCL_BACKGROUND`
            // on that same owned `HWND`, and failing cleanly if both fail.
            let mut hr_coop = unsafe { set_coop(device, hwnd, DISCL_EXCLUSIVE_FOREGROUND) };
            if hr_coop < 0 {
                hr_coop = unsafe { set_coop(device, hwnd, DISCL_EXCLUSIVE_BACKGROUND) };
            }
            if hr_coop < 0 {
                let rel_dev: FnComRelease = unsafe { vtable_fn(device, 2) };
                let rel_di: FnComRelease = unsafe { vtable_fn(di8, 2) };
                unsafe {
                    rel_dev(device);
                    rel_di(di8);
                    FreeLibrary(dll);
                }
                return None;
            }

            // Disable hardware auto-center spring by default (`0x004c6e20`).
            let unacq: FnDevVoid = unsafe { vtable_fn(device, 8) };
            let acq: FnDevVoid = unsafe { vtable_fn(device, 7) };
            let set_prop: FnDevSetProperty = unsafe { vtable_fn(device, 6) };
            let prop_ac = make_autocenter_prop(false);
            let _ = unsafe { unacq(device) };
            let _ = unsafe { set_prop(device, DIPROP_AUTOCENTER_ID as *const c_void, &prop_ac.diph) };

            let mut obj_ctx = EnumObjCtx {
                found: false,
                axis_type: 0x0000_0002,
            };
            let enum_objs: FnDevEnumObjects = unsafe { vtable_fn(device, 4) };
            let _ = unsafe {
                enum_objs(
                    device,
                    enum_ff_axis_cb,
                    (&mut obj_ctx as *mut EnumObjCtx).cast::<c_void>(),
                    DIDFT_AXIS_FFACTUATOR,
                )
            };
            let mut axis_id = obj_ctx.axis_type;
            let mut dir_0 = 0i32;
            let mut cf = DiConstantForce { l_magnitude: 0 };
            let eff = DiEffect {
                dw_size: size_of::<DiEffect>() as u32,
                dw_flags: DIEFF_OBJECTIDS_CARTESIAN,
                dw_duration: DI_INFINITE,
                dw_sample_period: 0,
                dw_gain: DI_FF_NOMINALMAX as u32,
                dw_trigger_button: DIEB_NOTRIGGER,
                dw_trigger_repeat_interval: 0,
                c_axes: 1,
                rgdw_axes: &mut axis_id,
                rgl_direction: &mut dir_0,
                lp_envelope: ptr::null_mut(),
                cb_type_specific_params: size_of::<DiConstantForce>() as u32,
                lpv_type_specific_params: (&mut cf as *mut DiConstantForce).cast::<c_void>(),
                dw_start_delay: 0,
            };
            let _ = unsafe { acq(device) };
            let create_eff: FnDevCreateEffect = unsafe { vtable_fn(device, 18) };
            let mut effect: *mut c_void = ptr::null_mut();
            let hr_eff = unsafe {
                create_eff(
                    device,
                    &GUID_CONSTANT_FORCE,
                    &eff,
                    &mut effect,
                    ptr::null_mut(),
                )
            };
            if hr_eff < 0 || effect.is_null() {
                let rel_dev: FnComRelease = unsafe { vtable_fn(device, 2) };
                let rel_di: FnComRelease = unsafe { vtable_fn(di8, 2) };
                unsafe {
                    let _ = unacq(device);
                    rel_dev(device);
                    rel_di(di8);
                    FreeLibrary(dll);
                }
                return None;
            }

            let name = if dev_ctx_name.trim().is_empty() {
                "DirectInput8 FFB Wheel".to_string()
            } else {
                format!("DirectInput8: {}", dev_ctx_name.trim())
            };
            Some(Self {
                name,
                dll,
                di8,
                device,
                effect,
                axis_id,
                playing: false,
            })
        }
    }

    impl ConstantForceBackend for WindowsDirectInputBackend {
        fn device_name(&self) -> &str {
            &self.name
        }

        fn set_constant_force(&mut self, magnitude_di: i32) -> bool {
            const E_ACCESSDENIED: i32 = -2147024891; // 0x80070005 (DIERR_OTHERAPPHASPRIO)
            let clamped = magnitude_di.clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX);
            let mut axis = self.axis_id;
            let mut dir = 0i32;
            let mut cf = DiConstantForce {
                l_magnitude: clamped,
            };
            let eff = DiEffect {
                dw_size: size_of::<DiEffect>() as u32,
                dw_flags: DIEFF_OBJECTIDS_CARTESIAN,
                dw_duration: DI_INFINITE,
                dw_sample_period: 0,
                dw_gain: DI_FF_NOMINALMAX as u32,
                dw_trigger_button: DIEB_NOTRIGGER,
                dw_trigger_repeat_interval: 0,
                c_axes: 1,
                rgdw_axes: &mut axis,
                rgl_direction: &mut dir,
                lp_envelope: ptr::null_mut(),
                cb_type_specific_params: size_of::<DiConstantForce>() as u32,
                lpv_type_specific_params: (&mut cf as *mut DiConstantForce).cast::<c_void>(),
                dw_start_delay: 0,
            };
            let set_params: FnEffSetParams = unsafe { vtable_fn(self.effect, 6) };
            let flags = if self.playing {
                DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART
            } else {
                DIEP_RETAIL_SET_START
            };
            let mut hr = unsafe { set_params(self.effect, &eff, flags) };
            if hr < 0 && self.playing {
                hr = unsafe { set_params(self.effect, &eff, DIEP_RETAIL_SET_START) };
            }
            if hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED {
                let acq: FnDevVoid = unsafe { vtable_fn(self.device, 7) };
                let start: FnEffStart = unsafe { vtable_fn(self.effect, 7) };
                let hr_acq = unsafe { acq(self.device) };
                if hr_acq >= 0 {
                    let hr_set = unsafe { set_params(self.effect, &eff, DIEP_RETAIL_SET_START) };
                    let _ = unsafe { start(self.effect, 1, 0) };
                    self.playing = hr_set >= 0;
                    return hr_set >= 0 || hr_set == E_ACCESSDENIED;
                }
                self.playing = false;
                // Preserve device across temporary focus loss (`DIERR_OTHERAPPHASPRIO` / `NOTACQUIRED`).
                return hr_acq == E_ACCESSDENIED
                    || hr_acq == DIERR_INPUTLOST
                    || hr_acq == DIERR_NOTACQUIRED;
            }
            if hr >= 0 {
                self.playing = true;
                true
            } else {
                self.playing = false;
                hr == E_ACCESSDENIED
            }
        }

        fn stop(&mut self) {
            if self.playing {
                let stop_fn: FnEffStop = unsafe { vtable_fn(self.effect, 8) };
                let _ = unsafe { stop_fn(self.effect) };
                self.playing = false;
            }
        }

        fn set_autocenter(&mut self, enabled: bool) {
            // Retail `0x004c6e20`: `Unacquire()` -> `SetProperty(DIPROP_AUTOCENTER)` -> `Acquire()`.
            let unacq: FnDevVoid = unsafe { vtable_fn(self.device, 8) };
            let acq: FnDevVoid = unsafe { vtable_fn(self.device, 7) };
            let set_prop: FnDevSetProperty = unsafe { vtable_fn(self.device, 6) };
            let prop = make_autocenter_prop(enabled);
            unsafe {
                let _ = unacq(self.device);
                let _ = set_prop(self.device, DIPROP_AUTOCENTER_ID as *const c_void, &prop.diph);
                let _ = acq(self.device);
            }
        }
    }

    impl Drop for WindowsDirectInputBackend {
        fn drop(&mut self) {
            self.stop();
            unsafe {
                if !self.effect.is_null() {
                    let rel: FnComRelease = vtable_fn(self.effect, 2);
                    rel(self.effect);
                }
                if !self.device.is_null() {
                    let unacq: FnDevVoid = vtable_fn(self.device, 8);
                    let _ = unacq(self.device);
                    let rel: FnComRelease = vtable_fn(self.device, 2);
                    rel(self.device);
                }
                if !self.di8.is_null() {
                    let rel: FnComRelease = vtable_fn(self.di8, 2);
                    rel(self.di8);
                }
                if !self.dll.is_null() {
                    FreeLibrary(self.dll);
                }
            }
        }
    }
}

// =================================================================================================
// macOS native backend: ForceFeedback.framework + IOKit.framework (dynamically loaded via `dlopen`)
// =================================================================================================
#[cfg(target_os = "macos")]
mod macos {
    use std::ffi::{CStr, c_char, c_int, c_void};
    use std::ptr;

    use super::{ConstantForceBackend, DI_FF_NOMINALMAX};

    const RTLD_LAZY: c_int = 0x1;
    const KERN_SUCCESS: c_int = 0;
    const FF_OK: i32 = 0;
    const FF_INFINITE: u32 = 0xFFFF_FFFF;
    const FFEB_NOTRIGGER: u32 = 0xFFFF_FFFF;
    const FFEFF_OBJECTOFFSETS: u32 = 0x0000_0002;
    const FFEFF_CARTESIAN: u32 = 0x0000_0010;
    const FFEP_TYPESPECIFICPARAMS: u32 = 0x0000_0100;
    const FFEP_NORESTART: u32 = 0x4000_0000;
    /// Apple `ForceFeedbackConstants.h`: driver cannot live-update a playing effect with `FFEP_NORESTART`.
    const FFERR_EFFECTPLAYING: i32 = 0x8004_0208u32 as i32;
    const FFJOFS_X: u32 = 0;
    const FFSFFC_RESET: u32 = 0x0000_0001;
    const FFSFFC_SETACTUATORSON: u32 = 0x0000_0010;
    const FFSFFC_STOPALL: u32 = 0x0000_0002;

    #[repr(C)]
    struct FfConstantForce {
        l_magnitude: i32,
    }

    #[repr(C)]
    struct FfEffect {
        dw_size: u32,
        dw_flags: u32,
        dw_duration: u32,
        dw_sample_period: u32,
        dw_gain: u32,
        dw_trigger_button: u32,
        dw_trigger_repeat_interval: u32,
        c_axes: u32,
        rgdw_axes: *mut u32,
        rgl_direction: *mut i32,
        lp_envelope: *mut c_void,
        cb_type_specific_params: u32,
        lpv_type_specific_params: *mut c_void,
        dw_start_delay: u32,
    }

    type FnIoServiceMatching = unsafe extern "C" fn(*const c_char) -> *mut c_void;
    type FnIoServiceGetMatchingServices =
        unsafe extern "C" fn(u32, *mut c_void, *mut u32) -> c_int;
    type FnIoIteratorNext = unsafe extern "C" fn(u32) -> u32;
    type FnIoObjectRelease = unsafe extern "C" fn(u32) -> c_int;
    type FnIoRegistryEntryCreateCfProperty =
        unsafe extern "C" fn(u32, *const c_void, *const c_void, u32) -> *const c_void;
    type FnCfStringCreateWithCString =
        unsafe extern "C" fn(*const c_void, *const c_char, u32) -> *const c_void;
    type FnCfStringGetCString =
        unsafe extern "C" fn(*const c_void, *mut c_char, isize, u32) -> u8;
    type FnCfGetTypeId = unsafe extern "C" fn(*const c_void) -> usize;
    type FnCfStringGetTypeId = unsafe extern "C" fn() -> usize;
    type FnCfRelease = unsafe extern "C" fn(*const c_void);
    const CF_STRING_ENCODING_UTF8: u32 = 0x0800_0100;
    type FnCfUuidGetConstant = unsafe extern "C" fn(
        *const c_void,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
        u8,
    ) -> *const c_void;
    type FnFfIsForceFeedback = unsafe extern "C" fn(u32) -> i32;
    type FnFfCreateDevice = unsafe extern "C" fn(u32, *mut *mut c_void) -> i32;
    type FnFfReleaseDevice = unsafe extern "C" fn(*mut c_void) -> i32;
    type FnFfSendCommand = unsafe extern "C" fn(*mut c_void, u32) -> i32;
    type FnFfSetProperty = unsafe extern "C" fn(*mut c_void, u32, *mut c_void) -> i32;
    type FnFfCreateEffect =
        unsafe extern "C" fn(*mut c_void, *const c_void, *mut FfEffect, *mut *mut c_void) -> i32;
    type FnFfReleaseEffect = unsafe extern "C" fn(*mut c_void, *mut c_void) -> i32;
    type FnFfSetParams = unsafe extern "C" fn(*mut c_void, *mut FfEffect, u32) -> i32;
    type FnFfEffectStart = unsafe extern "C" fn(*mut c_void, u32, u32) -> i32;
    type FnFfEffectStop = unsafe extern "C" fn(*mut c_void) -> i32;

    const FFPROP_AUTOCENTER: u32 = 3;

    unsafe extern "C" {
        fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> c_int;
    }

    unsafe fn load_sym<T: Copy>(lib: *mut c_void, name: &CStr) -> Option<T> {
        let p = unsafe { dlsym(lib, name.as_ptr()) };
        if p.is_null() {
            None
        } else {
            Some(unsafe { std::mem::transmute_copy(&p) })
        }
    }

    pub(super) struct MacOsForceFeedbackBackend {
        name: String,
        ff_lib: *mut c_void,
        device: *mut c_void,
        effect: *mut c_void,
        started: bool,
        fn_set_params: FnFfSetParams,
        fn_start: FnFfEffectStart,
        fn_stop: FnFfEffectStop,
        fn_send_cmd: FnFfSendCommand,
        fn_set_prop: Option<FnFfSetProperty>,
        fn_release_effect: FnFfReleaseEffect,
        fn_release_device: FnFfReleaseDevice,
    }

    // SAFETY: `MacOsForceFeedbackBackend` has exclusive ownership of its `FFDeviceObjectReference`
    // and `FFEffectObjectReference` handles and is moved once onto the dedicated FFB worker thread.
    unsafe impl Send for MacOsForceFeedbackBackend {}

    impl MacOsForceFeedbackBackend {
        pub(super) fn probe(preferred_name: Option<&str>) -> Option<Self> {
            // SAFETY: Dynamically loads standard macOS system frameworks (`IOKit`,
            // `CoreFoundation`, `ForceFeedback`), checks every symbol & status code for null/error,
            // and releases every transient handle before returning.
            unsafe {
                let iokit = dlopen(
                    c"/System/Library/Frameworks/IOKit.framework/IOKit".as_ptr(),
                    RTLD_LAZY,
                );
                let cf = dlopen(
                    c"/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation".as_ptr(),
                    RTLD_LAZY,
                );
                let ff = dlopen(
                    c"/System/Library/Frameworks/ForceFeedback.framework/ForceFeedback".as_ptr(),
                    RTLD_LAZY,
                );
                if iokit.is_null() || cf.is_null() || ff.is_null() {
                    if !iokit.is_null() {
                        dlclose(iokit);
                    }
                    if !cf.is_null() {
                        dlclose(cf);
                    }
                    if !ff.is_null() {
                        dlclose(ff);
                    }
                    return None;
                }

                let cleanup_libs = || {
                    dlclose(iokit);
                    dlclose(cf);
                    dlclose(ff);
                };

                let (
                    Some(io_matching),
                    Some(io_get_services),
                    Some(io_iter_next),
                    Some(io_release),
                    Some(cf_uuid),
                    Some(ff_is_ff),
                    Some(ff_create_dev),
                    Some(fn_release_device),
                    Some(fn_send_cmd),
                    Some(ff_create_eff),
                    Some(fn_release_effect),
                    Some(fn_set_params),
                    Some(fn_start),
                    Some(fn_stop),
                ) = (
                    load_sym::<FnIoServiceMatching>(iokit, c"IOServiceMatching"),
                    load_sym::<FnIoServiceGetMatchingServices>(
                        iokit,
                        c"IOServiceGetMatchingServices",
                    ),
                    load_sym::<FnIoIteratorNext>(iokit, c"IOIteratorNext"),
                    load_sym::<FnIoObjectRelease>(iokit, c"IOObjectRelease"),
                    load_sym::<FnCfUuidGetConstant>(cf, c"CFUUIDGetConstantUUIDWithBytes"),
                    load_sym::<FnFfIsForceFeedback>(ff, c"FFIsForceFeedback"),
                    load_sym::<FnFfCreateDevice>(ff, c"FFCreateDevice"),
                    load_sym::<FnFfReleaseDevice>(ff, c"FFReleaseDevice"),
                    load_sym::<FnFfSendCommand>(ff, c"FFDeviceSendForceFeedbackCommand"),
                    load_sym::<FnFfCreateEffect>(ff, c"FFDeviceCreateEffect"),
                    load_sym::<FnFfReleaseEffect>(ff, c"FFDeviceReleaseEffect"),
                    load_sym::<FnFfSetParams>(ff, c"FFEffectSetParameters"),
                    load_sym::<FnFfEffectStart>(ff, c"FFEffectStart"),
                    load_sym::<FnFfEffectStop>(ff, c"FFEffectStop"),
                )
                else {
                    cleanup_libs();
                    return None;
                };
                let fn_set_prop =
                    load_sym::<FnFfSetProperty>(ff, c"FFDeviceSetForceFeedbackProperty");
                let io_create_prop = load_sym::<FnIoRegistryEntryCreateCfProperty>(
                    iokit,
                    c"IORegistryEntryCreateCFProperty",
                );
                let cf_str_create = load_sym::<FnCfStringCreateWithCString>(
                    cf,
                    c"CFStringCreateWithCString",
                );
                let cf_str_get =
                    load_sym::<FnCfStringGetCString>(cf, c"CFStringGetCString");
                let cf_get_type_id = load_sym::<FnCfGetTypeId>(cf, c"CFGetTypeID");
                let cf_str_type_id = load_sym::<FnCfStringGetTypeId>(cf, c"CFStringGetTypeID");
                let cf_release = load_sym::<FnCfRelease>(cf, c"CFRelease");

                let product_key = match (cf_str_create, cf_release) {
                    (Some(create), Some(_)) => {
                        let k = create(ptr::null(), c"Product".as_ptr(), CF_STRING_ENCODING_UTF8);
                        if k.is_null() { None } else { Some(k) }
                    }
                    _ => None,
                };
                let read_product_name = |svc: u32| -> String {
                    if let (
                        Some(key),
                        Some(create_prop),
                        Some(get_cstr),
                        Some(get_tid),
                        Some(str_tid),
                        Some(release),
                    ) = (
                        product_key,
                        io_create_prop,
                        cf_str_get,
                        cf_get_type_id,
                        cf_str_type_id,
                        cf_release,
                    ) {
                        let val = create_prop(svc, key, ptr::null(), 0);
                        if !val.is_null() {
                            let mut out = None;
                            if get_tid(val) == str_tid() {
                                let mut buf = [0i8; 256];
                                if get_cstr(
                                    val,
                                    buf.as_mut_ptr(),
                                    buf.len() as isize,
                                    CF_STRING_ENCODING_UTF8,
                                ) != 0
                                {
                                    let s = CStr::from_ptr(buf.as_ptr())
                                        .to_string_lossy()
                                        .trim()
                                        .to_string();
                                    if !s.is_empty() {
                                        out = Some(s);
                                    }
                                }
                            }
                            release(val);
                            if let Some(name) = out {
                                return name;
                            }
                        }
                    }
                    "macOS ForceFeedback Wheel".to_string()
                };

                let matching = io_matching(c"IOHIDDevice".as_ptr());
                if matching.is_null() {
                    if let (Some(k), Some(rel)) = (product_key, cf_release) {
                        rel(k);
                    }
                    cleanup_libs();
                    return None;
                }
                let mut iter: u32 = 0;
                // `kIOMainPortDefault` == 0; `IOServiceGetMatchingServices` consumes `matching`.
                if io_get_services(0, matching, &mut iter) != KERN_SUCCESS || iter == 0 {
                    if let (Some(k), Some(rel)) = (product_key, cf_release) {
                        rel(k);
                    }
                    cleanup_libs();
                    return None;
                }

                // `kFFEffectType_ConstantForce_ID` from `ForceFeedbackConstants.h`.
                let const_uuid = cf_uuid(
                    ptr::null(),
                    0xE5, 0x59, 0xC4, 0x60, 0xC5, 0xCD, 0x11, 0xD6,
                    0x8A, 0x1C, 0x00, 0x03, 0x93, 0x53, 0xBD, 0x00,
                );
                // Collect all FF-capable IOHIDDevices and rank by `preferred_name` (`A6-O1-1`).
                let mut candidates: Vec<(u32, String, u8)> = Vec::new();
                loop {
                    let svc = io_iter_next(iter);
                    if svc == 0 {
                        break;
                    }
                    if ff_is_ff(svc) == FF_OK {
                        let name = read_product_name(svc);
                        let rank = super::rank_ffb_device_match(&name, preferred_name);
                        candidates.push((svc, name, rank));
                    } else {
                        io_release(svc);
                    }
                }
                io_release(iter);
                if let (Some(k), Some(rel)) = (product_key, cf_release) {
                    rel(k);
                }
                candidates.sort_by_key(|a| std::cmp::Reverse(a.2));

                let mut found: Option<Self> = None;
                for (svc, name, _) in candidates {
                    if found.is_none() {
                        let mut dev: *mut c_void = ptr::null_mut();
                        if ff_create_dev(svc, &mut dev) == FF_OK && !dev.is_null() {
                            let _ = fn_send_cmd(dev, FFSFFC_RESET);
                            let _ = fn_send_cmd(dev, FFSFFC_SETACTUATORSON);

                            let mut axis = FFJOFS_X;
                            let mut dir = 1i32;
                            let mut cf_params = FfConstantForce { l_magnitude: 0 };
                            let mut eff_def = FfEffect {
                                dw_size: std::mem::size_of::<FfEffect>() as u32,
                                dw_flags: FFEFF_CARTESIAN | FFEFF_OBJECTOFFSETS,
                                dw_duration: FF_INFINITE,
                                dw_sample_period: 0,
                                dw_gain: DI_FF_NOMINALMAX as u32,
                                dw_trigger_button: FFEB_NOTRIGGER,
                                dw_trigger_repeat_interval: 0,
                                c_axes: 1,
                                rgdw_axes: &mut axis,
                                rgl_direction: &mut dir,
                                lp_envelope: ptr::null_mut(),
                                cb_type_specific_params: std::mem::size_of::<FfConstantForce>()
                                    as u32,
                                lpv_type_specific_params: (&mut cf_params as *mut FfConstantForce)
                                    .cast::<c_void>(),
                                dw_start_delay: 0,
                            };
                            let mut eff: *mut c_void = ptr::null_mut();
                            if ff_create_eff(dev, const_uuid, &mut eff_def, &mut eff) == FF_OK
                                && !eff.is_null()
                            {
                                found = Some(Self {
                                    name,
                                    ff_lib: ff,
                                    device: dev,
                                    effect: eff,
                                    started: false,
                                    fn_set_params,
                                    fn_start,
                                    fn_stop,
                                    fn_send_cmd,
                                    fn_set_prop,
                                    fn_release_effect,
                                    fn_release_device,
                                });
                            } else {
                                let _ = fn_release_device(dev);
                            }
                        }
                    }
                    io_release(svc);
                }
                dlclose(iokit);
                dlclose(cf);
                if found.is_none() {
                    dlclose(ff);
                }
                found
            }
        }
    }

    impl ConstantForceBackend for MacOsForceFeedbackBackend {
        fn device_name(&self) -> &str {
            &self.name
        }

        fn set_constant_force(&mut self, di_magnitude: i32) -> bool {
            let mut cf_params = FfConstantForce {
                l_magnitude: di_magnitude.clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX),
            };
            let mut eff_def = FfEffect {
                dw_size: std::mem::size_of::<FfEffect>() as u32,
                dw_flags: FFEFF_CARTESIAN | FFEFF_OBJECTOFFSETS,
                dw_duration: FF_INFINITE,
                dw_sample_period: 0,
                dw_gain: DI_FF_NOMINALMAX as u32,
                dw_trigger_button: FFEB_NOTRIGGER,
                dw_trigger_repeat_interval: 0,
                c_axes: 0,
                rgdw_axes: ptr::null_mut(),
                rgl_direction: ptr::null_mut(),
                lp_envelope: ptr::null_mut(),
                cb_type_specific_params: std::mem::size_of::<FfConstantForce>() as u32,
                lpv_type_specific_params: (&mut cf_params as *mut FfConstantForce).cast::<c_void>(),
                dw_start_delay: 0,
            };
            // SAFETY: `self.effect` is a live `FFEffectObjectReference`; `eff_def` and `cf_params`
            // remain valid for the duration of the synchronous `FFEffectSetParameters` call.
            // Per Apple `ForceFeedback.h` (`RR2-1`), drivers that cannot live-update a playing
            // effect return `FFERR_EFFECTPLAYING` (`0x80040208`) when `FFEP_NORESTART` is passed;
            // retry without `FFEP_NORESTART` so the driver stops, updates, and restarts cleanly,
            // and treat all non-negative HRESULTs (`FF_OK`, `FF_TRUNCATED = 0x8`,
            // `FF_EFFECTRESTARTED = 0x4`, `FF_TRUNCATEDANDRESTARTED = 0xC`) as success.
            let mut hr = unsafe {
                (self.fn_set_params)(
                    self.effect,
                    &mut eff_def,
                    FFEP_TYPESPECIFICPARAMS | FFEP_NORESTART,
                )
            };
            if hr == FFERR_EFFECTPLAYING {
                hr = unsafe {
                    (self.fn_set_params)(self.effect, &mut eff_def, FFEP_TYPESPECIFICPARAMS)
                };
            }
            if hr < 0 {
                return false;
            }
            if !self.started {
                let start_hr = unsafe { (self.fn_start)(self.effect, 1, 0) };
                if start_hr < 0 {
                    return false;
                }
                self.started = true;
            }
            true
        }

        fn stop(&mut self) {
            if self.started {
                // SAFETY: `self.effect` is live until `Drop`.
                let _ = unsafe { (self.fn_stop)(self.effect) };
                self.started = false;
            }
        }
        fn set_autocenter(&mut self, enabled: bool) {
            if let Some(f) = self.fn_set_prop {
                let mut val: u32 = u32::from(enabled);
                // SAFETY: `self.device` is a valid `FFDeviceObjectReference`; `FFPROP_AUTOCENTER`
                // takes a pointer to a `UInt32` (`0` = OFF, `1` = ON) per `ForceFeedback.h`.
                let _ = unsafe {
                    f(
                        self.device,
                        FFPROP_AUTOCENTER,
                        (&mut val as *mut u32).cast::<c_void>(),
                    )
                };
            }
        }
    }

    impl Drop for MacOsForceFeedbackBackend {
        fn drop(&mut self) {
            self.stop();
            // SAFETY: Releases effect, device, and framework handle in strict reverse order.
            unsafe {
                let _ = (self.fn_send_cmd)(self.device, FFSFFC_STOPALL);
                let _ = (self.fn_release_effect)(self.device, self.effect);
                let _ = (self.fn_release_device)(self.device);
                dlclose(self.ff_lib);
            }
        }
    }
}

// =================================================================================================
// Linux `<linux/input.h>` `struct ff_effect` ABI (`RR2-1`: pointer-aligned `union u` at offset 16)
// =================================================================================================
#[cfg(any(target_os = "linux", test))]
mod linux_abi {
    pub(super) const FF_RUMBLE: u16 = 0x50;
    pub(super) const FF_CONSTANT: u16 = 0x52;

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub(super) struct FfTrigger {
        pub(super) button: u16,
        pub(super) interval: u16,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub(super) struct FfReplay {
        pub(super) length: u16,
        pub(super) delay: u16,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub(super) struct FfEnvelope {
        pub(super) attack_length: u16,
        pub(super) attack_level: u16,
        pub(super) fade_length: u16,
        pub(super) fade_level: u16,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub(super) struct FfConstantEffect {
        pub(super) level: i16,
        pub(super) envelope: FfEnvelope,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub(super) struct FfRumbleEffect {
        pub(super) strong_magnitude: u16,
        pub(super) weak_magnitude: u16,
    }

    /// Matches `<linux/input.h>` `struct ff_periodic_effect` strictly to give `FfEffectUnion`
    /// exact kernel alignment (`align_of::<*const i16>()`) and size (`32 B` on 64-bit, `28 B` on 32-bit).
    #[repr(C)]
    #[derive(Clone, Copy)]
    #[allow(dead_code)]
    pub(super) struct FfPeriodicEffectLayout {
        waveform: u16,
        period: u16,
        magnitude: i16,
        offset: i16,
        phase: u16,
        envelope: FfEnvelope,
        custom_len: u32,
        custom_data: *const i16,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    #[allow(dead_code)]
    pub(super) union FfEffectUnion {
        pub(super) constant: FfConstantEffect,
        pub(super) rumble: FfRumbleEffect,
        _periodic_layout: FfPeriodicEffectLayout,
        _raw: [u8; std::mem::size_of::<FfPeriodicEffectLayout>()],
    }

    /// Exact ABI mirror of Linux `<linux/input.h>` `struct ff_effect` (`48 B` on 64-bit, `44 B` on
    /// 32-bit; `u.constant.level` at byte offset `16` on both 64-bit and 32-bit!).
    #[repr(C)]
    pub(super) struct FfEffectConstant {
        pub(super) kind: u16,
        pub(super) id: i16,
        pub(super) direction: u16,
        pub(super) trigger: FfTrigger,
        pub(super) replay: FfReplay,
        _pad: u16,
        pub(super) u: FfEffectUnion,
    }

    #[cfg(target_pointer_width = "64")]
    const _: () = {
        assert!(std::mem::size_of::<FfEffectConstant>() == 48);
        assert!(std::mem::offset_of!(FfEffectConstant, u) == 16);
    };
    #[cfg(target_pointer_width = "32")]
    const _: () = {
        assert!(std::mem::size_of::<FfEffectConstant>() == 44);
        assert!(std::mem::offset_of!(FfEffectConstant, u) == 16);
    };

    pub(super) fn make_constant_effect(id: i16, level: i16) -> FfEffectConstant {
        // Explicit `_pad` + `_raw` byte-array union variant guarantee zero uninitialized padding
        // bytes across by-value returns in 100% safe Rust (Miri-verified).
        let mut eff = FfEffectConstant {
            kind: FF_CONSTANT,
            id,
            direction: 0x4000, // 90 deg (X-axis steering wheel)
            trigger: FfTrigger {
                button: 0,
                interval: 0,
            },
            replay: FfReplay {
                length: 0,
                delay: 0,
            },
            _pad: 0,
            u: FfEffectUnion {
                _raw: [0u8; std::mem::size_of::<FfPeriodicEffectLayout>()],
            },
        };
        eff.u.constant = FfConstantEffect {
            level,
            envelope: FfEnvelope {
                attack_length: 0,
                attack_level: 0,
                fade_length: 0,
                fade_level: 0,
            },
        };
        eff
    }

    pub(super) fn make_rumble_effect(id: i16, strong: u16, weak: u16) -> FfEffectConstant {
        let mut eff = FfEffectConstant {
            kind: FF_RUMBLE,
            id,
            direction: 0,
            trigger: FfTrigger {
                button: 0,
                interval: 0,
            },
            replay: FfReplay {
                length: 1_000,
                delay: 0,
            },
            _pad: 0,
            u: FfEffectUnion {
                _raw: [0u8; std::mem::size_of::<FfPeriodicEffectLayout>()],
            },
        };
        eff.u.rumble = FfRumbleEffect {
            strong_magnitude: strong,
            weak_magnitude: weak,
        };
        eff
    }
}

// =================================================================================================
// Linux native backend: `/dev/input/event*` `EVIOCSFF` `FF_CONSTANT`
// =================================================================================================
#[cfg(target_os = "linux")]
mod linux {
    use std::ffi::{c_int, c_ulong, c_void};
    use std::fs::{File, OpenOptions};
    use std::io::Write;
    use std::os::fd::AsRawFd;

    use super::linux_abi::{
        FF_CONSTANT, FF_RUMBLE, FfEffectConstant, make_constant_effect, make_rumble_effect,
    };
    use super::{ConstantForceBackend, compute_linux_ff_level};

    const EV_FF: u16 = 0x15;
    const FF_AUTOCENTER: u16 = 0x61;
    /// `_IOW('E', 0x80, struct ff_effect)` (`0x4030_4580` on 64-bit, `0x402C_4580` on 32-bit).
    const EVIOCSFF: c_ulong =
        0x4000_4580 | ((std::mem::size_of::<FfEffectConstant>() as c_ulong) << 16);
    const EVIOCRMFF: c_ulong = 0x4004_4581; // _IOW('E', 0x81, int)
    const EVIOCGNAME_256: c_ulong = 0x8100_4506; // _IOC(_IOC_READ, 'E', 0x06, 256)
    const EVIOCGBIT_FF_16: c_ulong = 0x8010_4535; // _IOC(_IOC_READ, 'E', 0x20 + EV_FF, 16)
    const FF_GAIN: u16 = 0x60;
    const EINTR_ERRNO: i32 = 4;
    const EAGAIN_ERRNO: i32 = 11;
    const EBUSY_ERRNO: i32 = 16;

    #[repr(C)]
    struct InputEvent {
        tv_sec: isize,
        tv_usec: isize,
        kind: u16,
        code: u16,
        value: i32,
    }

    unsafe extern "C" {
        fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
    }

    fn read_evdev_name(fd: c_int, fallback: &str) -> String {
        let mut buf = [0u8; 256];
        // SAFETY: `EVIOCGNAME_256` writes at most 256 bytes into `buf`.
        let rc = unsafe { ioctl(fd, EVIOCGNAME_256, buf.as_mut_ptr().cast::<c_void>()) };
        if rc > 0 {
            let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            let s = String::from_utf8_lossy(&buf[..end]).trim().to_string();
            if !s.is_empty() {
                return s;
            }
        }
        format!("Linux evdev {fallback}")
    }

    fn write_ff_event(file: &mut File, code: u16, value: i32) -> bool {
        let ev = InputEvent {
            tv_sec: 0,
            tv_usec: 0,
            kind: EV_FF,
            code,
            value,
        };
        // SAFETY: `InputEvent` is a POD C struct matching `struct input_event`.
        let bytes = unsafe {
            std::slice::from_raw_parts(
                (&ev as *const InputEvent).cast::<u8>(),
                std::mem::size_of::<InputEvent>(),
            )
        };
        file.write_all(bytes).is_ok()
    }

    pub(super) struct LinuxEvdevConstantForce {
        name: String,
        file: File,
        effect_id: i16,
        playing: bool,
    }

    impl LinuxEvdevConstantForce {
        pub(super) fn probe(preferred_name: Option<&str>) -> Option<Self> {
            let entries = std::fs::read_dir("/dev/input").ok()?;
            let mut paths: Vec<(u32, String, std::path::PathBuf)> = Vec::new();
            for entry in entries.flatten() {
                let path = entry.path();
                let Some(fname) = path.file_name().and_then(|s| s.to_str()) else {
                    continue;
                };
                let Some(num_str) = fname.strip_prefix("event") else {
                    continue;
                };
                if let Ok(num) = num_str.parse::<u32>() {
                    paths.push((num, fname.to_string(), path));
                }
            }
            paths.sort_by_key(|(num, _, _)| *num);

            // Collect all `FF_CONSTANT`-capable candidates (`O_WRONLY` so we never allocate an
            // unread kernel input event ring buffer, `AX5-4`), prioritizing exact then substring
            // matches via shared `rank_ffb_device_match` (`A6-O1-9`).
            let mut candidates: Vec<(u8, String, File, bool)> = Vec::new();
            for (_, fname, path) in paths {
                let Ok(file) = OpenOptions::new().write(true).open(&path) else {
                    continue;
                };
                let mut ff_bits = [0u8; 16];
                // SAFETY: `EVIOCGBIT_FF_16` writes at most 16 bytes into `ff_bits`.
                let rc = unsafe {
                    ioctl(
                        file.as_raw_fd(),
                        EVIOCGBIT_FF_16,
                        ff_bits.as_mut_ptr().cast::<c_void>(),
                    )
                };
                if rc < 0 {
                    continue;
                }
                let bit = usize::from(FF_CONSTANT);
                if (ff_bits[bit / 8] & (1u8 << (bit % 8))) == 0 {
                    continue;
                }
                let gain_bit = usize::from(FF_GAIN);
                let supports_gain =
                    gain_bit / 8 < ff_bits.len() && (ff_bits[gain_bit / 8] & (1u8 << (gain_bit % 8))) != 0;
                let dev_name = read_evdev_name(file.as_raw_fd(), &fname);
                let rank = 3u8.saturating_sub(super::rank_ffb_device_match(&dev_name, preferred_name));
                candidates.push((rank, dev_name, file, supports_gain));
            }
            candidates.sort_by_key(|(rank, _, _, _)| *rank);

            for (_, dev_name, mut file, supports_gain) in candidates {
                let mut eff = make_constant_effect(-1, 0);
                // SAFETY: `EVIOCSFF` reads and updates `eff.id` in place (`sizeof == 48`).
                if unsafe {
                    ioctl(
                        file.as_raw_fd(),
                        EVIOCSFF,
                        (&mut eff as *mut FfEffectConstant).cast::<c_void>(),
                    )
                } >= 0
                {
                    if supports_gain {
                        let _ = write_ff_event(&mut file, FF_GAIN, 0xffff);
                    }
                    return Some(Self {
                        name: dev_name,
                        file,
                        effect_id: eff.id,
                        playing: false,
                    });
                }
            }
            None
        }

        fn send_play(&mut self, value: i32) -> bool {
            write_ff_event(&mut self.file, self.effect_id as u16, value)
        }
    }

    impl ConstantForceBackend for LinuxEvdevConstantForce {
        fn device_name(&self) -> &str {
            &self.name
        }

        fn set_constant_force(&mut self, di_magnitude: i32) -> bool {
            let mut eff = make_constant_effect(self.effect_id, compute_linux_ff_level(di_magnitude));
            // Retry transient `EINTR`/`EAGAIN`/`EBUSY` instead of permanently killing the wheel
            // FFB worker thread (`AX5-4`).
            let mut uploaded = false;
            for _ in 0..3 {
                // SAFETY: Valid open evdev fd and 48-byte `ff_effect` struct.
                let rc = unsafe {
                    ioctl(
                        self.file.as_raw_fd(),
                        EVIOCSFF,
                        (&mut eff as *mut FfEffectConstant).cast::<c_void>(),
                    )
                };
                if rc >= 0 {
                    uploaded = true;
                    break;
                }
                let errno = std::io::Error::last_os_error().raw_os_error();
                if matches!(errno, Some(EINTR_ERRNO | EAGAIN_ERRNO | EBUSY_ERRNO)) {
                    continue;
                }
                return false;
            }
            if !uploaded {
                // Transient busy across retries: keep worker alive and try again next tick.
                return true;
            }
            if !self.playing {
                if !self.send_play(1) {
                    let errno = std::io::Error::last_os_error().raw_os_error();
                    return matches!(errno, Some(EINTR_ERRNO | EAGAIN_ERRNO | EBUSY_ERRNO));
                }
                self.playing = true;
            }
            true
        }

        fn stop(&mut self) {
            if self.playing {
                let _ = self.send_play(0);
                self.playing = false;
            }
        }

        fn set_autocenter(&mut self, enabled: bool) {
            let _ = write_ff_event(
                &mut self.file,
                FF_AUTOCENTER,
                if enabled { 0xffff } else { 0 },
            );
        }
    }

    impl Drop for LinuxEvdevConstantForce {
        fn drop(&mut self) {
            self.stop();
            // SAFETY: Removes uploaded effect ID on drop (`c_ulong` matches variadic ioctl ABI).
            let _ = unsafe {
                ioctl(
                    self.file.as_raw_fd(),
                    EVIOCRMFF,
                    c_int::from(self.effect_id) as isize as c_ulong,
                )
            };
        }
    }

    /// Zero-dependency Linux `evdev` `FF_RUMBLE` fallback for gamepads when no signed
    /// `FF_CONSTANT` steering wheel is connected (replaces `gilrs::ff` on Linux).
    pub(crate) struct LinuxEvdevRumble {
        devpath: std::path::PathBuf,
        file: File,
        effect_id: i16,
        playing: bool,
    }

    impl LinuxEvdevRumble {
        pub(crate) fn probe_path(path: &std::path::Path) -> Option<Self> {
            let mut file = OpenOptions::new().write(true).open(path).ok()?;
            let mut ff_bits = [0u8; 16];
            // SAFETY: `EVIOCGBIT_FF_16` writes at most 16 bytes into `ff_bits`.
            let rc = unsafe {
                ioctl(
                    file.as_raw_fd(),
                    EVIOCGBIT_FF_16,
                    ff_bits.as_mut_ptr().cast::<c_void>(),
                )
            };
            if rc < 0 {
                return None;
            }
            let rumble_bit = usize::from(FF_RUMBLE);
            let supports_rumble = (ff_bits[rumble_bit / 8] & (1u8 << (rumble_bit % 8))) != 0;
            if !supports_rumble {
                return None;
            }
            let gain_bit = usize::from(FF_GAIN);
            let supports_gain = (ff_bits[gain_bit / 8] & (1u8 << (gain_bit % 8))) != 0;
            let mut eff = make_rumble_effect(-1, 0, 0);
            // SAFETY: Valid `O_WRONLY` evdev fd and 48-byte `ff_effect` struct.
            let up_rc = unsafe {
                ioctl(
                    file.as_raw_fd(),
                    EVIOCSFF,
                    (&mut eff as *mut FfEffectConstant).cast::<c_void>(),
                )
            };
            if up_rc < 0 || eff.id < 0 {
                return None;
            }
            if supports_gain {
                let _ = write_ff_event(&mut file, FF_GAIN, 0xffff);
            }
            Some(Self {
                devpath: path.to_path_buf(),
                file,
                effect_id: eff.id,
                playing: false,
            })
        }

        pub(crate) fn device_path(&self) -> &std::path::Path {
            &self.devpath
        }

        pub(crate) fn set_rumble(&mut self, strong_gain: f32, weak_gain: f32) -> bool {
            let strong = if strong_gain.is_finite() {
                (strong_gain.clamp(0.0, 1.0) * f32::from(u16::MAX)).round() as u16
            } else {
                0
            };
            let weak = if weak_gain.is_finite() {
                (weak_gain.clamp(0.0, 1.0) * f32::from(u16::MAX)).round() as u16
            } else {
                0
            };
            let mut eff = make_rumble_effect(self.effect_id, strong, weak);
            // SAFETY: Valid open evdev fd and 48-byte `ff_effect` struct.
            let rc = unsafe {
                ioctl(
                    self.file.as_raw_fd(),
                    EVIOCSFF,
                    (&mut eff as *mut FfEffectConstant).cast::<c_void>(),
                )
            };
            if rc < 0 {
                let errno = std::io::Error::last_os_error().raw_os_error();
                return matches!(errno, Some(EINTR_ERRNO | EAGAIN_ERRNO | EBUSY_ERRNO));
            }
            if !self.playing {
                if !write_ff_event(&mut self.file, self.effect_id as u16, 1) {
                    let errno = std::io::Error::last_os_error().raw_os_error();
                    return matches!(errno, Some(EINTR_ERRNO | EAGAIN_ERRNO | EBUSY_ERRNO));
                }
                self.playing = true;
            }
            true
        }

        pub(crate) fn stop(&mut self) {
            if self.playing {
                let _ = write_ff_event(&mut self.file, self.effect_id as u16, 0);
                self.playing = false;
            }
        }
    }

    impl Drop for LinuxEvdevRumble {
        fn drop(&mut self) {
            self.stop();
            // SAFETY: Removes uploaded effect ID on drop.
            let _ = unsafe {
                ioctl(
                    self.file.as_raw_fd(),
                    EVIOCRMFF,
                    c_int::from(self.effect_id) as isize as c_ulong,
                )
            };
        }
    }
}

#[cfg(target_os = "linux")]
pub(crate) use linux::LinuxEvdevRumble;

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    struct MockWheel {
        log: Arc<Mutex<Vec<i32>>>,
        stops: Arc<Mutex<usize>>,
        autocenter: Arc<Mutex<Option<bool>>>,
    }

    impl ConstantForceBackend for MockWheel {
        fn device_name(&self) -> &str {
            "Mock Direct-Drive Wheel"
        }

        fn set_constant_force(&mut self, di_magnitude: i32) -> bool {
            self.log.lock().unwrap().push(di_magnitude);
            true
        }

        fn stop(&mut self) {
            *self.stops.lock().unwrap() += 1;
        }

        fn set_autocenter(&mut self, enabled: bool) {
            *self.autocenter.lock().unwrap() = Some(enabled);
        }
    }

    #[test]
    fn rr3_signed_constant_force_preserves_direction_and_streams_high_cadence() {
        // Sign preservation across DirectInput, Linux evdev, and HID PID wire formats.
        assert_eq!(compute_constant_force_magnitude(0.65), 6_500);
        assert_eq!(compute_constant_force_magnitude(-0.65), -6_500);
        assert_eq!(compute_constant_force_magnitude(1.8), 10_000);
        assert_eq!(compute_constant_force_magnitude(-1.8), -10_000);
        assert_eq!(compute_constant_force_magnitude(f32::NAN), 0);

        assert_eq!(compute_linux_ff_level(10_000), 32_767);
        assert_eq!(compute_linux_ff_level(-10_000), -32_767);
        assert_eq!(compute_linux_ff_level(0), 0);

        let pkt_pos = encode_hid_pid_constant_force(4_200);
        let pkt_neg = encode_hid_pid_constant_force(-4_200);
        assert_eq!(pkt_pos[0..2], [0x05, 0x01]);
        assert_eq!(i16::from_le_bytes([pkt_pos[2], pkt_pos[3]]), 4_200);
        assert_eq!(i16::from_le_bytes([pkt_neg[2], pkt_neg[3]]), -4_200);

        // High-cadence signed streaming through `ConstantForceController` worker thread.
        let log = Arc::new(Mutex::new(Vec::<i32>::new()));
        let stops = Arc::new(Mutex::new(0usize));
        let wheel = Box::new(MockWheel {
            log: Arc::clone(&log),
            stops: Arc::clone(&stops),
            autocenter: Arc::new(Mutex::new(None)),
        });
        let ctrl = ConstantForceController::with_backend(wheel, 500);
        assert!(ctrl.is_connected());
        assert_eq!(ctrl.device_name(), Some("Mock Direct-Drive Wheel"));
        assert_eq!(ctrl.rate_hz(), 500);
        ctrl.set_rate_hz(400);
        assert_eq!(ctrl.rate_hz(), 400);

        // Push opposing left/right torque values rapidly (faster than the old 35 ms rumble cap).
        for step in [-7_500, -3_200, 2_400, 8_100, -5_000] {
            ctrl.set_target_magnitude(step);
            thread::sleep(Duration::from_millis(8));
        }
        assert!(ctrl.updates_sent() >= 2, "worker must stream multiple high-cadence updates");
        assert_eq!(ctrl.last_commanded_magnitude(), -5_000);
        ctrl.stop();
        thread::sleep(Duration::from_millis(10));
        assert_eq!(ctrl.last_commanded_magnitude(), 0);
        drop(ctrl);

        let recorded = log.lock().unwrap();
        assert!(
            recorded.iter().any(|&v| v < -2_000) && recorded.iter().any(|&v| v > 2_000),
            "constant-force wheel must receive BOTH positive and negative signed torque: {recorded:?}"
        );
        assert_eq!(*recorded.last().unwrap(), 0, "stop/drop must zero motor torque");
        assert!(*stops.lock().unwrap() >= 1, "stop/drop must invoke backend stop()");

        // RR2-1: Linux `<linux/input.h>` `struct ff_effect` ABI verification:
        // `u` union must sit at byte offset 16 (not 14!), total size 48 B on 64-bit, and
        // `level` must land at exact bytes `[16..18]` with zeroed trailing bytes.
        let eff = linux_abi::make_constant_effect(7, -12_345);
        #[cfg(target_pointer_width = "64")]
        assert_eq!(std::mem::size_of_val(&eff), 48);
        assert_eq!(std::mem::offset_of!(linux_abi::FfEffectConstant, u), 16);
        let raw = unsafe {
            std::slice::from_raw_parts(
                (&eff as *const linux_abi::FfEffectConstant).cast::<u8>(),
                std::mem::size_of_val(&eff),
            )
        };
        assert_eq!(u16::from_ne_bytes([raw[0], raw[1]]), linux_abi::FF_CONSTANT);
        assert_eq!(i16::from_ne_bytes([raw[2], raw[3]]), 7);
        assert_eq!(u16::from_ne_bytes([raw[4], raw[5]]), 0x4000);
        assert_eq!(&raw[6..16], &[0u8; 10]);
        assert_eq!(i16::from_ne_bytes([raw[16], raw[17]]), -12_345);
        assert!(
            raw[18..].iter().all(|&b| b == 0),
            "envelope and union tail bytes must stay initialized to 0: {:?}",
            &raw[18..]
        );
    }

    #[test]
    fn stage1b4_if_m2_ffb_rate_zero_sync_low_hz_and_default_1000() {
        // Retail NGP.dll!0x1008ddc0 / 0x10099705 / 0x10099817:
        // default 1000 Hz, 0 = synchronous/disabled thread, 1..=1000 Hz with no 60 Hz floor.
        assert_eq!(
            DEFAULT_FFB_RATE_HZ, 1_000,
            "IF-M2: NGP default [NGP] ffbRate must be 1000 Hz"
        );

        let log_sync = Arc::new(Mutex::new(Vec::<i32>::new()));
        let stops_sync = Arc::new(Mutex::new(0usize));
        let ctrl_sync = ConstantForceController::with_backend(
            Box::new(MockWheel {
                log: Arc::clone(&log_sync),
                stops: Arc::clone(&stops_sync),
                autocenter: Arc::new(Mutex::new(None)),
            }),
            0,
        );
        assert!(ctrl_sync.is_connected());
        assert_eq!(ctrl_sync.rate_hz(), 0, "IF-M2: ffbRate=0 must keep rate_hz() == 0 (sync)");
        // Synchronous delivery executes immediately on the caller thread with zero sleep.
        ctrl_sync.set_target_magnitude(-4_500);
        assert_eq!(
            *log_sync.lock().unwrap(),
            vec![-4_500],
            "IF-M2: ffbRate=0 must synchronously deliver constant force without sleeping for a worker"
        );
        ctrl_sync.set_target_magnitude(3_250);
        assert_eq!(*log_sync.lock().unwrap(), vec![-4_500, 3_250]);
        ctrl_sync.stop();
        assert_eq!(ctrl_sync.last_commanded_magnitude(), 0);
        assert!(*stops_sync.lock().unwrap() >= 1);
        drop(ctrl_sync);

        let log_low = Arc::new(Mutex::new(Vec::<i32>::new()));
        let stops_low = Arc::new(Mutex::new(0usize));
        let ctrl_low = ConstantForceController::with_backend(
            Box::new(MockWheel {
                log: Arc::clone(&log_low),
                stops: Arc::clone(&stops_low),
                autocenter: Arc::new(Mutex::new(None)),
            }),
            30,
        );
        assert_eq!(
            ctrl_low.rate_hz(),
            30,
            "IF-M2: valid NGP ffbRate in 1..59 Hz must NOT be clamped up to 60 Hz"
        );
        ctrl_low.set_rate_hz(1);
        assert_eq!(ctrl_low.rate_hz(), 1, "IF-M2: 1 Hz is the valid NGP minimum async rate");
        ctrl_low.set_rate_hz(2_500);
        assert_eq!(ctrl_low.rate_hz(), 1_000, "IF-M2: rates above 1000 Hz clamp to 1000 Hz");
        drop(ctrl_low);
    }

    #[test]
    fn stage1d_b3_ffb_3stage_test_sequence_matches_retail_0x004c5c30() {
        let mut seq = FfbTestSequence::default();
        assert!(!seq.is_active());
        assert_eq!(seq.stage(), FfbTestStage::Idle);
        let ffb = rbr_physics::FfbSettings::default();
        assert_eq!(seq.step(0.1, 0.5, &ffb), None);

        seq.start();
        assert!(seq.is_active());
        assert_eq!(seq.stage(), FfbTestStage::Left);
        let (f1, m1) = seq.step(0.25, 0.4, &ffb).unwrap();
        assert!((f1 - (-1.0)).abs() < 1e-6 && m1 == -10_000);

        // Advance past 2.0 s into Stage 2 (Right).
        for _ in 0..9 {
            let _ = seq.step(0.2, 0.4, &ffb);
        }
        assert_eq!(seq.stage(), FfbTestStage::Right);
        let (f2, m2) = seq.step(0.2, 0.4, &ffb).unwrap();
        assert!((f2 - 1.0).abs() < 1e-6 && m2 == 10_000);

        // Advance past 4.0 s into Stage 3 (Center spring proportional to -steer).
        for _ in 0..10 {
            let _ = seq.step(0.2, 0.4, &ffb);
        }
        assert_eq!(seq.stage(), FfbTestStage::Center);
        let (f3, m3) = seq.step(0.2, 0.6, &ffb).unwrap();
        assert!((f3 - (-0.6)).abs() < 1e-5 && m3 == -6_000);

        // `A6-O6-4` (`RBR!0x004c5c9c` + `0x004c5fc8`): retail double-negates Stage 3 on `INVERSE`
        // (`invert: true`), canceling polarity on Stage 3 (`-0.6`) while Stage 1/2 still flip!
        let inv_ffb = rbr_physics::FfbSettings {
            invert: true,
            ..ffb
        };
        let (f3_inv, m3_inv) = seq.step(0.2, 0.6, &inv_ffb).unwrap();
        assert!(
            (f3_inv - (-0.6)).abs() < 1e-5 && m3_inv == -6_000,
            "A6-O6-4: Stage 3 Center double-negation cancels INVERSE (got f={f3_inv}, m={m3_inv})"
        );
        let mut seq_inv1 = FfbTestSequence::default();
        seq_inv1.start();
        let (f1_inv, m1_inv) = seq_inv1.step(0.2, 0.0, &inv_ffb).unwrap();
        assert!(
            (f1_inv - 1.0).abs() < 1e-5 && m1_inv == 10_000,
            "Stage 1 Left must still flip sign on INVERSE (got f={f1_inv}, m={m1_inv})"
        );

        // `A6-O3-3` (`RBR!0x004c5de0`, `0x005407b2`, `0x004c5f90`): `FF_TEST` still outputs
        // diagnostic pulses when `FRCFEEDBK = OFF` (`enabled: false`), honoring `gain`/`invert`.
        let mut seq_off = FfbTestSequence::default();
        seq_off.start();
        let ffb_off = rbr_physics::FfbSettings {
            enabled: false,
            gain: 0.75,
            invert: false,
            ..ffb
        };
        let (f_off, m_off) = seq_off.step(0.2, 0.0, &ffb_off).unwrap();
        assert!(
            (f_off - (-0.75)).abs() < 1e-5 && m_off == -7_500,
            "A6-O3-3: FF_TEST must run when FRCFEEDBK=OFF (got f={f_off}, m={m_off})"
        );

        // Advance past 6.0 s -> finishes cleanly.
        for _ in 0..10 {
            let _ = seq.step(0.2, 0.0, &ffb);
        }
        assert!(!seq.is_active());
        assert_eq!(seq.stage(), FfbTestStage::Idle);
    }

    #[test]
    fn bundle3_audit_p8_impact_ffb_mass_scaled_0x00491480_tyre_bump_0x00491520_and_autocenter() {
        // 1. NGP mass-scaled impact thresholds (`car_mass = 1230 kg` -> `mass_scale = 0.87822`).
        let mut st = ImpactFfbState::default();
        // Below rumble threshold (`800 * 0.87822 = 702.576 N*s`) -> no rumble.
        st.on_car_damage(650.0, 1230.0);
        assert_eq!(st.rumble_timer_s, 0.0);
        assert_eq!(st.heavy_jolt, 0.0);

        // `750 N*s > 702.576` -> rumble hold timer clamped to `0.2 s` (`750 * 1e-4 = 0.075 -> 0.2`).
        st.on_car_damage(750.0, 1230.0);
        assert!((st.rumble_timer_s - 0.2).abs() < 1e-5);
        assert_eq!(st.heavy_jolt, 0.0);

        // `5000 N*s > 4000 * 0.87822 (3512.88)` -> heavy jolt > 0 and 0.5 s cooldown!
        st.on_car_damage(5000.0, 1230.0);
        assert!(st.heavy_jolt > 0.20 && st.heavy_jolt < 0.25);
        assert!((st.jolt_cooldown_s - 0.5).abs() < 1e-5);
        assert!((st.rumble_timer_s - 0.5).abs() < 1e-5);

        // First step consumes heavy_jolt (`0x004918c0`) and outputs active rumble gain `0.5`.
        let (j1, r1) = st.step(0.2);
        assert!(j1 > 0.20 && (r1 - 0.5).abs() < 1e-5);
        assert_eq!(st.heavy_jolt, 0.0);

        // Second heavy hit at `t = 0.2 s` (within 0.5 s cooldown) must be suppressed!
        st.on_car_damage(6000.0, 1230.0);
        assert_eq!(st.heavy_jolt, 0.0, "0x004914d2: jolt cooldown must suppress repeat within 0.5 s");

        // Advance past remaining 0.3 s cooldown -> next hit fires!
        let _ = st.step(0.2);
        let _ = st.step(0.2);
        st.on_car_damage(6000.0, 1230.0);
        assert!(st.heavy_jolt > 0.30, "heavy jolt must fire once 0.5 s cooldown elapses");

        // 2. `0x00491520` (`OnTyreNoise`): rear wheel (`idx >= 2`) ignored; front (`idx < 2`) `> 2.5` sets `0.3 s`.
        st.reset();
        st.on_tyre_bump(2, 4.0);
        assert_eq!(st.rumble_timer_s, 0.0);
        st.on_tyre_bump(0, 2.5);
        assert_eq!(st.rumble_timer_s, 0.0);
        st.on_tyre_bump(1, 2.6);
        assert!((st.rumble_timer_s - 0.3).abs() < 1e-5);

        // 3. `0x004cb6f0` (`FF_AUTOCENTER`): propagates through `ConstantForceController` to backend.
        let autocenter = Arc::new(Mutex::new(None));
        let wheel = Box::new(MockWheel {
            log: Arc::new(Mutex::new(Vec::new())),
            stops: Arc::new(Mutex::new(0)),
            autocenter: Arc::clone(&autocenter),
        });
        let ctrl = ConstantForceController::with_backend(wheel, 0);
        ctrl.set_autocenter(true);
        assert_eq!(*autocenter.lock().unwrap(), Some(true));
        ctrl.set_autocenter(false);
        assert_eq!(*autocenter.lock().unwrap(), Some(false));
    }

    #[test]
    fn stage1d_b4_windows_dinput8_abi_constants_and_struct_sizes() {
        use super::dinput_abi::*;
        assert_eq!(GUID_CONSTANT_FORCE.data1, 0x1354_1C20);
        assert_eq!(GUID_CONSTANT_FORCE.data2, 0x8E33);
        assert_eq!(GUID_CONSTANT_FORCE.data3, 0x11D0);
        assert_eq!(GUID_CONSTANT_FORCE.data4, [0x9A, 0xD0, 0x00, 0xA0, 0xC9, 0xA0, 0x6E, 0x35]);
        assert_eq!(IID_IDIRECTINPUT8W.data1, 0xBF79_8031);
        assert_eq!(GUID_XAXIS.data1, 0xA36D_02E0);
        assert_eq!(DIEP_RETAIL_SET_START, 0x2000_0140);
        assert_eq!(DIPROP_AUTOCENTER_ID, 9);
        let ac_on = make_autocenter_prop(true);
        let ac_off = make_autocenter_prop(false);
        assert_eq!(ac_on.diph.dw_size, 20);
        assert_eq!(ac_on.diph.dw_header_size, 16);
        assert_eq!(ac_on.dw_data, 1);
        assert_eq!(ac_off.dw_data, 0);
        assert_eq!(std::mem::size_of::<DiConstantForce>(), 4);
        // On 64-bit targets `DIEFFECT` is 80 B (56 B on 32-bit); never hardcode 56!
        let expected_eff_sz = if std::mem::size_of::<usize>() == 8 { 80 } else { 56 };
        assert_eq!(std::mem::size_of::<DiEffect>(), expected_eff_sz);

        // Verify Linux `FF_RUMBLE` (`0x50`) effect struct ABI matches `struct ff_effect` cleanly.
        let rumb = linux_abi::make_rumble_effect(-1, 0x8000, 0x4000);
        assert_eq!(rumb.kind, linux_abi::FF_RUMBLE);
        assert_eq!(rumb.id, -1);
        assert_eq!(rumb.replay.length, 1_000);
        // SAFETY: `make_rumble_effect` initializes the `rumble` union variant.
        let rumb_u = unsafe { rumb.u.rumble };
        assert_eq!(rumb_u.strong_magnitude, 0x8000);
        assert_eq!(rumb_u.weak_magnitude, 0x4000);
    }

    #[test]
    fn outer_r1_a6_rank_ffb_device_match_prefers_exact_then_substring() {
        // A6-O1-1: shared ranking logic used by Windows DI8 & macOS ForceFeedback probes.
        assert_eq!(
            super::rank_ffb_device_match("Moza R9 Base", Some("moza r9 base")),
            3
        );
        assert_eq!(
            super::rank_ffb_device_match("MOZA R9 Wheel Base", Some("Moza R9")),
            2
        );
        assert_eq!(
            super::rank_ffb_device_match("Logitech G29 Driving Force", Some("Moza R9")),
            1
        );
        assert_eq!(super::rank_ffb_device_match("Logitech G29", None), 1);
        assert_eq!(super::rank_ffb_device_match("   ", Some("Moza R9")), 0);
    }
}
