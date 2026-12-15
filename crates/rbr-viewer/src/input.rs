//! Unified native gamepad / steering wheel & pedal input (`gilrs`) merged with keyboard controls.
//!
//! Provenance: rbr_sse_non4gb:0x004cbf50, rbr_sse_non4gb:0x004ccfc0, rbr_sse_non4gb:0x0048b310, rbr_sse_non4gb:0x0048af90, rbr_sse_non4gb:0x0048a4e0, rbr_sse_non4gb:0x004c6b40, rbr_sse_non4gb:0x00537a80, rbr_sse_non4gb:0x005929a0, rbr_sse_non4gb:0x0057b420, ngp_dll:0x1003c410, ngp_dll:0x100646b0, ngp_dll:0x1008ddc0
//!
//! Supports DualSense, Xbox, Switch Pro, and USB racing wheels/pedals across macOS, Linux, and
//! Windows, gracefully falling back to keyboard-only mode if HID access is unavailable.

use std::collections::{HashMap, HashSet, VecDeque};
use std::path::Path;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

#[cfg(not(target_os = "linux"))]
use gilrs::ff::{BaseEffect, BaseEffectType, Effect, EffectBuilder, Repeat, Replay, Ticks};
#[cfg(not(target_os = "linux"))]
use gilrs::{Axis, Button, EventType, GamepadId, Gilrs, GilrsBuilder};
#[cfg(target_os = "linux")]
use crate::ffb::LinuxEvdevRumble;
use crate::ffb::{ConstantForceController, DEFAULT_FFB_RATE_HZ, DI_FF_NOMINALMAX, ImpactFfbState};
use rbr_formats::ini::{
    IniDoc, InputFilterConfig, InputSettings, load_ngp_ini_settings, parse_input_filter_ini,
    parse_input_ini,
};
use rbr_formats::profile::{BindAction, ControlBindings};
use rbr_formats::sim_rig::{
    AxisBinding, ButtonBinding, HShifterConfig, HShifterMode, HidAxisId, HidButtonId, HidDeviceKey,
    JoyAction, JoyToKeyBinding, JoyTriggerType, MappedAxis, MappedButton, RbrControlsCarEntry,
    RbrControlsEngagement, SimRigAxisKind, SimRigClutchBite, SimRigConfig,
};
use rbr_physics::{CarInputs, ClutchBiteMode};
use winit::keyboard::KeyCode;

/// Maximum `[NGP] inputRate` polling frequency (`1000 Hz`, `0x3e8` in `NGP.dll!0x1008e380`).
pub const MAX_NGP_INPUT_RATE_HZ: u32 = 1000;
/// `NgpControlPacket::flags` bit 0: sequential shift-up pulse (`NGP.dll!0x1008ea30`).
pub const NGP_CTRL_FLAG_SHIFT_UP: u32 = 0x01;
/// `NgpControlPacket::flags` bit 1: sequential shift-down pulse (`NGP.dll!0x1008ea30`).
pub const NGP_CTRL_FLAG_SHIFT_DOWN: u32 = 0x02;
/// `NgpControlPacket::flags` bit 2: H-shifter target gear engaged (`target_gear = raw_gear - 1`).
pub const NGP_CTRL_FLAG_HSHIFTER_GEAR: u32 = 0x04;
/// `NgpControlPacket::flags` bit 4 (`0x10`, from `dl & 0x20`).
pub const NGP_CTRL_FLAG_AUX_10: u32 = 0x10;
/// `NgpControlPacket::flags` bit 5 (`0x20`, from `dl & 0x40`).
pub const NGP_CTRL_FLAG_AUX_20: u32 = 0x20;

/// Exact 32-byte control handoff packet packed by `NGP_AsyncInputThread::DispatchControlPacket`
/// (`NGP.dll!0x1008ea30`), carrying analog axes, discrete shift flags, H-shifter gear index, and
/// look-back state across the async input -> physics thread boundary.
///
/// Provenance: ngp_dll:0x1008ea30
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct NgpControlPacket {
    /// `+0x00`: Throttle axis `[0, 1]` (`movups` from `[CSigCarControl+0x18]`).
    pub throttle: f32,
    /// `+0x04`: Brake axis `[0, 1]` (`[CSigCarControl+0x1c]`).
    pub brake: f32,
    /// `+0x08`: Handbrake axis `[0, 1]` (`[CSigCarControl+0x20]`).
    pub handbrake: f32,
    /// `+0x0c`: Clutch axis `[0, 1]` (`[CSigCarControl+0x24]`).
    pub clutch: f32,
    /// `+0x10`: Steering axis `[-1, 1]` (`[CSigCarControl+0x14]`, also `xchg [esi+0x164]`).
    pub steer: f32,
    /// `+0x14`: Discrete shift & aux bitmask (`0x01` up, `0x02` down, `0x04` H-shifter, `0x10`/`0x20` aux).
    pub flags: u32,
    /// `+0x18`: H-shifter target gear (`raw_gear - 1`, default `0`, gated by `flags & 0x04`).
    pub target_gear: i32,
    /// `+0x1c`: Look-back state bitmask (`[CSigCarControl+0x04]`).
    pub lookback_flags: u32,
}

impl NgpControlPacket {
    /// Packs a control packet with NGP's exact 32-byte field layout & duplicate H-shifter gear
    /// suppression (`target_gear == current_gear` clears `NGP_CTRL_FLAG_HSHIFTER_GEAR`,
    /// `NGP.dll!0x1008ea30` -> `0x100610c0`).
    ///
    /// Provenance: ngp_dll:0x1008ea30
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn pack(
        steer: f32,
        throttle: f32,
        brake: f32,
        handbrake: f32,
        clutch: f32,
        shift_up: bool,
        shift_down: bool,
        raw_hshifter_gear_1based: u8,
        current_gear_0based: i32,
        raw_aux_bits: u8,
        lookback_flags: u32,
    ) -> Self {
        let mut flags = 0u32;
        if shift_up {
            flags |= NGP_CTRL_FLAG_SHIFT_UP;
        }
        if shift_down {
            flags |= NGP_CTRL_FLAG_SHIFT_DOWN;
        }
        let target_gear = if raw_hshifter_gear_1based != 0 {
            let tg = i32::from(raw_hshifter_gear_1based) - 1;
            if tg != current_gear_0based {
                flags |= NGP_CTRL_FLAG_HSHIFTER_GEAR;
            }
            tg
        } else {
            0
        };
        if (raw_aux_bits & 0x20) != 0 {
            flags |= NGP_CTRL_FLAG_AUX_10;
        }
        if (raw_aux_bits & 0x40) != 0 {
            flags |= NGP_CTRL_FLAG_AUX_20;
        }
        Self {
            throttle,
            brake,
            handbrake,
            clutch,
            steer,
            flags,
            target_gear,
            lookback_flags,
        }
    }
}

/// Retail NGP `[NGP] inputRate` (`0..=1000` Hz) control packet staging & lock-free atomic steering
/// handoff (`NGP.dll!0x1008e380`, `0x1008ea30`):
/// - `rate_hz == 0`: strictly synchronous (`async_enabled == false`).
/// - `rate_hz in 1..=1000`: stages lossless discrete-edge control packets and publishes lock-free
///   atomic steering (`xchg [esi+0x164], steer_bits`) without spawning an idle sleeper thread.
///
/// Provenance: ngp_dll:0x1008e380, ngp_dll:0x1008ea30
pub struct AsyncInputPoller {
    rate_hz: u32,
    async_enabled: bool,
    steer_bits: Arc<AtomicU32>,
    queue: Arc<Mutex<VecDeque<NgpControlPacket>>>,
}

impl AsyncInputPoller {
    #[must_use]
    pub fn new(rate_hz: u32, enable_async: bool) -> Self {
        let rate_hz = rate_hz.min(MAX_NGP_INPUT_RATE_HZ);
        let steer_bits = Arc::new(AtomicU32::new(0.0f32.to_bits()));
        let queue = Arc::new(Mutex::new(VecDeque::with_capacity(32)));
        Self {
            rate_hz,
            async_enabled: rate_hz > 0 && enable_async,
            steer_bits,
            queue,
        }
    }

    #[must_use]
    #[cfg_attr(not(test), allow(dead_code))]
    pub const fn rate_hz(&self) -> u32 {
        self.rate_hz
    }

    #[must_use]
    #[cfg_attr(not(test), allow(dead_code))]
    pub const fn is_async_enabled(&self) -> bool {
        self.async_enabled
    }

    /// Atomically publishes latest steering bits (`xchg [esi+0x164]`) and enqueues `pkt` without
    /// dropping discrete shift edges between render frames (`NGP.dll!0x1008ea30`).
    pub fn publish_packet(&self, pkt: NgpControlPacket) {
        let steer = if pkt.steer.is_finite() { pkt.steer } else { 0.0 };
        self.steer_bits.swap(steer.to_bits(), Ordering::AcqRel);
        if let Ok(mut q) = self.queue.lock() {
            if q.len() >= 256 {
                let _ = q.pop_front();
            }
            q.push_back(pkt);
        }
    }

    /// Lock-free read of the latest steering float for FFB center-deadzone suppression
    /// (`NGP.dll!0x1008e9c0` / `0x100646b0`).
    #[must_use]
    pub fn latest_steer(&self) -> f32 {
        f32::from_bits(self.steer_bits.load(Ordering::Acquire))
    }

    /// Drains all queued control packets in FIFO order.
    #[must_use]
    pub fn drain_packets(&self) -> Vec<NgpControlPacket> {
        if let Ok(mut q) = self.queue.lock() {
            q.drain(..).collect()
        } else {
            Vec::new()
        }
    }
}

/// Held driving actions tracked in `ViewerApp::keys_down` and polled continuously each frame.
const HELD_BIND_ACTIONS: [BindAction; 7] = [
    BindAction::Throttle,
    BindAction::Brake,
    BindAction::SteerLeft,
    BindAction::SteerRight,
    BindAction::Handbrake,
    BindAction::Clutch,
    BindAction::IgnitionStarter,
];

/// Formats a [`KeyCode`] to its canonical persisted binding name (`"KeyW"`, `"Space"`, etc.).
#[must_use]
pub fn key_code_name(code: KeyCode) -> String {
    format!("{code:?}")
}

/// Returns `true` for UI/OS keys that must never be bound to driving actions in Controls rebind.
#[must_use]
pub const fn is_reserved_rebind_key(code: KeyCode) -> bool {
    matches!(
        code,
        KeyCode::Escape
            | KeyCode::Tab
            | KeyCode::Enter
            | KeyCode::SuperLeft
            | KeyCode::SuperRight
            | KeyCode::ContextMenu
            | KeyCode::F7
            | KeyCode::F8
            | KeyCode::F10
            | KeyCode::F12
    )
}

/// Formats a persisted binding name (e.g. `"KeyF"`, `"Backslash"`, `"NumpadAdd"`) into a concise
/// uppercase HUD keycap label (`"F"`, `"\\"`, `"NUM+"`).
#[must_use]
pub fn short_key_label(binding_name: &str) -> String {
    let trimmed = binding_name.trim();
    if trimmed.is_empty() {
        return "UNBOUND".to_string();
    }
    if let Some(rest) = trimmed.strip_prefix("Key")
        && rest.len() == 1
    {
        return rest.to_ascii_uppercase();
    }
    if let Some(rest) = trimmed.strip_prefix("Digit")
        && rest.len() == 1
    {
        return rest.to_string();
    }
    match trimmed {
        "Space" => "SPACE".to_string(),
        "ShiftLeft" => "LSHIFT".to_string(),
        "ShiftRight" => "RSHIFT".to_string(),
        "ControlLeft" => "LCTRL".to_string(),
        "ControlRight" => "RCTRL".to_string(),
        "AltLeft" => "LALT".to_string(),
        "AltRight" => "RALT".to_string(),
        "Backslash" | "IntlBackslash" => "\\".to_string(),
        "Backspace" => "BKSP".to_string(),
        "Backquote" => "`".to_string(),
        "Minus" => "-".to_string(),
        "Equal" => "=".to_string(),
        "BracketLeft" => "[".to_string(),
        "BracketRight" => "]".to_string(),
        "Comma" => ",".to_string(),
        "Period" => ".".to_string(),
        "Slash" => "/".to_string(),
        "Semicolon" => ";".to_string(),
        "Quote" => "'".to_string(),
        "NumpadAdd" => "NUM+".to_string(),
        "NumpadSubtract" => "NUM-".to_string(),
        "NumpadMultiply" => "NUM*".to_string(),
        "NumpadDivide" => "NUM/".to_string(),
        "NumpadDecimal" => "NUM.".to_string(),
        "NumpadEnter" => "NUMENT".to_string(),
        other => other.to_ascii_uppercase(),
    }
}

/// Parses a persisted key binding name back into a [`KeyCode`].
#[must_use]
pub fn parse_key_code(name: &str) -> Option<KeyCode> {
    Some(match name.trim() {
        "KeyA" => KeyCode::KeyA,
        "KeyB" => KeyCode::KeyB,
        "KeyC" => KeyCode::KeyC,
        "KeyD" => KeyCode::KeyD,
        "KeyE" => KeyCode::KeyE,
        "KeyF" => KeyCode::KeyF,
        "KeyG" => KeyCode::KeyG,
        "KeyH" => KeyCode::KeyH,
        "KeyI" => KeyCode::KeyI,
        "KeyJ" => KeyCode::KeyJ,
        "KeyK" => KeyCode::KeyK,
        "KeyL" => KeyCode::KeyL,
        "KeyM" => KeyCode::KeyM,
        "KeyN" => KeyCode::KeyN,
        "KeyO" => KeyCode::KeyO,
        "KeyP" => KeyCode::KeyP,
        "KeyQ" => KeyCode::KeyQ,
        "KeyR" => KeyCode::KeyR,
        "KeyS" => KeyCode::KeyS,
        "KeyT" => KeyCode::KeyT,
        "KeyU" => KeyCode::KeyU,
        "KeyV" => KeyCode::KeyV,
        "KeyW" => KeyCode::KeyW,
        "KeyX" => KeyCode::KeyX,
        "KeyY" => KeyCode::KeyY,
        "KeyZ" => KeyCode::KeyZ,
        "Digit0" => KeyCode::Digit0,
        "Digit1" => KeyCode::Digit1,
        "Digit2" => KeyCode::Digit2,
        "Digit3" => KeyCode::Digit3,
        "Digit4" => KeyCode::Digit4,
        "Digit5" => KeyCode::Digit5,
        "Digit6" => KeyCode::Digit6,
        "Digit7" => KeyCode::Digit7,
        "Digit8" => KeyCode::Digit8,
        "Digit9" => KeyCode::Digit9,
        "Numpad0" => KeyCode::Numpad0,
        "Numpad1" => KeyCode::Numpad1,
        "Numpad2" => KeyCode::Numpad2,
        "Numpad3" => KeyCode::Numpad3,
        "Numpad4" => KeyCode::Numpad4,
        "Numpad5" => KeyCode::Numpad5,
        "Numpad6" => KeyCode::Numpad6,
        "Numpad7" => KeyCode::Numpad7,
        "Numpad8" => KeyCode::Numpad8,
        "Numpad9" => KeyCode::Numpad9,
        "NumpadAdd" => KeyCode::NumpadAdd,
        "NumpadSubtract" => KeyCode::NumpadSubtract,
        "NumpadMultiply" => KeyCode::NumpadMultiply,
        "NumpadDivide" => KeyCode::NumpadDivide,
        "NumpadDecimal" => KeyCode::NumpadDecimal,
        "NumpadComma" => KeyCode::NumpadComma,
        "NumpadEqual" => KeyCode::NumpadEqual,
        "NumpadEnter" => KeyCode::NumpadEnter,
        "ArrowUp" => KeyCode::ArrowUp,
        "ArrowDown" => KeyCode::ArrowDown,
        "ArrowLeft" => KeyCode::ArrowLeft,
        "ArrowRight" => KeyCode::ArrowRight,
        "Space" => KeyCode::Space,
        "ShiftLeft" => KeyCode::ShiftLeft,
        "ShiftRight" => KeyCode::ShiftRight,
        "ControlLeft" => KeyCode::ControlLeft,
        "ControlRight" => KeyCode::ControlRight,
        "AltLeft" => KeyCode::AltLeft,
        "AltRight" => KeyCode::AltRight,
        "Backquote" => KeyCode::Backquote,
        "Minus" => KeyCode::Minus,
        "Equal" => KeyCode::Equal,
        "BracketLeft" => KeyCode::BracketLeft,
        "BracketRight" => KeyCode::BracketRight,
        "Backslash" => KeyCode::Backslash,
        "IntlBackslash" => KeyCode::IntlBackslash,
        "Backspace" => KeyCode::Backspace,
        "Comma" => KeyCode::Comma,
        "Period" => KeyCode::Period,
        "Slash" => KeyCode::Slash,
        "Semicolon" => KeyCode::Semicolon,
        "Quote" => KeyCode::Quote,
        "CapsLock" => KeyCode::CapsLock,
        "ScrollLock" => KeyCode::ScrollLock,
        "Pause" => KeyCode::Pause,
        "PageUp" => KeyCode::PageUp,
        "PageDown" => KeyCode::PageDown,
        "Home" => KeyCode::Home,
        "End" => KeyCode::End,
        "Insert" => KeyCode::Insert,
        "Delete" => KeyCode::Delete,
        "F1" => KeyCode::F1,
        "F2" => KeyCode::F2,
        "F3" => KeyCode::F3,
        "F4" => KeyCode::F4,
        "F5" => KeyCode::F5,
        "F6" => KeyCode::F6,
        "F7" => KeyCode::F7,
        "F8" => KeyCode::F8,
        "F9" => KeyCode::F9,
        "F10" => KeyCode::F10,
        "F11" => KeyCode::F11,
        "F12" => KeyCode::F12,
        _ => return None,
    })
}

/// Discrete one-shot and continuous held actions triggered from connected HID devices this frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct PadActions {
    pub shift_up: bool,
    pub shift_down: bool,
    pub neutral: bool,
    pub cycle_cam: bool,
    pub look_back_held: bool,
    pub wipers: bool,
    pub headlights: bool,
    pub call_for_help: bool,
    pub restart: bool,
    pub pause: bool,
    pub toggle_auto_shift: bool,
    pub pacenote_earlier: bool,
    pub pacenote_later: bool,
    pub ignition_held: bool,
}

/// Snapshot of one connected USB HID device's live axes & buttons (safe for unmapped raw codes;
/// never calls panicking `gilrs::Gamepad::value(Axis::Unknown)`).
#[derive(Debug, Clone, Default)]
pub struct LiveHidDevice {
    pub key: HidDeviceKey,
    pub axes: HashMap<HidAxisId, f32>,
    pub buttons: HashMap<HidButtonId, (bool, f32)>,
    pub ff_supported: bool,
}

/// Live monitor snapshot produced by [`InputManager::poll_controls_monitor`] for `[5] CONTROLS`.
#[derive(Debug, Clone, Default)]
pub struct SimRigLiveSnapshot {
    pub devices: Vec<LiveHidDevice>,
    /// `(raw, calibrated)` readings for `[Steer, Throttle, Brake, Clutch, Handbrake]`.
    pub axes_raw_cal: [(Option<f32>, f32); 5],
    /// Currently held physical H-shifter gear (`Some(0)` R, `Some(1)` N, `Some(2..=7)` 1..6, `None` inactive).
    pub active_hshifter_gate: Option<usize>,
}

/// Formats a compact fixed-width ASCII live axis meter (`[====|====]` bipolar, `[======----]` unipolar).
#[must_use]
pub fn format_live_axis_bar(val: f32, bipolar: bool) -> String {
    let v = if val.is_finite() { val } else { 0.0 };
    if bipolar {
        let clamped = v.clamp(-1.0, 1.0);
        let pos = ((clamped + 1.0) * 0.5 * 8.0).round() as usize;
        let pos = pos.min(8);
        let mut s = String::with_capacity(11);
        s.push('[');
        for i in 0..9 {
            if i == pos {
                s.push('#');
            } else if i == 4 {
                s.push('|');
            } else {
                s.push('-');
            }
        }
        s.push(']');
        s
    } else {
        let clamped = v.clamp(0.0, 1.0);
        let filled = (clamped * 10.0).round() as usize;
        let filled = filled.min(10);
        let mut s = String::with_capacity(12);
        s.push('[');
        for i in 0..10 {
            s.push(if i < filled { '=' } else { '-' });
        }
        s.push(']');
        s
    }
}

/// Selects the best matching device index in `devices` for an optional [`HidDeviceKey`].
#[must_use]
pub(crate) fn resolve_device_index(
    devices: &[LiveHidDevice],
    target: &Option<HidDeviceKey>,
) -> Option<usize> {
    let key = target.as_ref()?;
    devices
        .iter()
        .enumerate()
        .filter_map(|(idx, dev)| {
            let score = key.match_score(&dev.key);
            (score > 0).then_some((score, idx))
        })
        .max_by_key(|&(score, idx)| (score, std::cmp::Reverse(idx)))
        .map(|(_, idx)| idx)
}

/// Reads a bound analog axis from `devices`, returning `(raw_value, is_01_source)`.
#[must_use]
pub(crate) fn read_bound_axis(
    devices: &[LiveHidDevice],
    binding: &AxisBinding,
) -> Option<(f32, bool)> {
    let axis = binding.axis?;
    if let Some(dev_idx) = resolve_device_index(devices, &binding.device) {
        let dev = &devices[dev_idx];
        return dev
            .axes
            .get(&axis)
            .copied()
            .filter(|v| v.is_finite())
            .map(|v| (v, axis.is_01_source()));
    }
    if binding.device.is_none() {
        for dev in devices {
            if let Some(&v) = dev.axes.get(&axis)
                && v.is_finite()
            {
                return Some((v, axis.is_01_source()));
            }
        }
    }
    None
}

/// Returns `true` when `(device_idx, mapped, raw_code)` is explicitly bound in active driving
/// `sim_rig.joy_to_key` bindings or enabled `sim_rig.hshifter.gates`, suppressing legacy
/// hardcoded `EventType::ButtonPressed` gamepad actions so user remaps never double-fire.
#[must_use]
pub(crate) fn is_legacy_button_overridden_by_sim_rig(
    sim_rig: &SimRigConfig,
    devices: &[LiveHidDevice],
    device_idx: usize,
    mapped: Option<MappedButton>,
    raw_code: Option<u32>,
) -> bool {
    let matches_binding = |binding: &ButtonBinding| -> bool {
        let dev_matches = match resolve_device_index(devices, &binding.device) {
            Some(idx) => idx == device_idx,
            None => binding.device.is_none(),
        };
        if !dev_matches {
            return false;
        }
        match binding.button {
            HidButtonId::Mapped(m) => mapped == Some(m),
            HidButtonId::RawCode(c) => raw_code == Some(c),
            HidButtonId::AxisThreshold { .. } => false,
        }
    };
    if sim_rig
        .joy_to_key
        .iter()
        .any(|j| j.context.allows(false) && matches_binding(&j.button))
    {
        return true;
    }
    if sim_rig.hshifter.enabled
        && sim_rig
            .hshifter
            .gates
            .iter()
            .flatten()
            .any(matches_binding)
    {
        return true;
    }
    false
}

/// Checks whether a bound digital button received an intra-frame rising press edge
/// (`A6-O1-3`: prevents press+release taps within one frame from being dropped).
#[must_use]
fn bound_button_had_latched_press(
    devices: &[LiveHidDevice],
    binding: &ButtonBinding,
    latched_presses: &[(usize, Option<MappedButton>, u32)],
) -> bool {
    if latched_presses.is_empty() {
        return false;
    }
    let matches_btn = |mapped: Option<MappedButton>, raw_code: u32| -> bool {
        match binding.button {
            HidButtonId::Mapped(m) => mapped == Some(m),
            HidButtonId::RawCode(c) => raw_code == c,
            HidButtonId::AxisThreshold { .. } => false,
        }
    };
    if let Some(dev_idx) = resolve_device_index(devices, &binding.device) {
        return latched_presses
            .iter()
            .any(|&(di, m, rc)| di == dev_idx && matches_btn(m, rc));
    }
    if binding.device.is_none() {
        return latched_presses
            .iter()
            .any(|&(_, m, rc)| matches_btn(m, rc));
    }
    false
}

/// Reads whether a bound digital button / shifter gate / POV hat threshold is pressed across `devices`.
#[must_use]
pub(crate) fn read_bound_button(devices: &[LiveHidDevice], binding: &ButtonBinding) -> bool {
    let check_dev = |dev: &LiveHidDevice| -> bool {
        match binding.button {
            HidButtonId::Mapped(_) | HidButtonId::RawCode(_) => {
                dev.buttons.get(&binding.button).is_some_and(|&(p, _)| p)
            }
            HidButtonId::AxisThreshold {
                axis,
                positive,
                threshold,
            } => dev
                .axes
                .get(&axis)
                .copied()
                .filter(|v| v.is_finite())
                .is_some_and(|v| {
                    let th = threshold.clamp(0.1, 0.95);
                    if positive { v >= th } else { v <= -th }
                }),
        }
    };
    if let Some(dev_idx) = resolve_device_index(devices, &binding.device) {
        return check_dev(&devices[dev_idx]);
    }
    if binding.device.is_none() {
        return devices.iter().any(check_dev);
    }
    false
}

/// Evaluates explicit bound H-shifter gates (`[R, 1..6]`) across all connected `devices`,
/// honoring `dogleg` slot remapping for 5-speed cars.
#[must_use]
pub(crate) fn read_bound_hshifter_gate(
    devices: &[LiveHidDevice],
    cfg: &HShifterConfig,
    dogleg: bool,
    max_gear: usize,
) -> Option<usize> {
    for (gate_idx, slot) in cfg.gates.iter().enumerate() {
        if let Some(binding) = slot
            && read_bound_button(devices, binding)
            && let Some(gear) = HShifterConfig::gate_index_to_gear(gate_idx, dogleg, max_gear)
        {
            return Some(gear);
        }
    }
    None
}

#[derive(Debug, Clone, Copy, Default)]
struct JoyHoldSlot {
    was_pressed: bool,
    hold_s: f32,
    fired_short: bool,
    fired_long: bool,
    armed_release: bool,
}

/// Stateful joy-to-key evaluator supporting `Instant`, `ShortHold` (750 ms), `LongHold` (1500 ms),
/// retail `+25 ms` activation margin (`RBRControls.dll!0x10016a5b`), shared-button `350 ms` release
/// window (`0x10016a7d`), `JoyContext` (`All`/`Driving`/`Menu`), and held actions.
#[derive(Debug, Clone, Default)]
pub(crate) struct JoyToKeyEvaluator {
    slots: Vec<JoyHoldSlot>,
}

/// Active runtime UI/gameplay state passed into [`JoyToKeyEvaluator`] and
/// [`InputManager::poll_joy_to_key`] (`RBRControls.dll!0x100169d2..0x10016b17`, `A6-O2-3`, `A6-R2-3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JoyPollMode {
    Driving,
    Menu,
    Pause,
    Replay,
}

impl JoyPollMode {
    #[must_use]
    pub const fn allows_binding(self, bind: &JoyToKeyBinding) -> bool {
        match self {
            Self::Driving => bind.context.allows(false),
            Self::Menu => bind.context.allows(true),
            // `RBRControls.dll!0x10016b0f..0x10016b17`: `JOYKEY_RESTART_STAGE` (`0x17`) stays
            // active in Pause (`game_mode == 2`) even when saved with `_GAMEMODE == 1` (`Driving`).
            Self::Pause => {
                bind.context.allows(true)
                    || (matches!(bind.context, rbr_formats::sim_rig::JoyContext::Driving)
                        && matches!(bind.action, JoyAction::RestartStage))
            }
            // Replay playback honors `All`/`Menu` bindings plus legacy `Driving`-context bindings
            // for Replay-wired camera/restart/pacenote-lead actions (`A6-R2-3`).
            Self::Replay => {
                bind.context.allows(true)
                    || (matches!(bind.context, rbr_formats::sim_rig::JoyContext::Driving)
                        && matches!(
                            bind.action,
                            JoyAction::CycleCamera
                                | JoyAction::RestartStage
                                | JoyAction::PacenoteEarlier
                                | JoyAction::PacenoteLater
                        ))
            }
        }
    }
}

impl JoyToKeyEvaluator {
    pub fn reset(&mut self) {
        self.slots.clear();
    }

    #[allow(dead_code)]
    pub fn update(
        &mut self,
        bindings: &[JoyToKeyBinding],
        devices: &[LiveHidDevice],
        in_menu: bool,
        dt_s: f32,
        actions: &mut PadActions,
    ) -> bool {
        self.update_with_latched_presses(bindings, devices, &[], in_menu, dt_s, actions)
    }

    pub fn update_with_latched_presses(
        &mut self,
        bindings: &[JoyToKeyBinding],
        devices: &[LiveHidDevice],
        latched_presses: &[(usize, Option<MappedButton>, u32)],
        in_menu: bool,
        dt_s: f32,
        actions: &mut PadActions,
    ) -> bool {
        let mode = if in_menu {
            JoyPollMode::Menu
        } else {
            JoyPollMode::Driving
        };
        self.update_with_latched_presses_mode(bindings, devices, latched_presses, mode, dt_s, actions)
    }

    pub fn update_with_latched_presses_mode(
        &mut self,
        bindings: &[JoyToKeyBinding],
        devices: &[LiveHidDevice],
        latched_presses: &[(usize, Option<MappedButton>, u32)],
        mode: JoyPollMode,
        dt_s: f32,
        actions: &mut PadActions,
    ) -> bool {
        if self.slots.len() != bindings.len() {
            self.slots.resize(bindings.len(), JoyHoldSlot::default());
        }
        let dt = dt_s.clamp(0.0, 0.1);
        let mut any_active = false;
        let short_arm_s = JoyTriggerType::SHORT_HOLD_S + JoyTriggerType::HOLD_MARGIN_S - 1e-5;
        let short_cancel_s =
            JoyTriggerType::SHORT_HOLD_S + JoyTriggerType::SHARED_RELEASE_WINDOW_S - 1e-5;
        let long_fire_s = JoyTriggerType::LONG_HOLD_S + JoyTriggerType::HOLD_MARGIN_S - 1e-5;

        for (idx, bind) in bindings.iter().enumerate() {
            let slot = &mut self.slots[idx];
            if !mode.allows_binding(bind) {
                *slot = JoyHoldSlot::default();
                continue;
            }
            let pressed = read_bound_button(devices, &bind.button);
            let latched_press =
                bound_button_had_latched_press(devices, &bind.button, latched_presses);
            if pressed || latched_press {
                any_active = true;
            }
            if bind.action.is_held_action() {
                if pressed || latched_press {
                    apply_joy_action(bind.action, actions);
                }
                slot.was_pressed = pressed;
                continue;
            }
            let has_sibling_long = bind.trigger == JoyTriggerType::ShortHold
                && bindings.iter().enumerate().any(|(j, other)| {
                    j != idx
                        && other.trigger == JoyTriggerType::LongHold
                        && mode.allows_binding(other)
                        && other.button.same_target(&bind.button)
                });
            let mut fire = false;
            match bind.trigger {
                JoyTriggerType::Instant => {
                    if (pressed && !slot.was_pressed) || latched_press {
                        fire = true;
                    }
                }
                JoyTriggerType::ShortHold => {
                    if pressed {
                        slot.hold_s += dt;
                        if has_sibling_long {
                            if slot.hold_s >= short_arm_s && slot.hold_s < short_cancel_s {
                                slot.armed_release = true;
                            } else if slot.hold_s >= short_cancel_s {
                                slot.armed_release = false;
                            }
                        } else if !slot.fired_short && slot.hold_s >= short_arm_s {
                            slot.fired_short = true;
                            fire = true;
                        }
                    } else if slot.was_pressed {
                        if has_sibling_long && slot.armed_release {
                            fire = true;
                        }
                        slot.hold_s = 0.0;
                        slot.fired_short = false;
                        slot.armed_release = false;
                    }
                }
                JoyTriggerType::LongHold => {
                    if pressed {
                        slot.hold_s += dt;
                        if !slot.fired_long && slot.hold_s >= long_fire_s {
                            slot.fired_long = true;
                            fire = true;
                        }
                    } else if slot.was_pressed {
                        slot.hold_s = 0.0;
                        slot.fired_long = false;
                    }
                }
            }
            slot.was_pressed = pressed;
            if fire {
                apply_joy_action(bind.action, actions);
            }
        }
        any_active
    }
}

fn apply_joy_action(action: JoyAction, actions: &mut PadActions) {
    match action {
        JoyAction::ShiftUp => actions.shift_up = true,
        JoyAction::ShiftDown => actions.shift_down = true,
        JoyAction::Neutral => actions.neutral = true,
        JoyAction::CycleCamera => actions.cycle_cam = true,
        JoyAction::LookBack => actions.look_back_held = true,
        JoyAction::Wipers => actions.wipers = true,
        JoyAction::Headlights => actions.headlights = true,
        JoyAction::CallForHelp => actions.call_for_help = true,
        JoyAction::Pause => actions.pause = true,
        JoyAction::PacenoteEarlier => actions.pacenote_earlier = true,
        JoyAction::PacenoteLater => actions.pacenote_later = true,
        JoyAction::IgnitionStarter => actions.ignition_held = true,
        JoyAction::RestartStage => actions.restart = true,
    }
}

#[cfg(not(target_os = "linux"))]
fn map_gilrs_button(btn: Button) -> Option<MappedButton> {
    Some(match btn {
        Button::South => MappedButton::South,
        Button::East => MappedButton::East,
        Button::North => MappedButton::North,
        Button::West => MappedButton::West,
        Button::C => MappedButton::C,
        Button::Z => MappedButton::Z,
        Button::LeftTrigger => MappedButton::LeftTrigger,
        Button::LeftTrigger2 => MappedButton::LeftTrigger2,
        Button::RightTrigger => MappedButton::RightTrigger,
        Button::RightTrigger2 => MappedButton::RightTrigger2,
        Button::Select => MappedButton::Select,
        Button::Start => MappedButton::Start,
        Button::Mode => MappedButton::Mode,
        Button::LeftThumb => MappedButton::LeftThumb,
        Button::RightThumb => MappedButton::RightThumb,
        Button::DPadUp => MappedButton::DPadUp,
        Button::DPadDown => MappedButton::DPadDown,
        Button::DPadLeft => MappedButton::DPadLeft,
        Button::DPadRight => MappedButton::DPadRight,
        Button::Unknown => return None,
    })
}

#[cfg(not(target_os = "linux"))]
fn map_gilrs_axis(ax: Axis) -> Option<MappedAxis> {
    Some(match ax {
        Axis::LeftStickX => MappedAxis::LeftStickX,
        Axis::LeftStickY => MappedAxis::LeftStickY,
        Axis::LeftZ => MappedAxis::LeftZ,
        Axis::RightStickX => MappedAxis::RightStickX,
        Axis::RightStickY => MappedAxis::RightStickY,
        Axis::RightZ => MappedAxis::RightZ,
        Axis::DPadX => MappedAxis::DPadX,
        Axis::DPadY => MappedAxis::DPadY,
        Axis::Unknown => return None,
    })
}

#[cfg(not(target_os = "linux"))]
const ALL_GILRS_AXES: [Axis; 8] = [
    Axis::LeftStickX,
    Axis::LeftStickY,
    Axis::LeftZ,
    Axis::RightStickX,
    Axis::RightStickY,
    Axis::RightZ,
    Axis::DPadX,
    Axis::DPadY,
];

#[cfg(not(target_os = "linux"))]
const ALL_GILRS_BUTTONS: [Button; 19] = [
    Button::South,
    Button::East,
    Button::North,
    Button::West,
    Button::C,
    Button::Z,
    Button::LeftTrigger,
    Button::LeftTrigger2,
    Button::RightTrigger,
    Button::RightTrigger2,
    Button::Select,
    Button::Start,
    Button::Mode,
    Button::LeftThumb,
    Button::RightThumb,
    Button::DPadUp,
    Button::DPadDown,
    Button::DPadLeft,
    Button::DPadRight,
];

#[cfg(not(target_os = "linux"))]
fn snapshot_connected_gilrs_devices(
    gilrs: &Gilrs,
    raw_axes: &HashMap<(GamepadId, u32), f32>,
    deferred_raw_axes: &HashMap<(GamepadId, u32), f32>,
    raw_buttons: &HashMap<(GamepadId, u32), (bool, f32)>,
) -> Vec<(GamepadId, LiveHidDevice)> {
    let mut occ_counts: HashMap<(Option<(u16, u16)>, String), u8> = HashMap::new();
    let mut out = Vec::new();
    for (id, gp) in gilrs.gamepads() {
        if !gp.is_connected() {
            continue;
        }
        let name = gp.name().to_string();
        let vid_pid = gp.vendor_id().zip(gp.product_id());
        let occ_key = (vid_pid, name.to_ascii_lowercase());
        let occ = occ_counts.entry(occ_key).or_insert(0);
        let this_occ = *occ;
        *occ = occ.saturating_add(1).min(63);

        let key = HidDeviceKey::new(name, vid_pid, this_occ);
        let mut axes = HashMap::new();
        let mut buttons = HashMap::new();

        // 1. Safe mapped axes & buttons (NEVER call `gp.value(Axis::Unknown)`!).
        for &ax in &ALL_GILRS_AXES {
            if let Some(m) = map_gilrs_axis(ax)
                && let Some(data) = gp.axis_data(ax)
                && data.value().is_finite()
            {
                axes.insert(HidAxisId::Mapped(m), data.value());
            }
        }
        for &btn in &ALL_GILRS_BUTTONS {
            if let Some(m) = map_gilrs_button(btn)
                && let Some(data) = gp.button_data(btn)
            {
                let v = if data.value().is_finite() {
                    data.value()
                } else {
                    0.0
                };
                buttons.insert(HidButtonId::Mapped(m), (data.is_pressed(), v));
                if matches!(btn, Button::LeftTrigger2 | Button::RightTrigger2) {
                    axes.insert(HidAxisId::Mapped(MappedAxis::ButtonAnalog(m)), v);
                }
            }
        }

        // 2. Safe raw HID codes directly from `gp.state()` + event cache (covers unmapped wheels/pedals/shifters).
        for (code, data) in gp.state().axes() {
            if data.value().is_finite() {
                axes.insert(HidAxisId::RawCode(code.into_u32()), data.value());
            }
        }
        for (code, data) in gp.state().buttons() {
            let v = if data.value().is_finite() {
                data.value()
            } else {
                0.0
            };
            buttons.insert(HidButtonId::RawCode(code.into_u32()), (data.is_pressed(), v));
        }
        for (&(gid, raw_code), &val) in raw_axes {
            if gid == id && val.is_finite() {
                axes.entry(HidAxisId::RawCode(raw_code)).or_insert(val);
            }
        }
        // AX5-6 non-Linux burst preservation: when a first-seen axis received a multi-event burst
        // in one frame, `raw_axes` preserves Frame-0 baseline `v0` while `deferred_raw_axes` holds
        // the newer value for Frame 1. Override `gp.state()`'s newer value on Frame 0 for both
        // `RawCode(raw_code)` and any `Mapped(m)` referencing `raw_code`.
        for &(gid, raw_code) in deferred_raw_axes.keys() {
            if gid == id
                && let Some(&v0) = raw_axes.get(&(id, raw_code))
                && v0.is_finite()
            {
                axes.insert(HidAxisId::RawCode(raw_code), v0);
                for &ax in &ALL_GILRS_AXES {
                    if let Some(m) = map_gilrs_axis(ax)
                        && gp.axis_code(ax).is_some_and(|c| c.into_u32() == raw_code)
                    {
                        axes.insert(HidAxisId::Mapped(m), v0);
                    }
                }
            }
        }
        for (&(gid, raw_code), &(pressed, val)) in raw_buttons {
            if gid == id {
                buttons
                    .entry(HidButtonId::RawCode(raw_code))
                    .or_insert((pressed, val));
            }
        }

        out.push((
            id,
            LiveHidDevice {
                key,
                axes,
                buttons,
                ff_supported: gp.is_ff_supported(),
            },
        ));
    }
    out
}

/// Pulls the next `gilrs` event with `default_filters = false`, running ONLY `axis_dpad_to_button`
/// (skipping `gilrs`'s 0.01 jitter filter and 2D radial deadzone that corrupt racing wheels & pedals,
/// `AX5-2`) before updating `gilrs`'s internal gamepad state.
#[cfg(not(target_os = "linux"))]
fn next_gilrs_event_filtered(gilrs: &mut Gilrs) -> Option<gilrs::Event> {
    use gilrs::ev::filter::{Filter, axis_dpad_to_button};
    loop {
        let ev = gilrs.next_event().filter_ev(&axis_dpad_to_button, gilrs);
        match ev {
            Some(ev) if ev.is_dropped() => continue,
            Some(ev) => {
                gilrs.update(&ev);
                return Some(ev);
            }
            None => return None,
        }
    }
}

/// Pure-Rust Linux `evdev` `<linux/input-event-codes.h>` axis/button mapping tables (compiled on
/// Linux and in tests across all OSes so mappings stay verified everywhere).
#[cfg(any(target_os = "linux", test))]
mod linux_evdev_map {
    use rbr_formats::sim_rig::{MappedAxis, MappedButton};

    pub(super) const ABS_X: u16 = 0x00;
    pub(super) const ABS_Y: u16 = 0x01;
    pub(super) const ABS_Z: u16 = 0x02;
    pub(super) const ABS_RX: u16 = 0x03;
    pub(super) const ABS_RY: u16 = 0x04;
    pub(super) const ABS_RZ: u16 = 0x05;
    pub(super) const ABS_GAS: u16 = 0x09;
    pub(super) const ABS_BRAKE: u16 = 0x0a;
    pub(super) const ABS_HAT0X: u16 = 0x10;
    pub(super) const ABS_HAT0Y: u16 = 0x11;

    pub(super) const BTN_SOUTH: u16 = 0x130;
    pub(super) const BTN_EAST: u16 = 0x131;
    pub(super) const BTN_C: u16 = 0x132;
    pub(super) const BTN_NORTH: u16 = 0x133;
    pub(super) const BTN_WEST: u16 = 0x134;
    pub(super) const BTN_Z: u16 = 0x135;
    pub(super) const BTN_TL: u16 = 0x136;
    pub(super) const BTN_TR: u16 = 0x137;
    pub(super) const BTN_TL2: u16 = 0x138;
    pub(super) const BTN_TR2: u16 = 0x139;
    pub(super) const BTN_SELECT: u16 = 0x13a;
    pub(super) const BTN_START: u16 = 0x13b;
    pub(super) const BTN_MODE: u16 = 0x13c;
    pub(super) const BTN_THUMBL: u16 = 0x13d;
    pub(super) const BTN_THUMBR: u16 = 0x13e;
    pub(super) const BTN_GEAR_DOWN: u16 = 0x150;
    pub(super) const BTN_GEAR_UP: u16 = 0x151;
    pub(super) const BTN_DPAD_UP: u16 = 0x220;
    pub(super) const BTN_DPAD_DOWN: u16 = 0x221;
    pub(super) const BTN_DPAD_LEFT: u16 = 0x222;
    pub(super) const BTN_DPAD_RIGHT: u16 = 0x223;

    #[inline]
    pub(super) fn normalize_abs(value: i32, min: i32, max: i32) -> f32 {
        let span = f64::from(max) - f64::from(min);
        if span <= 0.0 {
            return 0.0;
        }
        let u = ((f64::from(value) - f64::from(min)) / span).clamp(0.0, 1.0);
        (u * 2.0 - 1.0) as f32
    }

    /// Maps a Linux `EV_ABS` code to `(MappedAxis, negate_y)` matching standard gamepad/wheel
    /// conventions (`+1.0` = stick up / right / depressed trigger).
    #[must_use]
    pub(super) fn map_abs_code(
        code: u16,
        has_abs_z: bool,
        has_abs_rz: bool,
    ) -> Option<(MappedAxis, bool)> {
        match code {
            ABS_X => Some((MappedAxis::LeftStickX, false)),
            ABS_Y => Some((MappedAxis::LeftStickY, true)),
            ABS_Z => Some((MappedAxis::LeftZ, false)),
            ABS_RX => Some((MappedAxis::RightStickX, false)),
            ABS_RY => Some((MappedAxis::RightStickY, true)),
            ABS_RZ => Some((MappedAxis::RightZ, false)),
            ABS_GAS if !has_abs_rz => Some((MappedAxis::RightZ, false)),
            ABS_BRAKE if !has_abs_z => Some((MappedAxis::LeftZ, false)),
            ABS_HAT0X => Some((MappedAxis::DPadX, false)),
            ABS_HAT0Y => Some((MappedAxis::DPadY, true)),
            _ => None,
        }
    }

    /// Maps a Linux `EV_KEY` button code to [`MappedButton`] (covering standard gamepads and
    /// steering-wheel shift paddles `BTN_GEAR_DOWN`/`BTN_GEAR_UP`).
    #[must_use]
    pub(super) fn map_key_code(code: u16, has_gamepad_shoulders: bool) -> Option<MappedButton> {
        Some(match code {
            BTN_SOUTH => MappedButton::South,
            BTN_EAST => MappedButton::East,
            BTN_C => MappedButton::C,
            BTN_NORTH => MappedButton::North,
            BTN_WEST => MappedButton::West,
            BTN_Z => MappedButton::Z,
            BTN_TL => MappedButton::LeftTrigger,
            BTN_TR => MappedButton::RightTrigger,
            BTN_TL2 => MappedButton::LeftTrigger2,
            BTN_TR2 => MappedButton::RightTrigger2,
            BTN_SELECT => MappedButton::Select,
            BTN_START => MappedButton::Start,
            BTN_MODE => MappedButton::Mode,
            BTN_THUMBL => MappedButton::LeftThumb,
            BTN_THUMBR => MappedButton::RightThumb,
            BTN_DPAD_UP => MappedButton::DPadUp,
            BTN_DPAD_DOWN => MappedButton::DPadDown,
            BTN_DPAD_LEFT => MappedButton::DPadLeft,
            BTN_DPAD_RIGHT => MappedButton::DPadRight,
            BTN_GEAR_DOWN if !has_gamepad_shoulders => MappedButton::LeftTrigger,
            BTN_GEAR_UP if !has_gamepad_shoulders => MappedButton::RightTrigger,
            _ => return None,
        })
    }

    /// Converts a normalized `DPadX` (`-1..+1`) or Y-negated `DPadY` (`+1 = up`, `-1 = down`) hat
    /// reading into synthesized digital D-pad button states.
    #[must_use]
    pub(super) fn hat_axis_to_buttons(axis: MappedAxis, value: f32) -> Option<[(MappedButton, bool); 2]> {
        match axis {
            MappedAxis::DPadX => Some([
                (MappedButton::DPadLeft, value < -0.5),
                (MappedButton::DPadRight, value > 0.5),
            ]),
            MappedAxis::DPadY => Some([
                (MappedButton::DPadUp, value > 0.5),
                (MappedButton::DPadDown, value < -0.5),
            ]),
            _ => None,
        }
    }

    pub(super) const EV_ABS_TYPE: u16 = 0x03;

    #[inline]
    #[must_use]
    pub(super) fn encode_abs_raw_code(code: u16) -> u32 {
        (u32::from(EV_ABS_TYPE) << 16) | u32::from(code)
    }

    /// Pure cross-platform state transition for a single Linux `EV_ABS` axis sample (`A6-R1-3`,
    /// `A6-R2-2`). Updates `axes`/`buttons` and pushes any rising synthesized D-pad hat or analog
    /// trigger edges into `pressed_out` so intra-frame taps latch identically to `gilrs`.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_evdev_abs_sample(
        axes: &mut std::collections::HashMap<super::HidAxisId, f32>,
        buttons: &mut std::collections::HashMap<super::HidButtonId, (bool, f32)>,
        has_abs_z: bool,
        has_abs_rz: bool,
        has_gamepad_face: bool,
        has_digital_l2: bool,
        has_digital_r2: bool,
        code: u16,
        norm: f32,
        pressed_out: &mut Vec<(Option<MappedButton>, u32)>,
    ) -> bool {
        let raw_code = encode_abs_raw_code(code);
        let raw_key = super::HidAxisId::RawCode(raw_code);
        let prev = axes.insert(raw_key, norm).unwrap_or(norm);
        let mut activity = (norm - prev).abs() > 0.25 && norm.abs() > 0.45;
        if let Some((mapped, negate_y)) = map_abs_code(code, has_abs_z, has_abs_rz) {
            let val = if negate_y { -norm } else { norm };
            axes.insert(super::HidAxisId::Mapped(mapped), val);
            if let Some(hat_btns) = hat_axis_to_buttons(mapped, val) {
                for (btn, pressed) in hat_btns {
                    let prev_p = buttons
                        .insert(
                            super::HidButtonId::Mapped(btn),
                            (pressed, if pressed { 1.0 } else { 0.0 }),
                        )
                        .is_some_and(|(p, _)| p);
                    if !prev_p && pressed {
                        activity = true;
                        pressed_out.push((Some(btn), raw_code));
                    }
                }
            }
            if has_gamepad_face {
                let trig_btn = match mapped {
                    MappedAxis::LeftZ => Some((MappedButton::LeftTrigger2, has_digital_l2)),
                    MappedAxis::RightZ => Some((MappedButton::RightTrigger2, has_digital_r2)),
                    _ => None,
                };
                if let Some((mbtn, has_digital)) = trig_btn {
                    let v01 = ((val + 1.0) * 0.5).clamp(0.0, 1.0);
                    axes.insert(super::HidAxisId::Mapped(MappedAxis::ButtonAnalog(mbtn)), v01);
                    if !has_digital {
                        let pressed = v01 > 0.5;
                        let prev_p = buttons
                            .insert(super::HidButtonId::Mapped(mbtn), (pressed, v01))
                            .is_some_and(|(p, _)| p);
                        if !prev_p && pressed {
                            activity = true;
                            pressed_out.push((Some(mbtn), raw_code));
                        }
                    }
                }
            }
        }
        activity
    }
}

/// Pure-Rust Linux `/dev/input/event*` `evdev` input backend (zero `gilrs` / `libudev-sys` /
/// `pkg-config` dependencies). Handles ALL Linux steering wheels, standalone USB pedal sets,
/// H-shifters, analog handbrakes, button boxes, and standard gamepads directly through kernel
/// `evdev` ioctls, seeding initial `EVIOCGABS.value` and `EVIOCGKEY` states on open.
#[cfg(target_os = "linux")]
mod linux_evdev {
    use std::collections::{HashMap, HashSet};
    use std::ffi::{c_int, c_ulong, c_void};
    use std::fs::{File, OpenOptions};
    use std::io::Read;
    use std::os::fd::AsRawFd;
    use std::os::unix::fs::OpenOptionsExt;
    use std::path::{Path, PathBuf};
    use std::time::{Duration, Instant};

    use rbr_formats::sim_rig::{HidAxisId, HidButtonId, HidDeviceKey, MappedButton};

    use super::LiveHidDevice;
    use super::linux_evdev_map::{
        ABS_RZ, ABS_Z, BTN_DPAD_RIGHT, BTN_DPAD_UP, BTN_SOUTH, BTN_TL, BTN_TL2, BTN_TR, BTN_TR2,
        apply_evdev_abs_sample, map_key_code, normalize_abs,
    };

    const O_NONBLOCK: c_int = 0x800;
    const EV_KEY: u16 = 0x01;
    const EV_ABS: u16 = 0x03;
    const EV_FF: u16 = 0x15;
    const KEY_ESC: usize = 1;
    const KEY_ENTER: usize = 28;
    const KEY_A: usize = 30;
    const BTN_MISC: usize = 0x100;
    const BTN_MOUSE: usize = 0x110;
    const BTN_JOYSTICK: usize = 0x120;
    const BTN_TOOL_FINGER: usize = 0x145;
    const BTN_TOUCH: usize = 0x14a;
    const BTN_WHEEL: usize = 0x150;
    const BTN_TRIGGER_HAPPY1: usize = 0x2c0;
    const BTN_TRIGGER_HAPPY40: usize = 0x2e7;
    const INPUT_PROP_ACCELEROMETER: usize = 6;
    const ABS_MT_SLOT: usize = 0x2f;

    const fn ioc_read(ty: u8, nr: u8, size: usize) -> c_ulong {
        (2 << 30) | ((size as c_ulong) << 16) | ((ty as c_ulong) << 8) | (nr as c_ulong)
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct InputId {
        bustype: u16,
        vendor: u16,
        product: u16,
        version: u16,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct InputAbsInfo {
        value: i32,
        minimum: i32,
        maximum: i32,
        fuzz: i32,
        flat: i32,
        resolution: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct InputEvent {
        tv_sec: isize,
        tv_usec: isize,
        kind: u16,
        code: u16,
        value: i32,
    }

    const EVIOCGID: c_ulong = ioc_read(b'E', 0x02, std::mem::size_of::<InputId>());
    const EVIOCGNAME_256: c_ulong = ioc_read(b'E', 0x06, 256);
    const EVIOCGPROP_8: c_ulong = ioc_read(b'E', 0x09, 8);
    const EVIOCGKEY_96: c_ulong = ioc_read(b'E', 0x18, 96);
    const EVIOCGBIT_EV_8: c_ulong = ioc_read(b'E', 0x20, 8);
    const EVIOCGBIT_KEY_96: c_ulong = ioc_read(b'E', 0x20 + EV_KEY as u8, 96);
    const EVIOCGBIT_ABS_8: c_ulong = ioc_read(b'E', 0x20 + EV_ABS as u8, 8);

    const fn eviocgabs(axis: u8) -> c_ulong {
        ioc_read(b'E', 0x40 + axis, std::mem::size_of::<InputAbsInfo>())
    }

    unsafe extern "C" {
        fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
    }

    #[inline]
    fn test_bit(bits: &[u8], bit: usize) -> bool {
        let byte = bit / 8;
        byte < bits.len() && (bits[byte] & (1u8 << (bit % 8))) != 0
    }

    #[inline]
    fn encode_ev_code(kind: u16, code: u16) -> u32 {
        (u32::from(kind) << 16) | u32::from(code)
    }

    fn canonical_devpath(path: &Path) -> PathBuf {
        std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf())
    }

    struct EvdevDevice {
        devpath: PathBuf,
        name: String,
        vid_pid: Option<(u16, u16)>,
        file: File,
        abs_ranges: HashMap<u16, (i32, i32)>,
        has_abs_z: bool,
        has_abs_rz: bool,
        has_gamepad_face: bool,
        has_gamepad_shoulders: bool,
        has_digital_l2: bool,
        has_digital_r2: bool,
        axes: HashMap<HidAxisId, f32>,
        buttons: HashMap<HidButtonId, (bool, f32)>,
        ff_supported: bool,
    }

    impl EvdevDevice {
        fn try_open(path: &Path) -> Option<Self> {
            let file = OpenOptions::new()
                .read(true)
                .custom_flags(O_NONBLOCK)
                .open(path)
                .ok()?;
            let fd = file.as_raw_fd();

            let mut ev_bits = [0u8; 8];
            // SAFETY: `EVIOCGBIT_EV_8` writes at most 8 bytes.
            if unsafe { ioctl(fd, EVIOCGBIT_EV_8, ev_bits.as_mut_ptr().cast::<c_void>()) } < 0 {
                return None;
            }
            let has_ev_key = test_bit(&ev_bits, usize::from(EV_KEY));
            let has_ev_abs = test_bit(&ev_bits, usize::from(EV_ABS));
            if !has_ev_key && !has_ev_abs {
                return None;
            }

            let mut prop_bits = [0u8; 8];
            // SAFETY: `EVIOCGPROP_8` writes at most 8 bytes.
            if unsafe { ioctl(fd, EVIOCGPROP_8, prop_bits.as_mut_ptr().cast::<c_void>()) } >= 0
                && test_bit(&prop_bits, INPUT_PROP_ACCELEROMETER)
            {
                return None;
            }

            let mut key_bits = [0u8; 96];
            if has_ev_key {
                // SAFETY: `EVIOCGBIT_KEY_96` writes at most 96 bytes.
                let _ = unsafe { ioctl(fd, EVIOCGBIT_KEY_96, key_bits.as_mut_ptr().cast::<c_void>()) };
            }
            // Exclude keyboards, mice, touchpads, and touchscreens.
            if (test_bit(&key_bits, KEY_ESC)
                && test_bit(&key_bits, KEY_ENTER)
                && test_bit(&key_bits, KEY_A))
                || test_bit(&key_bits, BTN_MOUSE)
                || test_bit(&key_bits, BTN_TOUCH)
                || test_bit(&key_bits, BTN_TOOL_FINGER)
            {
                return None;
            }

            let has_sim_buttons = has_ev_key
                && ((BTN_MISC..BTN_MOUSE).any(|b| test_bit(&key_bits, b))
                    || (BTN_JOYSTICK..BTN_TOOL_FINGER).any(|b| test_bit(&key_bits, b))
                    || (BTN_WHEEL..BTN_WHEEL + 16).any(|b| test_bit(&key_bits, b))
                    || (usize::from(BTN_DPAD_UP)..=usize::from(BTN_DPAD_RIGHT))
                        .any(|b| test_bit(&key_bits, b))
                    || (BTN_TRIGGER_HAPPY1..=BTN_TRIGGER_HAPPY40).any(|b| test_bit(&key_bits, b)));

            let has_gamepad_face = has_ev_key && test_bit(&key_bits, usize::from(BTN_SOUTH));
            let has_gamepad_shoulders = has_ev_key
                && (test_bit(&key_bits, usize::from(BTN_TL))
                    || test_bit(&key_bits, usize::from(BTN_TR)));
            let has_digital_l2 = has_ev_key && test_bit(&key_bits, usize::from(BTN_TL2));
            let has_digital_r2 = has_ev_key && test_bit(&key_bits, usize::from(BTN_TR2));

            let mut abs_bits = [0u8; 8];
            let mut abs_ranges = HashMap::new();
            let mut initial_abs: Vec<(u16, f32)> = Vec::new();
            if has_ev_abs {
                // SAFETY: `EVIOCGBIT_ABS_8` writes at most 8 bytes.
                if unsafe { ioctl(fd, EVIOCGBIT_ABS_8, abs_bits.as_mut_ptr().cast::<c_void>()) } >= 0
                {
                    for code in 0..ABS_MT_SLOT {
                        if !test_bit(&abs_bits, code) {
                            continue;
                        }
                        let mut info = InputAbsInfo::default();
                        // SAFETY: `eviocgabs` writes one `InputAbsInfo` (24 bytes).
                        if unsafe {
                            ioctl(
                                fd,
                                eviocgabs(code as u8),
                                (&mut info as *mut InputAbsInfo).cast::<c_void>(),
                            )
                        } >= 0
                            && info.maximum > info.minimum
                        {
                            abs_ranges.insert(code as u16, (info.minimum, info.maximum));
                            let norm = normalize_abs(info.value, info.minimum, info.maximum);
                            if norm.is_finite() {
                                initial_abs.push((code as u16, norm));
                            }
                        }
                    }
                }
            }

            if !has_sim_buttons && abs_ranges.is_empty() {
                return None;
            }

            let has_abs_z = abs_ranges.contains_key(&ABS_Z);
            let has_abs_rz = abs_ranges.contains_key(&ABS_RZ);

            let mut name_buf = [0u8; 256];
            // SAFETY: `EVIOCGNAME_256` writes at most 256 bytes.
            let name_rc =
                unsafe { ioctl(fd, EVIOCGNAME_256, name_buf.as_mut_ptr().cast::<c_void>()) };
            let name = if name_rc > 0 {
                let end = name_buf
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(name_buf.len());
                let s = String::from_utf8_lossy(&name_buf[..end]).trim().to_string();
                if s.is_empty() {
                    format!(
                        "Linux evdev {}",
                        path.file_name().and_then(|n| n.to_str()).unwrap_or("input")
                    )
                } else {
                    s
                }
            } else {
                format!(
                    "Linux evdev {}",
                    path.file_name().and_then(|n| n.to_str()).unwrap_or("input")
                )
            };

            let mut id = InputId::default();
            // SAFETY: `EVIOCGID` writes one `InputId` (8 bytes).
            let vid_pid = if unsafe {
                ioctl(fd, EVIOCGID, (&mut id as *mut InputId).cast::<c_void>())
            } >= 0
                && (id.vendor != 0 || id.product != 0)
            {
                Some((id.vendor, id.product))
            } else {
                None
            };

            let mut dev = Self {
                devpath: canonical_devpath(path),
                name,
                vid_pid,
                file,
                abs_ranges,
                has_abs_z,
                has_abs_rz,
                has_gamepad_face,
                has_gamepad_shoulders,
                has_digital_l2,
                has_digital_r2,
                axes: HashMap::new(),
                buttons: HashMap::new(),
                ff_supported: test_bit(&ev_bits, usize::from(EV_FF)),
            };

            // Seed initial button states from `EVIOCGKEY`.
            if has_sim_buttons {
                let mut key_state = [0u8; 96];
                // SAFETY: `EVIOCGKEY_96` writes at most 96 bytes.
                let state_ok = unsafe {
                    ioctl(fd, EVIOCGKEY_96, key_state.as_mut_ptr().cast::<c_void>())
                } >= 0;
                let ranges = [
                    BTN_MISC..BTN_MOUSE,
                    BTN_JOYSTICK..BTN_TOOL_FINGER,
                    BTN_WHEEL..(BTN_WHEEL + 16),
                    usize::from(BTN_DPAD_UP)..(usize::from(BTN_DPAD_RIGHT) + 1),
                    BTN_TRIGGER_HAPPY1..(BTN_TRIGGER_HAPPY40 + 1),
                ];
                for range in ranges {
                    for b in range {
                        if test_bit(&key_bits, b) {
                            let pressed = state_ok && test_bit(&key_state, b);
                            let _ = dev.apply_key_sample(b as u16, pressed);
                        }
                    }
                }
            }

            // Seed initial axis states from `EVIOCGABS.value` (including mapped gamepad axes & hats).
            let mut init_presses = Vec::new();
            for (code, norm) in initial_abs {
                let _ = dev.apply_abs_sample(code, norm, &mut init_presses);
            }

            Some(dev)
        }

        fn apply_abs_sample(
            &mut self,
            code: u16,
            norm: f32,
            pressed_out: &mut Vec<(Option<MappedButton>, u32)>,
        ) -> bool {
            apply_evdev_abs_sample(
                &mut self.axes,
                &mut self.buttons,
                self.has_abs_z,
                self.has_abs_rz,
                self.has_gamepad_face,
                self.has_digital_l2,
                self.has_digital_r2,
                code,
                norm,
                pressed_out,
            )
        }

        fn apply_key_sample(&mut self, code: u16, pressed: bool) -> (bool, Option<MappedButton>, u32) {
            let raw_code = encode_ev_code(EV_KEY, code);
            let val = if pressed { 1.0 } else { 0.0 };
            let prev = self
                .buttons
                .insert(HidButtonId::RawCode(raw_code), (pressed, val))
                .is_some_and(|(p, _)| p);
            let mapped = map_key_code(code, self.has_gamepad_shoulders);
            if let Some(m) = mapped {
                self.buttons.insert(HidButtonId::Mapped(m), (pressed, val));
            }
            (!prev && pressed, mapped, raw_code)
        }

        /// Drains all pending `input_event` packets non-blockingly.
        /// Returns `(alive, significant_activity, newly_pressed_buttons)`.
        fn poll(&mut self) -> (bool, bool, Vec<(Option<MappedButton>, u32)>) {
            const EV_SIZE: usize = std::mem::size_of::<InputEvent>();
            let mut buf = [0u8; EV_SIZE * 32];
            let mut activity = false;
            let mut pressed_out = Vec::new();
            loop {
                match self.file.read(&mut buf) {
                    Ok(0) => return (false, activity, pressed_out),
                    Ok(n) => {
                        let count = n / EV_SIZE;
                        for idx in 0..count {
                            let base = idx * EV_SIZE;
                            // SAFETY: `InputEvent` is POD and `read_unaligned` handles byte slices safely.
                            let ev = unsafe {
                                std::ptr::read_unaligned(buf[base..].as_ptr().cast::<InputEvent>())
                            };
                            if ev.kind == EV_ABS {
                                if let Some(&(min, max)) = self.abs_ranges.get(&ev.code) {
                                    let norm = normalize_abs(ev.value, min, max);
                                    if norm.is_finite()
                                        && self.apply_abs_sample(ev.code, norm, &mut pressed_out)
                                    {
                                        activity = true;
                                    }
                                }
                            } else if ev.kind == EV_KEY {
                                let pressed = ev.value != 0;
                                let (rising, mapped, raw_code) =
                                    self.apply_key_sample(ev.code, pressed);
                                if rising {
                                    activity = true;
                                    pressed_out.push((mapped, raw_code));
                                }
                            }
                        }
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        return (true, activity, pressed_out);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(_) => return (false, activity, pressed_out),
                }
            }
        }
    }

    #[derive(Default)]
    pub(super) struct EvdevPollDelta {
        pub activity: bool,
        pub added_names: Vec<String>,
        pub removed_names: Vec<String>,
        pub removed_paths: Vec<PathBuf>,
        pub pressed_buttons: Vec<(usize, Option<MappedButton>, u32)>,
    }

    pub(super) struct LinuxEvdevManager {
        enabled: bool,
        devices: Vec<EvdevDevice>,
        last_scan: Instant,
    }

    impl LinuxEvdevManager {
        pub(super) fn disabled() -> Self {
            Self {
                enabled: false,
                devices: Vec::new(),
                last_scan: Instant::now() - Duration::from_secs(10),
            }
        }

        pub(super) fn new_enabled() -> Self {
            let mut mgr = Self {
                enabled: true,
                devices: Vec::new(),
                last_scan: Instant::now() - Duration::from_secs(10),
            };
            let _ = mgr.scan_now();
            mgr
        }

        pub(super) const fn is_enabled(&self) -> bool {
            self.enabled
        }

        pub(super) fn scan_now(&mut self) -> Vec<String> {
            self.last_scan = Instant::now();
            if !self.enabled {
                return Vec::new();
            }
            let already_open: HashSet<PathBuf> =
                self.devices.iter().map(|d| d.devpath.clone()).collect();
            let mut added = Vec::new();
            let Ok(entries) = std::fs::read_dir("/dev/input") else {
                return added;
            };
            let mut paths: Vec<(u32, PathBuf)> = Vec::new();
            for entry in entries.flatten() {
                let p = entry.path();
                if let Some(num) = p
                    .file_name()
                    .and_then(|s| s.to_str())
                    .and_then(|s| s.strip_prefix("event"))
                    .and_then(|s| s.parse::<u32>().ok())
                {
                    paths.push((num, p));
                }
            }
            paths.sort_by_key(|(num, _)| *num);
            for (_, path) in paths {
                let canon = canonical_devpath(&path);
                if already_open.contains(&canon) {
                    continue;
                }
                if let Some(dev) = EvdevDevice::try_open(&path) {
                    eprintln!(
                        "Linux evdev controller detected: {} ({})",
                        dev.name,
                        path.display()
                    );
                    added.push(dev.name.clone());
                    self.devices.push(dev);
                }
            }
            added
        }

        pub(super) fn poll(&mut self, force_rescan: bool) -> EvdevPollDelta {
            let mut delta = EvdevPollDelta::default();
            if !self.enabled {
                return delta;
            }
            if force_rescan || self.last_scan.elapsed() >= Duration::from_secs(2) {
                delta.added_names = self.scan_now();
            }
            let mut kept = Vec::with_capacity(self.devices.len());
            for mut dev in self.devices.drain(..) {
                let (alive, act, pressed) = dev.poll();
                delta.activity |= act;
                if alive {
                    let dev_idx = kept.len();
                    for (mapped, raw) in pressed {
                        delta.pressed_buttons.push((dev_idx, mapped, raw));
                    }
                    kept.push(dev);
                } else {
                    delta.removed_names.push(dev.name);
                    delta.removed_paths.push(dev.devpath);
                }
            }
            self.devices = kept;
            delta
        }

        pub(super) fn live_devices(&self) -> Vec<LiveHidDevice> {
            let mut occ_counts: HashMap<(Option<(u16, u16)>, String), u8> = HashMap::new();
            let mut out = Vec::with_capacity(self.devices.len());
            for dev in &self.devices {
                let occ_key = (dev.vid_pid, dev.name.to_ascii_lowercase());
                let occ = occ_counts.entry(occ_key).or_insert(0);
                let this_occ = *occ;
                *occ = occ.saturating_add(1).min(63);
                out.push(LiveHidDevice {
                    key: HidDeviceKey::new(dev.name.clone(), dev.vid_pid, this_occ),
                    axes: dev.axes.clone(),
                    buttons: dev.buttons.clone(),
                    ff_supported: dev.ff_supported,
                });
            }
            out
        }

        pub(super) fn devpath_for_index(&self, idx: usize) -> Option<&Path> {
            self.devices.get(idx).map(|d| d.devpath.as_path())
        }

        pub(super) fn print_devices(&self) -> usize {
            for dev in &self.devices {
                println!(
                    "  [evdev:{}] {} (axes: {}, buttons: {}, ff: {})",
                    dev.devpath.display(),
                    dev.name,
                    dev.axes.len(),
                    dev.buttons.len(),
                    dev.ff_supported
                );
            }
            self.devices.len()
        }
    }
}

/// Continuous hardware H-shifter gate state tracker (`RBR!0x00537a80` `RPL_FLAG_DIRECT_GEAR`).
///
/// Tracks discrete physical gear-gate microswitches (`0`=Reverse, `2..=7`=Gears 1..6): while any
/// gate is engaged, outputs `Some(gate)`; once all gates release back to the spring-centered
/// neutral gate after a gate was previously engaged, outputs `Some(1)` (Neutral). Remains `None`
/// while unused so sequential / automatic shifting is never overridden.
#[derive(Debug, Clone, Copy, Default)]
pub struct HShifterGateTracker {
    engaged: bool,
    active_gate: Option<usize>,
}

impl HShifterGateTracker {
    /// Updates the tracker from a live hardware gate reading (`Some(0)` or `Some(2..=7)` when in
    /// a physical gate, `None` when in the center neutral channel), defaulting to auto-neutral.
    #[cfg(test)]
    pub fn update(&mut self, held_gate: Option<usize>) -> Option<usize> {
        self.update_with_mode(held_gate, true)
    }

    /// Updates the tracker honoring `release_to_neutral` (`RBRControls` `AutoNeutral`).
    pub fn update_with_mode(
        &mut self,
        held_gate: Option<usize>,
        release_to_neutral: bool,
    ) -> Option<usize> {
        if let Some(gate) = held_gate {
            self.engaged = true;
            self.active_gate = Some(gate);
            Some(gate)
        } else if self.engaged {
            if release_to_neutral {
                self.active_gate = Some(1);
                Some(1)
            } else {
                self.active_gate
            }
        } else {
            None
        }
    }

    /// Resets the tracker (e.g. when switching back to sequential/automatic mode or on shifter disconnect).
    pub fn reset(&mut self) {
        self.engaged = false;
        self.active_gate = None;
    }
}

/// Returns `true` when an HID device name identifies a standalone dedicated USB H-shifter
/// (e.g. Thrustmaster TH8A/TH8S, SHH/SSH, Fanatec ClubSport Shifter, Logitech Driving Force
/// Shifter adapter) rather than an integrated steering wheel (`G27`/`G29`/`G920`).
#[must_use]
pub(crate) fn is_dedicated_shifter_name(name: &str) -> bool {
    let low = name.to_ascii_lowercase();
    low.contains("shifter")
        || low.contains("th8")
        || low.contains("shh")
        || low.contains("ssh")
        || low.contains("h-pattern")
        || low.contains("gearbox")
}

/// Selects the primary driving controller (steering wheel / gamepad), skipping standalone
/// dedicated USB H-shifters so an H-shifter enumerating first never steals steering/pedals.
#[must_use]
pub(crate) fn select_primary_device<Id: Copy, S: AsRef<str>>(
    devices: impl IntoIterator<Item = (Id, S)>,
) -> Option<(Id, S)> {
    devices
        .into_iter()
        .find(|(_, name)| !is_dedicated_shifter_name(name.as_ref()))
}

/// Returns `true` if `ButtonPressed` events from `device_name` should trigger [`PadActions`]
/// (skipping dedicated H-shifters whose gate switches collide with `North`/`West`/`Triggers`).
#[must_use]
pub(crate) fn routes_pad_actions(device_name: &str) -> bool {
    !is_dedicated_shifter_name(device_name)
}

/// Resolves an analog pedal/trigger channel from optional button value (`0.0..=1.0`) and
/// optional axis value (`-1.0..=+1.0`), avoiding any 50% dead hole at `axis == 0.0`,
/// preserving full-press (`1.0`) under `invert == true`, and preventing an unpressed
/// trigger button (`Some(0.0)`) from pinning an inverted analog pedal axis to `1.0`.
#[must_use]
pub(crate) fn resolve_pedal_input(btn: Option<f32>, axis: Option<f32>, invert: bool) -> f32 {
    let finite_btn = btn.filter(|v| v.is_finite());
    let finite_axis = axis.filter(|v| v.is_finite());
    let mut out = 0.0f32;
    // When inverted and a live analog axis is present, do not max against an unpressed `0.0`
    // trigger button (which `1.0 - 0.0` would falsely pin to `1.0`).
    if let Some(raw_btn) = finite_btn
        && (!invert || finite_axis.is_none())
    {
        let mut v = raw_btn.clamp(0.0, 1.0);
        if invert {
            v = 1.0 - v;
        }
        out = out.max(v);
    }
    if let Some(raw_axis) = finite_axis {
        let mut v = ((raw_axis + 1.0) * 0.5).clamp(0.0, 1.0);
        if invert {
            v = 1.0 - v;
        }
        out = out.max(v);
    }
    if out > 0.03 {
        out.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// Evaluates a single calibrated `SimRig` axis for the Controls Monitor, honoring `input.ini`
/// `InvertSteeringAxis` on steering (`A6-O4-7`).
#[inline]
fn monitor_axis_calibrated(
    kind: SimRigAxisKind,
    binding: &rbr_formats::sim_rig::AxisBinding,
    raw: f32,
    is_01: bool,
    invert_steering: bool,
) -> f32 {
    let mut cal = if kind.is_bipolar() {
        binding.cal.calibrate_bipolar(raw)
    } else {
        binding.cal.calibrate_unipolar(raw, is_01)
    };
    if kind == SimRigAxisKind::Steer && invert_steering {
        cal = -cal;
    }
    cal
}

/// Converts a calibrated bound steering axis into RBR steering polarity (`+1 = left, -1 = right`),
/// honoring `input.ini` `InvertSteeringAxis` (`A6-O4-7`).
#[inline]
fn bound_steer_raw(
    binding: &rbr_formats::sim_rig::AxisBinding,
    raw: f32,
    invert_steering: bool,
) -> (f32, f32) {
    let cal_x = binding.cal.calibrate_bipolar(raw);
    let steer_raw = if invert_steering { cal_x } else { -cal_x };
    (cal_x, steer_raw)
}

/// Converts an unbound primary `LeftStickX` reading directly into `(dz_x, steer_raw)` with zero
/// fabricated deadzone (`RBR!0x0044b040` / `PC_InputFilter.ini`, `A6-O4-8`).
#[inline]
fn unbound_stick_steer_raw(raw_x: f32, invert_steering: bool) -> (f32, f32) {
    let dz_x = if raw_x.is_finite() {
        raw_x.clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let steer_raw = if invert_steering { dz_x } else { -dz_x };
    (dz_x, steer_raw)
}

/// Resolves a combined throttle/brake wheel axis (`-1.0..=+1.0`, `input.ini` `InvertCombinedAxis`)
/// into `(throttle, brake)` when no separate trigger/pedal axes are reported.
#[must_use]
pub(crate) fn resolve_combined_pedals(raw_combined: Option<f32>, invert_combined: bool) -> (f32, f32) {
    let Some(raw) = raw_combined.filter(|v| v.is_finite()) else {
        return (0.0, 0.0);
    };
    let dz = apply_deadzone(raw, 0.05);
    let signed = if invert_combined { -dz } else { dz };
    if signed > 0.0 {
        (signed.clamp(0.0, 1.0), 0.0)
    } else if signed < 0.0 {
        (0.0, (-signed).clamp(0.0, 1.0))
    } else {
        (0.0, 0.0)
    }
}

/// Resolves analog clutch pull on a centered stick axis (`Axis::RightStickY`, `-1.0..=+1.0`),
/// honoring `input.ini` `InvertClutchAxis` while keeping resting `0.0` neutral in both polarities.
#[must_use]
pub(crate) fn resolve_clutch_axis(raw_ry: Option<f32>, invert_clutch: bool) -> f32 {
    let Some(ry) = raw_ry.filter(|v| v.is_finite()) else {
        return 0.0;
    };
    let signed = if invert_clutch { ry } else { -ry };
    if signed > 0.15 {
        signed.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// Resolves an analog handbrake pull on a centered axis (`Axis::RightStickX`, `-1.0..=+1.0`),
/// honoring `input.ini` `InvertHandbrakeAxis` while keeping resting `0.0` neutral in both polarities.
#[must_use]
pub(crate) fn resolve_handbrake_axis(raw_rx: Option<f32>, invert_handbrake: bool) -> f32 {
    let Some(rx) = raw_rx.filter(|v| v.is_finite()) else {
        return 0.0;
    };
    let signed = if invert_handbrake { -rx } else { rx };
    if signed > 0.15 {
        signed.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct RawPadPedalsAndAux {
    /// True when the HID device maps separate throttle/brake triggers/pedals (`RightTrigger2`,
    /// `LeftTrigger2`, `RightZ`, or `LeftZ`), even before any trigger event has populated live data.
    pub has_separate_pedals: bool,
    pub rt_btn: Option<f32>,
    pub rt_axis: Option<f32>,
    pub lt_btn: Option<f32>,
    pub lt_axis: Option<f32>,
    pub combined_axis: Option<f32>,
    pub handbrake_btn: bool,
    pub handbrake_axis: Option<f32>,
    pub clutch_axis: Option<f32>,
}

/// Resolves `(throttle, brake, handbrake, clutch)` from raw controller channels applying all
/// `input.ini` `[Settings]` pedal/auxiliary axis inversion flags.
#[must_use]
pub(crate) fn resolve_pad_pedals_and_aux(
    raw: &RawPadPedalsAndAux,
    settings: &InputSettings,
) -> (f32, f32, f32, f32) {
    let has_separate_pedals = raw.has_separate_pedals
        || raw.rt_btn.is_some()
        || raw.rt_axis.is_some()
        || raw.lt_btn.is_some()
        || raw.lt_axis.is_some();
    let (throttle, brake) = if has_separate_pedals {
        (
            resolve_pedal_input(raw.rt_btn, raw.rt_axis, settings.invert_throttle),
            resolve_pedal_input(raw.lt_btn, raw.lt_axis, settings.invert_brake),
        )
    } else {
        resolve_combined_pedals(raw.combined_axis, settings.invert_combined)
    };
    let hb_axis = resolve_handbrake_axis(raw.handbrake_axis, settings.invert_handbrake);
    let handbrake = if raw.handbrake_btn {
        1.0
    } else {
        hb_axis
    };
    let clutch = resolve_clutch_axis(raw.clutch_axis, settings.invert_clutch);
    (throttle, brake, handbrake, clutch)
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct FfbTargets {
    strong_gain: f32,
    weak_gain: f32,
    active: bool,
}

fn compute_ffb_targets(ffb_output: f32, impact_impulse_ns: f32, rumble_hold_gain: f32) -> FfbTargets {
    let ffb_clean = if ffb_output.is_finite() { ffb_output } else { 0.0 };
    let impact_clean = if impact_impulse_ns.is_finite() {
        impact_impulse_ns.max(0.0)
    } else {
        0.0
    };
    let hold_clean = if rumble_hold_gain.is_finite() {
        rumble_hold_gain.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let rack_mag = (ffb_clean.abs() * 0.85).clamp(0.0, 1.0);
    let impact_mag = (impact_clean / 8_000.0).clamp(0.0, 1.0).max(hold_clean);
    if rack_mag < 0.06 && impact_mag < 0.12 {
        FfbTargets {
            strong_gain: 0.0,
            weak_gain: 0.0,
            active: false,
        }
    } else {
        FfbTargets {
            strong_gain: impact_mag.max(rack_mag * 0.65).clamp(0.0, 1.0),
            weak_gain: rack_mag.clamp(0.0, 1.0),
            active: true,
        }
    }
}

#[cfg(any(not(target_os = "linux"), test))]
trait FfbHandle {
    fn set_gain(&self, gain: f32);
    fn play(&self);
    fn stop(&self);
}

#[cfg(not(target_os = "linux"))]
impl FfbHandle for Effect {
    fn set_gain(&self, gain: f32) {
        let _ = Effect::set_gain(self, gain);
    }

    fn play(&self) {
        let _ = Effect::play(self);
    }

    fn stop(&self) {
        let _ = Effect::stop(self);
    }
}

#[cfg(any(not(target_os = "linux"), test))]
struct PersistentFfbEffects<Id, H> {
    device_id: Id,
    strong: H,
    weak: H,
    playing: bool,
}

#[cfg(any(not(target_os = "linux"), test))]
impl<Id, H: FfbHandle> PersistentFfbEffects<Id, H> {
    fn stop_motors(&mut self) {
        if self.playing {
            self.strong.set_gain(0.0);
            self.weak.set_gain(0.0);
            self.strong.stop();
            self.weak.stop();
            self.playing = false;
        }
    }
}

#[cfg(any(not(target_os = "linux"), test))]
fn apply_ffb_step<Id, H, F>(
    state: &mut Option<PersistentFfbEffects<Id, H>>,
    active_device: Option<Id>,
    ffb_output: f32,
    impact_impulse_ns: f32,
    rumble_hold_gain: f32,
    mut create_pair: F,
) where
    Id: Copy + PartialEq,
    H: FfbHandle,
    F: FnMut(Id) -> Option<(H, H)>,
{
    let Some(id) = active_device else {
        if let Some(mut old) = state.take() {
            old.stop_motors();
        }
        return;
    };

    let targets = compute_ffb_targets(ffb_output, impact_impulse_ns, rumble_hold_gain);
    if !targets.active {
        if let Some(st) = state.as_mut() {
            if st.device_id != id {
                st.stop_motors();
                *state = None;
            } else {
                st.stop_motors();
            }
        }
        return;
    }

    let needs_create = state.as_ref().is_none_or(|st| st.device_id != id);
    if needs_create {
        if let Some(mut old) = state.take() {
            old.stop_motors();
        }
        if let Some((strong, weak)) = create_pair(id) {
            *state = Some(PersistentFfbEffects {
                device_id: id,
                strong,
                weak,
                playing: false,
            });
        }
    }

    if let Some(st) = state.as_mut() {
        st.strong.set_gain(targets.strong_gain);
        st.weak.set_gain(targets.weak_gain);
        if !st.playing {
            st.strong.play();
            st.weak.play();
            st.playing = true;
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn create_gilrs_ffb_pair(gilrs: &mut Gilrs, id: GamepadId) -> Option<(Effect, Effect)> {
    let replay = Replay {
        after: Ticks::from_ms(0),
        play_for: Ticks::from_ms(1000),
        with_delay: Ticks::from_ms(0),
    };
    let strong = EffectBuilder::new()
        .add_effect(BaseEffect {
            kind: BaseEffectType::Strong {
                magnitude: u16::MAX,
            },
            scheduling: replay,
            ..BaseEffect::default()
        })
        .repeat(Repeat::Infinitely)
        .gamepads(&[id])
        .finish(gilrs)
        .ok()?;
    let weak = EffectBuilder::new()
        .add_effect(BaseEffect {
            kind: BaseEffectType::Weak {
                magnitude: u16::MAX,
            },
            scheduling: replay,
            ..BaseEffect::default()
        })
        .repeat(Repeat::Infinitely)
        .gamepads(&[id])
        .finish(gilrs)
        .ok()?;
    Some((strong, weak))
}

/// Manages optional `gilrs` HID state and produces merged [`CarInputs`] each frame using RBR's
/// authentic `PC_InputFilter.ini` & `input.ini` steering filter (`RBR!0x0048b310`, `0x0048af90`,
/// `0x0048a4e0`).
pub struct InputManager {
    #[cfg(not(target_os = "linux"))]
    gilrs: Option<Gilrs>,
    pub active_pad_name: Option<String>,
    #[cfg(not(target_os = "linux"))]
    primary_pad_id: Option<GamepadId>,
    /// Loaded `PC_InputFilter.ini` steering filter channels (`STEER::BUTTON_DIGITAL`, `STEER::STICK`, `STEER::AXIS`).
    filter: InputFilterConfig,
    /// Loaded `input.ini` `[Settings]` axis inversion flags.
    settings: InputSettings,
    /// User-configurable keyboard action bindings (`RBR!0x005929a0`, `RBR!0x0057b420`,
    /// `saves/keybindings.ini`).
    bindings: ControlBindings,
    /// Filtered digital keyboard steering state (`-1.0` right .. `+1.0` left).
    kb_steer_state: f32,
    /// Filtered analog gamepad stick steering state (`-1.0` right .. `+1.0` left).
    pad_steer_state: f32,
    /// Per-pedal filter smoothing state (`[throttle, brake, handbrake, clutch]`, `FE[116]`).
    pedal_filter_states: [f32; 4],
    /// Continuous USB H-shifter gate state tracker (auto-returns to Neutral on release).
    hshifter: HShifterGateTracker,
    /// Tracks whether the OS window currently has focus; when `false`, HID events are drained
    /// without feeding live steering/pedals/buttons into the vehicle.
    window_focused: bool,
    /// High-cadence directional signed constant-force wheel controller (`RBR!0x004c6b40`,
    /// `NGP.dll!0x100646b0`, `NGP.dll!0x1003c410`, `RR-3`).
    constant_force: ConstantForceController,
    /// Cached `[NGP] ffbRate`, `FF_AUTOCENTER`, and optional Win32 HWND for hotplug & deferred FFB probe.
    ffb_rate_hz: u32,
    ffb_autocenter: bool,
    attached_hwnd: Option<isize>,
    /// Retail `CFFBController` impact jolt & rumble timer state (`RBR!0x00491480` + `0x00491520`).
    impact_ffb: ImpactFfbState,
    /// Diagnostic counter of `stop_ffb()` calls (used to guard against `FF_TEST` frame-kill regressions).
    #[cfg(test)]
    stop_ffb_calls: usize,
    /// Persistent Strong + Weak `Repeat::Infinitely` gamepad rumble fallback when no constant-force
    /// wheel is attached (updated via `set_gain`/`play`/`stop` without leaking `gilrs` effect IDs).
    #[cfg(not(target_os = "linux"))]
    ff_state: Option<PersistentFfbEffects<GamepadId, Effect>>,
    /// Pure-Rust Linux `evdev` `FF_RUMBLE` gamepad fallback when no constant-force wheel is active.
    #[cfg(target_os = "linux")]
    linux_rumble: Option<LinuxEvdevRumble>,
    last_ff_update: Instant,
    /// Multi-USB sim-rig axis calibration, H-shifter, and joy-to-key configuration (`controls.ini`).
    sim_rig: SimRigConfig,
    /// Active car's `RBRControls` `CarInfo.ini` gearbox profile (H-pattern, Synchro/Dogbox, dogleg).
    active_car_gearbox: Option<RbrControlsCarEntry>,
    /// Active car's highest valid gearbox index (e.g., `6` for 5-speed, `7` for 6-speed).
    active_car_max_gear: usize,
    /// Cached raw HID axis & button values updated directly from `gilrs` events (safe for `Unknown`).
    #[cfg(not(target_os = "linux"))]
    raw_axes: HashMap<(GamepadId, u32), f32>,
    /// Deferred latest sample for axes whose very first unseen packet arrived in a multi-event burst,
    /// preserving the first resting sample for Frame-0 capture baselines (`AX5-6`).
    #[cfg(not(target_os = "linux"))]
    deferred_raw_axes: HashMap<(GamepadId, u32), f32>,
    #[cfg(not(target_os = "linux"))]
    raw_buttons: HashMap<(GamepadId, u32), (bool, f32)>,
    /// Pure-Rust Linux `/dev/input/event*` `evdev` backend covering ALL Linux wheels, pedals,
    /// H-shifters, handbrakes, button boxes, and gamepads (zero `gilrs` / `libudev-sys`).
    #[cfg(target_os = "linux")]
    linux_evdev: linux_evdev::LinuxEvdevManager,
    /// Stateful joy-to-key evaluator (Instant / ShortHold / LongHold + Driving/Menu context).
    joy_eval: JoyToKeyEvaluator,
    /// Anti-bounce cooldowns for sequential shift paddles (`seq_debounce_ms`).
    seq_up_cooldown_s: f32,
    seq_down_cooldown_s: f32,
    /// Retail `[NGP] inputRate` (`0..=1000` Hz) async control packet & atomic steering handoff
    /// (`NGP.dll!0x1008e380`, `0x1008ea30`).
    async_poller: AsyncInputPoller,
    /// Live car gearbox index (`0=R, 1=N, 2=1st, ...`) used for duplicate H-shifter suppression
    /// (`NGP.dll!0x1008eb43..0x1008eb48`).
    live_gear_0based: i32,
    /// Latched HID button/axis activity observed during `drain_events_inner()` (e.g., when
    /// `poll_joy_to_key()` runs before `poll_any_gamepad_activity()` in the same frame, `A6-8`).
    pending_gamepad_activity: bool,
}

impl InputManager {
    #[must_use]
    pub fn new(enable_gamepad: bool) -> Self {
        Self::new_with_game_root(enable_gamepad, None)
    }

    /// Reloads `PC_InputFilter.ini`, `input.ini`, and `[NGP] ffbRate` from `game_root` after a
    /// live game-folder switch without resetting the active `gilrs` HID connection.
    pub fn reload_game_root_configs(&mut self, game_root: Option<&Path>) {
        let (filter, settings) = load_rbr_input_configs(game_root);
        self.filter = filter;
        self.settings = settings;
        let (ffb_rate_hz, input_rate_hz) = game_root
            .map(load_ngp_ini_settings)
            .map_or((DEFAULT_FFB_RATE_HZ, MAX_NGP_INPUT_RATE_HZ), |ngp| {
                (
                    ngp.ffb_rate_hz.min(crate::ffb::MAX_FFB_RATE_HZ),
                    ngp.input_rate_hz.min(MAX_NGP_INPUT_RATE_HZ),
                )
            });
        self.ffb_rate_hz = ffb_rate_hz;
        self.constant_force.set_rate_hz(ffb_rate_hz);
        #[cfg(not(target_os = "linux"))]
        let hid_active = self.gilrs.is_some();
        #[cfg(target_os = "linux")]
        let hid_active = self.linux_evdev.is_enabled();
        self.async_poller = AsyncInputPoller::new(input_rate_hz, hid_active);
        if hid_active {
            self.try_reprobe_constant_force(None);
        }
    }

    /// Initializes the input manager, loading `PC_InputFilter.ini` (fallback `PC_InputFilter.ini.bak`)
    /// and `input.ini` from `game_root` when provided.
    ///
    /// Provenance: rbr_sse_non4gb:0x0048b310, rbr_sse_non4gb:0x0048af90, rbr_sse_non4gb:0x0048a4e0
    #[must_use]
    pub fn new_with_game_root(enable_gamepad: bool, game_root: Option<&Path>) -> Self {
        let (filter, settings) = load_rbr_input_configs(game_root);
        let now = Instant::now();
        if !enable_gamepad {
            return Self {
                #[cfg(not(target_os = "linux"))]
                gilrs: None,
                active_pad_name: None,
                #[cfg(not(target_os = "linux"))]
                primary_pad_id: None,
                filter,
                settings,
                bindings: ControlBindings::default(),
                kb_steer_state: 0.0,
                pad_steer_state: 0.0,
                pedal_filter_states: [0.0; 4],
                hshifter: HShifterGateTracker::default(),
                window_focused: true,
                constant_force: ConstantForceController::disconnected(),
                ffb_rate_hz: DEFAULT_FFB_RATE_HZ,
                ffb_autocenter: true,
                attached_hwnd: None,
                impact_ffb: ImpactFfbState::default(),
                #[cfg(test)]
                stop_ffb_calls: 0,
                #[cfg(not(target_os = "linux"))]
                ff_state: None,
                #[cfg(target_os = "linux")]
                linux_rumble: None,
                last_ff_update: now,
                sim_rig: SimRigConfig::default(),
                active_car_gearbox: None,
                active_car_max_gear: 7,
                #[cfg(not(target_os = "linux"))]
                raw_axes: HashMap::new(),
                #[cfg(not(target_os = "linux"))]
                deferred_raw_axes: HashMap::new(),
                #[cfg(not(target_os = "linux"))]
                raw_buttons: HashMap::new(),
                #[cfg(target_os = "linux")]
                linux_evdev: linux_evdev::LinuxEvdevManager::disabled(),
                joy_eval: JoyToKeyEvaluator::default(),
                seq_up_cooldown_s: 0.0,
                seq_down_cooldown_s: 0.0,
                async_poller: AsyncInputPoller::new(0, false),
                live_gear_0based: 1,
                pending_gamepad_activity: false,
            };
        }
        let (ffb_rate_hz, input_rate_hz) = game_root
            .map(load_ngp_ini_settings)
            .map_or((DEFAULT_FFB_RATE_HZ, MAX_NGP_INPUT_RATE_HZ), |ngp| {
                (
                    ngp.ffb_rate_hz.min(crate::ffb::MAX_FFB_RATE_HZ),
                    ngp.input_rate_hz.min(MAX_NGP_INPUT_RATE_HZ),
                )
            });
        let constant_force = ConstantForceController::probe_native(ffb_rate_hz);
        if let Some(cf_name) = constant_force.device_name() {
            eprintln!(
                "Constant-force FFB wheel detected: {cf_name} ({} Hz)",
                constant_force.rate_hz()
            );
        }
        #[cfg(target_os = "linux")]
        {
            let linux_evdev = linux_evdev::LinuxEvdevManager::new_enabled();
            let live = linux_evdev.live_devices();
            let active_pad_name = select_primary_device(
                live.iter()
                    .enumerate()
                    .map(|(idx, d)| (idx, d.key.name.as_str())),
            )
            .map(|(_, name)| name.to_string());
            if let Some(name) = &active_pad_name {
                eprintln!("Input controller detected: {name}");
            }
            Self {
                active_pad_name,
                filter,
                settings,
                bindings: ControlBindings::default(),
                kb_steer_state: 0.0,
                pad_steer_state: 0.0,
                pedal_filter_states: [0.0; 4],
                hshifter: HShifterGateTracker::default(),
                window_focused: true,
                constant_force,
                ffb_rate_hz,
                ffb_autocenter: true,
                attached_hwnd: None,
                impact_ffb: ImpactFfbState::default(),
                #[cfg(test)]
                stop_ffb_calls: 0,
                linux_rumble: None,
                last_ff_update: now,
                sim_rig: SimRigConfig::default(),
                active_car_gearbox: None,
                active_car_max_gear: 7,
                linux_evdev,
                joy_eval: JoyToKeyEvaluator::default(),
                seq_up_cooldown_s: 0.0,
                seq_down_cooldown_s: 0.0,
                async_poller: AsyncInputPoller::new(input_rate_hz, true),
                live_gear_0based: 1,
                pending_gamepad_activity: false,
            }
        }
        #[cfg(not(target_os = "linux"))]
        {
            // Disable `gilrs` default filters (`Jitter` + 2D radial `deadzone`) so racing wheels &
            // pedals keep full resolution and uncoupled axes (`AX5-2`).
            let builder = GilrsBuilder::new()
                .with_default_filters(false)
                .set_update_state(false);
            match builder.build() {
                Ok(gilrs) => {
                    let first_primary = select_primary_device(
                        gilrs
                            .gamepads()
                            .filter(|(_, gp)| gp.is_connected())
                            .map(|(id, gp)| (id, gp.name().to_string())),
                    );
                    if let Some((_, name)) = &first_primary {
                        eprintln!("Input controller detected: {name}");
                    }
                    Self {
                        gilrs: Some(gilrs),
                        primary_pad_id: first_primary.as_ref().map(|(id, _)| *id),
                        active_pad_name: first_primary.map(|(_, name)| name),
                        filter,
                        settings,
                        bindings: ControlBindings::default(),
                        kb_steer_state: 0.0,
                        pad_steer_state: 0.0,
                        pedal_filter_states: [0.0; 4],
                        hshifter: HShifterGateTracker::default(),
                        window_focused: true,
                        constant_force,
                        ffb_rate_hz,
                        ffb_autocenter: true,
                        attached_hwnd: None,
                        impact_ffb: ImpactFfbState::default(),
                        #[cfg(test)]
                        stop_ffb_calls: 0,
                        ff_state: None,
                        last_ff_update: now,
                        sim_rig: SimRigConfig::default(),
                        active_car_gearbox: None,
                        active_car_max_gear: 7,
                        raw_axes: HashMap::new(),
                        deferred_raw_axes: HashMap::new(),
                        raw_buttons: HashMap::new(),
                        joy_eval: JoyToKeyEvaluator::default(),
                        seq_up_cooldown_s: 0.0,
                        seq_down_cooldown_s: 0.0,
                        async_poller: AsyncInputPoller::new(input_rate_hz, true),
                        live_gear_0based: 1,
                        pending_gamepad_activity: false,
                    }
                }
                Err(err) => {
                    eprintln!("Gamepad/wheel subsystem unavailable ({err}); using keyboard controls");
                    Self {
                        gilrs: None,
                        active_pad_name: None,
                        primary_pad_id: None,
                        filter,
                        settings,
                        bindings: ControlBindings::default(),
                        kb_steer_state: 0.0,
                        pad_steer_state: 0.0,
                        pedal_filter_states: [0.0; 4],
                        hshifter: HShifterGateTracker::default(),
                        window_focused: true,
                        constant_force,
                        ffb_rate_hz,
                        ffb_autocenter: true,
                        attached_hwnd: None,
                        impact_ffb: ImpactFfbState::default(),
                        #[cfg(test)]
                        stop_ffb_calls: 0,
                        ff_state: None,
                        last_ff_update: now,
                        sim_rig: SimRigConfig::default(),
                        active_car_gearbox: None,
                        active_car_max_gear: 7,
                        raw_axes: HashMap::new(),
                        deferred_raw_axes: HashMap::new(),
                        raw_buttons: HashMap::new(),
                        joy_eval: JoyToKeyEvaluator::default(),
                        seq_up_cooldown_s: 0.0,
                        seq_down_cooldown_s: 0.0,
                        async_poller: AsyncInputPoller::new(input_rate_hz, false),
                        live_gear_0based: 1,
                        pending_gamepad_activity: false,
                    }
                }
            }
        }
    }

    /// Sets the live 0-based vehicle gear (`0=R, 1=N, 2=1st, ...`) for `NgpControlPacket::pack`
    /// duplicate H-shifter suppression (`NGP.dll!0x1008eb43`).
    pub fn set_live_gear_0based(&mut self, gear_0based: i32) {
        self.live_gear_0based = gear_0based;
    }

    /// Lock-free read of the latest published steering axis (`NGP.dll!0x1008e9c0` / `0x100646b0`).
    #[must_use]
    pub fn latest_async_steer(&self) -> f32 {
        self.async_poller.latest_steer()
    }

    /// Drains queued [`NgpControlPacket`] handoff packets in FIFO order (`NGP.dll!0x1008ea30`).
    #[must_use]
    pub fn drain_ngp_packets(&self) -> Vec<NgpControlPacket> {
        self.async_poller.drain_packets()
    }

    /// Returns a copy of the active `PC_InputFilter.ini` steering filter settings.
    #[must_use]
    pub const fn filter_config(&self) -> InputFilterConfig {
        self.filter
    }

    /// Updates live steering filter calibration parameters (`PC_InputFilter.ini`).
    pub fn set_filter_config(&mut self, cfg: InputFilterConfig) {
        self.filter = cfg;
    }

    /// Updates live keyboard control bindings (`RBR!0x005929a0`, `RBR!0x0057b420`).
    pub fn set_bindings(&mut self, bindings: ControlBindings) {
        self.bindings = bindings;
    }

    /// Applies updated multi-USB sim-rig configuration (`controls.ini`) live, resetting transient
    /// H-shifter & joy-to-key latches so menu capture presses never leak into driving, and
    /// re-probing native constant-force FFB whenever the bound steering device changes (`A6-O1-1`).
    pub fn set_sim_rig_config(&mut self, cfg: SimRigConfig) {
        let prev_steer = self
            .sim_rig
            .steer
            .device
            .as_ref()
            .map(|d| d.name.clone());
        let next_steer = cfg.steer.device.as_ref().map(|d| d.name.clone());
        self.sim_rig = cfg;
        self.hshifter.reset();
        self.joy_eval.reset();
        self.seq_up_cooldown_s = 0.0;
        self.seq_down_cooldown_s = 0.0;
        #[cfg(not(target_os = "linux"))]
        let hid_active = self.gilrs.is_some();
        #[cfg(target_os = "linux")]
        let hid_active = self.linux_evdev.is_enabled();
        if hid_active && prev_steer != next_steer {
            self.try_reprobe_constant_force(None);
        }
    }

    /// Returns the active sim-rig configuration.
    #[cfg(test)]
    #[must_use]
    pub const fn sim_rig_config(&self) -> &SimRigConfig {
        &self.sim_rig
    }

    /// Updates active car's `RBRControls` `CarInfo.ini` gearbox profile and gear count.
    pub fn set_active_car_gearbox(
        &mut self,
        entry: Option<RbrControlsCarEntry>,
        max_gear_idx: usize,
    ) {
        self.active_car_gearbox = entry;
        self.active_car_max_gear = max_gear_idx.clamp(2, 7);
        self.hshifter.reset();
    }

    /// Computes effective physics [`ClutchBiteMode`] and threshold for the active car & config.
    #[must_use]
    pub fn effective_clutch_bite(&self) -> (ClutchBiteMode, f32) {
        let hs = &self.sim_rig.hshifter;
        let thresh = hs.clutch_bite_threshold.clamp(0.05, 0.95);
        if !hs.enabled {
            return (ClutchBiteMode::Normal, thresh);
        }
        let h_active = self.effective_hpattern_enabled();
        if !h_active {
            return (ClutchBiteMode::Normal, thresh);
        }
        let mode = match hs.clutch_bite {
            SimRigClutchBite::Off => ClutchBiteMode::Normal,
            SimRigClutchBite::Synchro => ClutchBiteMode::Synchro,
            SimRigClutchBite::Dogbox => ClutchBiteMode::Dogbox,
            SimRigClutchBite::AutoDetect => match self.active_car_gearbox.as_ref() {
                Some(e) if e.engagement == RbrControlsEngagement::Synchro => {
                    ClutchBiteMode::Synchro
                }
                _ => ClutchBiteMode::Dogbox,
            },
        };
        (mode, thresh)
    }

    #[must_use]
    fn effective_hpattern_enabled(&self) -> bool {
        let hs = &self.sim_rig.hshifter;
        if !hs.enabled {
            return false;
        }
        match hs.mode {
            HShifterMode::HPattern => true,
            HShifterMode::Sequential => false,
            HShifterMode::AutoDetect => self
                .active_car_gearbox
                .as_ref()
                .and_then(|e| e.h_pattern)
                .unwrap_or(true),
        }
    }

    #[must_use]
    fn effective_dogleg_enabled(&self) -> bool {
        self.sim_rig.hshifter.dogleg_auto
            && self.active_car_max_gear <= 6
            && self.active_car_gearbox.as_ref().is_some_and(|e| e.dogleg)
    }

    /// Returns the active keyboard control bindings.
    #[must_use]
    pub const fn bindings(&self) -> &ControlBindings {
        &self.bindings
    }

    /// Clears filtered digital keyboard and analog gamepad steering states so residual deflection
    /// never carries across an instant stage restart.
    pub fn reset_steering_state(&mut self) {
        self.kb_steer_state = 0.0;
        self.pad_steer_state = 0.0;
        self.pedal_filter_states = [0.0; 4];
    }

    #[cfg(test)]
    #[must_use]
    pub const fn steer_states(&self) -> (f32, f32) {
        (self.kb_steer_state, self.pad_steer_state)
    }

    #[cfg(test)]
    pub fn set_steer_states(&mut self, kb_steer: f32, pad_steer: f32) {
        self.kb_steer_state = kb_steer;
        self.pad_steer_state = pad_steer;
    }

    /// Returns the currently persisted key name for `action` (empty string if unbound).
    #[must_use]
    pub fn binding_name(&self, action: BindAction) -> &str {
        self.bindings.get(action)
    }

    /// Returns whether `code` is currently bound to `action`.
    #[must_use]
    pub fn matches_action(&self, action: BindAction, code: KeyCode) -> bool {
        let name = self.bindings.get(action).trim();
        !name.is_empty() && parse_key_code(name) == Some(code)
    }

    /// Returns whether `code` is bound to any continuous held driving action (`Throttle`, `Brake`,
    /// `SteerLeft`, `SteerRight`, `Handbrake`, `Clutch`, or `IgnitionStarter`).
    #[must_use]
    pub fn is_bound_held_action(&self, code: KeyCode) -> bool {
        HELD_BIND_ACTIONS
            .iter()
            .any(|&act| self.matches_action(act, code))
    }

    /// Returns whether `code` is explicitly bound to any [`BindAction`] (held or discrete).
    #[must_use]
    pub fn is_any_bound_action(&self, code: KeyCode) -> bool {
        BindAction::ALL
            .iter()
            .any(|&act| self.matches_action(act, code))
    }

    /// Immediately silences active force-feedback motors without destroying persistent effect handles
    /// (called on pause, menu open, replay switch, focus loss, minimized resize, and full restart).
    pub fn stop_ffb(&mut self) {
        #[cfg(test)]
        {
            self.stop_ffb_calls = self.stop_ffb_calls.saturating_add(1);
        }
        self.impact_ffb.reset();
        self.constant_force.stop();
        #[cfg(not(target_os = "linux"))]
        if let Some(st) = self.ff_state.as_mut() {
            st.stop_motors();
        }
        #[cfg(target_os = "linux")]
        if let Some(rumble) = self.linux_rumble.as_mut() {
            rumble.stop();
        }
    }

    /// Configures hardware wheel autocenter spring (`RBR!0x004cb6f0`, `FF_AUTOCENTER`).
    pub fn set_ffb_autocenter(&mut self, enabled: bool) {
        self.ffb_autocenter = enabled;
        self.constant_force.set_autocenter(enabled);
    }

    /// Attaches the real created OS window handle (`HWND` on Windows) so DirectInput8
    /// `DISCL_EXCLUSIVE` FFB acquires the viewer's own window instead of `GetDesktopWindow()`
    /// (`RBR!0x004ccadb..0x004ccaec`).
    #[cfg_attr(not(target_os = "windows"), allow(dead_code))]
    pub fn attach_window_hwnd(&mut self, hwnd: isize) {
        if hwnd != 0 {
            self.attached_hwnd = Some(hwnd);
        }
        #[cfg(target_os = "windows")]
        {
            if !self.constant_force.is_connected() && hwnd != 0 {
                let pref = self
                    .sim_rig
                    .steer
                    .device
                    .as_ref()
                    .map(|d| d.name.as_str());
                let probed = ConstantForceController::probe_native_with_hwnd_and_name(
                    self.ffb_rate_hz,
                    Some(hwnd),
                    pref,
                );
                if let Some(cf_name) = probed.device_name() {
                    eprintln!(
                        "Constant-force FFB wheel detected (HWND attached): {cf_name} ({} Hz)",
                        probed.rate_hz()
                    );
                    probed.set_autocenter(self.ffb_autocenter);
                    self.constant_force = probed;
                }
            }
        }
        #[cfg(not(target_os = "windows"))]
        {
            let _ = (hwnd, self.ffb_rate_hz, self.ffb_autocenter);
        }
    }

    fn constant_force_matches_name(cf_name: &str, dev_name: &str) -> bool {
        let a = cf_name.trim().to_ascii_lowercase();
        let b = dev_name.trim().to_ascii_lowercase();
        !a.is_empty() && !b.is_empty() && (a == b || a.contains(&b) || b.contains(&a))
    }

    fn maybe_disconnect_constant_force(&mut self, disconnected_name: &str) {
        if self
            .constant_force
            .device_name()
            .is_some_and(|cf| Self::constant_force_matches_name(cf, disconnected_name))
        {
            self.constant_force = ConstantForceController::disconnected();
        }
    }

    fn try_reprobe_constant_force(&mut self, preferred_name: Option<&str>) {
        let pref = self
            .sim_rig
            .steer
            .device
            .as_ref()
            .map(|d| d.name.as_str())
            .or(preferred_name);
        if self.constant_force.is_connected() {
            // If a specific steering device is preferred (`sim_rig.steer.device`) and the
            // currently connected FFB backend targets a different wheel, probe for the preferred
            // wheel and switch only if it is actually present (`A6-O1-1`).
            if let Some(want) = pref
                && !self
                    .constant_force
                    .device_name()
                    .is_some_and(|cf| Self::constant_force_matches_name(cf, want))
            {
                let probed = ConstantForceController::probe_native_with_hwnd_and_name(
                    self.ffb_rate_hz,
                    self.attached_hwnd,
                    Some(want),
                );
                if let Some(cf_name) = probed.device_name()
                    && Self::constant_force_matches_name(cf_name, want)
                {
                    eprintln!(
                        "Constant-force FFB wheel switched to preferred device: {cf_name} ({} Hz)",
                        probed.rate_hz()
                    );
                    probed.set_autocenter(self.ffb_autocenter);
                    self.constant_force = probed;
                }
            }
            return;
        }
        let probed = ConstantForceController::probe_native_with_hwnd_and_name(
            self.ffb_rate_hz,
            self.attached_hwnd,
            pref,
        );
        if let Some(cf_name) = probed.device_name() {
            eprintln!(
                "Constant-force FFB wheel connected (hotplug): {cf_name} ({} Hz)",
                probed.rate_hz()
            );
            probed.set_autocenter(self.ffb_autocenter);
            self.constant_force = probed;
        }
    }

    #[cfg(test)]
    #[must_use]
    pub const fn stop_ffb_call_count(&self) -> usize {
        self.stop_ffb_calls
    }

    #[cfg(test)]
    pub fn reset_stop_ffb_call_count(&mut self) {
        self.stop_ffb_calls = 0;
    }

    /// Returns `true` when a native signed constant-force steering wheel is active (`RR-3`).
    #[cfg(test)]
    #[must_use]
    pub fn has_constant_force_wheel(&self) -> bool {
        self.constant_force.is_connected()
    }

    /// Returns the most recently commanded signed constant-force magnitude (`-10_000..=+10_000`).
    #[cfg(test)]
    #[must_use]
    pub fn constant_force_magnitude(&self) -> i32 {
        self.constant_force.last_commanded_magnitude()
    }

    /// Drives connected directional constant-force steering wheels at high cadence from NGP 7.5
    /// shaped signed torque (`ffb_di_magnitude` in `-10_000..=+10_000`, `RBR!0x004c6b40`,
    /// `NGP.dll!0x100646b0`, `NGP.dll!0x1003c410`, `RR-3`), falling back cleanly to persistent
    /// `gilrs` Strong+Weak vibration motors for gamepads when no constant-force steering wheel
    /// is attached.
    pub fn update_ffb(&mut self, ffb_output: f32, ffb_di_magnitude: i32, impact_impulse_ns: f32) {
        self.update_ffb_with_impact_state(
            ffb_output,
            ffb_di_magnitude,
            impact_impulse_ns,
            1400.0,
            [0.0; 2],
            1.0 / 60.0,
        );
    }

    /// Drives connected directional constant-force wheels and gamepad rumble fallback with full
    /// retail `CFFBController::OnCarDamage` (`0x00491480` + NGP mass scaling) and `OnTyreNoise`
    /// (`0x00491520` front-wheel bump rumble) integration.
    pub fn update_ffb_with_impact_state(
        &mut self,
        ffb_output: f32,
        ffb_di_magnitude: i32,
        impact_impulse_ns: f32,
        car_mass_kg: f32,
        front_wheel_bumps: [f32; 2],
        dt_s: f32,
    ) {
        if !self.window_focused {
            self.stop_ffb();
            return;
        }
        self.impact_ffb.on_car_damage(impact_impulse_ns, car_mass_kg);
        for (wi, &bump) in front_wheel_bumps.iter().enumerate() {
            self.impact_ffb.on_tyre_bump(wi, bump);
        }
        let (_heavy_jolt, rumble_hold_gain) = self.impact_ffb.step(dt_s);

        // 1. Directional signed constant-force wheel path (`A6-O4-10`): honor authoritative
        //    signed DI magnitude directly (including deadzone-zeroed `0`, `NGP.dll!0x100646b0`).
        //    Retail `0x00491480` never injects an impact-jolt offset into steering `ConstantForce`;
        //    `self.impact_ffb` stays solely for the unsigned gamepad rumble fallback below.
        //    Guard against non-finite atomic steer snapshots from `NGP.dll!0x1008e9c0`.
        let live_steer_ok = self.async_poller.latest_steer().is_finite();
        let di_mag = if live_steer_ok {
            ffb_di_magnitude.clamp(-DI_FF_NOMINALMAX, DI_FF_NOMINALMAX)
        } else {
            0
        };
        self.constant_force.set_target_magnitude(di_mag);
        if self.constant_force.is_connected() {
            #[cfg(not(target_os = "linux"))]
            if let Some(st) = self.ff_state.as_mut() {
                st.stop_motors();
            }
            #[cfg(target_os = "linux")]
            if let Some(rumble) = self.linux_rumble.as_mut() {
                rumble.stop();
            }
            return;
        }

        // 2. Gamepad unsigned rumble fallback (rate-limited to avoid HID vibration queue stalls).
        if self.last_ff_update.elapsed().as_millis() < 35 {
            return;
        }
        self.last_ff_update = Instant::now();

        #[cfg(target_os = "linux")]
        {
            if !self.linux_evdev.is_enabled() {
                return;
            }
            let live = self.linux_evdev.live_devices();
            let steer_ff_idx = if self.sim_rig.steer.device.is_some() {
                resolve_device_index(&live, &self.sim_rig.steer.device)
                    .filter(|&idx| live[idx].ff_supported)
            } else {
                None
            };
            let preferred_idx = steer_ff_idx
                .or_else(|| {
                    live.iter()
                        .position(|d| d.ff_supported && !is_dedicated_shifter_name(&d.key.name))
                });
            let active_path = preferred_idx.and_then(|i| self.linux_evdev.devpath_for_index(i));
            let Some(devpath) = active_path else {
                if let Some(mut old) = self.linux_rumble.take() {
                    old.stop();
                }
                return;
            };
            let targets = compute_ffb_targets(ffb_output, impact_impulse_ns, rumble_hold_gain);
            if !targets.active {
                if let Some(r) = self.linux_rumble.as_mut() {
                    if r.device_path() != devpath {
                        r.stop();
                        self.linux_rumble = None;
                    } else {
                        r.stop();
                    }
                }
                return;
            }
            let needs_open = self
                .linux_rumble
                .as_ref()
                .is_none_or(|r| r.device_path() != devpath);
            if needs_open {
                if let Some(mut old) = self.linux_rumble.take() {
                    old.stop();
                }
                self.linux_rumble = LinuxEvdevRumble::probe_path(devpath);
            }
            if let Some(r) = self.linux_rumble.as_mut()
                && !r.set_rumble(targets.strong_gain, targets.weak_gain)
            {
                self.linux_rumble = None;
            }
        }
        #[cfg(not(target_os = "linux"))]
        {
            let Some(gilrs) = self.gilrs.as_mut() else {
                return;
            };
            // Prefer the FF-capable device bound to Steering, then primary pad, then any non-shifter FF HID.
            let steer_ff_id = if self.sim_rig.steer.device.is_some() {
                let live = snapshot_connected_gilrs_devices(
                    gilrs,
                    &self.raw_axes,
                    &self.deferred_raw_axes,
                    &self.raw_buttons,
                );
                let devs: Vec<LiveHidDevice> = live.iter().map(|(_, d)| d.clone()).collect();
                resolve_device_index(&devs, &self.sim_rig.steer.device).and_then(|idx| {
                    let (gid, dev) = &live[idx];
                    dev.ff_supported.then_some(*gid)
                })
            } else {
                None
            };
            let preferred_ff_id = steer_ff_id.or_else(|| {
                self.primary_pad_id.filter(|&id| {
                    let gp = gilrs.gamepad(id);
                    gp.is_connected()
                        && gp.is_ff_supported()
                        && !is_dedicated_shifter_name(gp.name())
                })
            });
            let active_ff_id = preferred_ff_id.or_else(|| {
                gilrs
                    .gamepads()
                    .find(|(_, gp)| {
                        gp.is_connected()
                            && gp.is_ff_supported()
                            && !is_dedicated_shifter_name(gp.name())
                    })
                    .map(|(id, _)| id)
            });

            apply_ffb_step(
                &mut self.ff_state,
                active_ff_id,
                ffb_output,
                impact_impulse_ns,
                rumble_hold_gain,
                |id| create_gilrs_ffb_pair(gilrs, id),
            );
        }
    }

    /// Tracks OS window focus so unfocused windows ignore global HID gamepad/wheel input.
    pub fn set_window_focused(&mut self, focused: bool) {
        self.window_focused = focused;
        if !focused {
            self.kb_steer_state = 0.0;
            self.pad_steer_state = 0.0;
            self.drain_events();
        }
    }

    #[must_use]
    pub const fn window_focused(&self) -> bool {
        self.window_focused
    }

    /// Drains queued HID/`gilrs` events while preserving hotplug connect/disconnect tracking and
    /// discarding buffered `ButtonPressed` actions (called while unfocused, loading, or in the
    /// Controls calibration monitor so stale presses never fire on resume).
    pub fn drain_events(&mut self) {
        let _ = self.drain_events_inner();
        self.pending_gamepad_activity = false;
        self.joy_eval.reset();
    }

    #[cfg(target_os = "linux")]
    fn drain_events_inner(&mut self) -> Vec<(usize, Option<MappedButton>, u32)> {
        let delta = self.linux_evdev.poll(false);
        for name in &delta.removed_names {
            if is_dedicated_shifter_name(name) {
                self.hshifter.reset();
            } else {
                self.maybe_disconnect_constant_force(name);
            }
        }
        if !delta.removed_paths.is_empty()
            && self
                .linux_rumble
                .as_ref()
                .is_some_and(|r| delta.removed_paths.iter().any(|p| p == r.device_path()))
            && let Some(mut old) = self.linux_rumble.take()
        {
            old.stop();
        }
        for name in &delta.added_names {
            if !is_dedicated_shifter_name(name) {
                self.try_reprobe_constant_force(Some(name));
            }
        }
        if !delta.removed_names.is_empty() || !delta.added_names.is_empty() {
            let live = self.linux_evdev.live_devices();
            self.active_pad_name = select_primary_device(
                live.iter()
                    .enumerate()
                    .map(|(idx, d)| (idx, d.key.name.as_str())),
            )
            .map(|(_, name)| name.to_string());
            if self.active_pad_name.is_none() {
                self.pad_steer_state = 0.0;
            }
        }
        if delta.activity {
            self.pending_gamepad_activity = true;
        }
        delta.pressed_buttons
    }

    #[cfg(not(target_os = "linux"))]
    fn drain_events_inner(&mut self) -> Vec<(GamepadId, Button, u32)> {
        for (k, v) in self.deferred_raw_axes.drain() {
            self.raw_axes.insert(k, v);
        }
        let mut connected_name: Option<String> = None;
        let mut disconnected_names: Vec<String> = Vec::new();
        let mut newly_seen_axes: HashSet<(GamepadId, u32)> = HashSet::new();
        let mut pressed_ev: Vec<(GamepadId, Button, u32)> = Vec::new();
        if let Some(gilrs) = self.gilrs.as_mut() {
            while let Some(ev) = next_gilrs_event_filtered(gilrs) {
                match ev.event {
                    EventType::Connected => {
                        let gp = gilrs.gamepad(ev.id);
                        let name = gp.name().to_string();
                        eprintln!("Controller connected: {name}");
                        if !is_dedicated_shifter_name(&name) {
                            connected_name = Some(name.clone());
                            if self.primary_pad_id.is_none() {
                                self.primary_pad_id = Some(ev.id);
                                self.active_pad_name = Some(name);
                            }
                        }
                    }
                    EventType::Disconnected => {
                        self.raw_axes.retain(|&(gid, _), _| gid != ev.id);
                        self.deferred_raw_axes.retain(|&(gid, _), _| gid != ev.id);
                        self.raw_buttons.retain(|&(gid, _), _| gid != ev.id);
                        let disconnected_name = gilrs.gamepad(ev.id).name().to_string();
                        if is_dedicated_shifter_name(&disconnected_name) {
                            self.hshifter.reset();
                        } else {
                            disconnected_names.push(disconnected_name);
                        }
                        if self.primary_pad_id == Some(ev.id) {
                            self.pad_steer_state = 0.0;
                            self.primary_pad_id = None;
                        }
                        if self.ff_state.as_ref().is_some_and(|st| st.device_id == ev.id)
                            && let Some(mut old) = self.ff_state.take()
                        {
                            old.stop_motors();
                        }
                        let next_primary = select_primary_device(
                            gilrs
                                .gamepads()
                                .filter(|(_, gp)| gp.is_connected())
                                .map(|(id, gp)| (id, gp.name().to_string())),
                        );
                        self.primary_pad_id = next_primary.as_ref().map(|(id, _)| *id);
                        self.active_pad_name = next_primary.map(|(_, name)| name);
                        if self.primary_pad_id.is_none() {
                            self.pad_steer_state = 0.0;
                        }
                    }
                    EventType::AxisChanged(_, val, code) => {
                        if val.is_finite()
                            && record_axis_activity_sample(
                                &mut self.raw_axes,
                                &mut self.deferred_raw_axes,
                                &mut newly_seen_axes,
                                (ev.id, code.into_u32()),
                                val,
                            )
                        {
                            self.pending_gamepad_activity = true;
                        }
                    }
                    EventType::ButtonPressed(btn, code) => {
                        let raw_code = code.into_u32();
                        self.raw_buttons.insert((ev.id, raw_code), (true, 1.0));
                        self.pending_gamepad_activity = true;
                        pressed_ev.push((ev.id, btn, raw_code));
                    }
                    EventType::ButtonReleased(_, code) => {
                        self.raw_buttons
                            .insert((ev.id, code.into_u32()), (false, 0.0));
                    }
                    EventType::ButtonChanged(_, val, code) => {
                        let v = if val.is_finite() { val } else { 0.0 };
                        let prev = self
                            .raw_buttons
                            .insert((ev.id, code.into_u32()), (v > 0.5, v))
                            .is_some_and(|(p, _)| p);
                        if !prev && v > 0.5 {
                            self.pending_gamepad_activity = true;
                        }
                    }
                    _ => {}
                }
            }
        }
        for name in &disconnected_names {
            self.maybe_disconnect_constant_force(name);
        }
        if let Some(name) = connected_name {
            self.try_reprobe_constant_force(Some(&name));
        }
        pressed_ev
    }

    /// Evaluates configured `JoyToKey` bindings (`RBRControls.dll!0x100169d2..0x10016b17`,
    /// `A6-O2-3`, `A6-R2-3`) during non-driving states without resetting `joy_eval` edge/repeat
    /// timers across frames.
    pub fn poll_joy_to_key(&mut self, mode: JoyPollMode, dt: f32) -> PadActions {
        if !self.window_focused {
            self.drain_events();
            return PadActions::default();
        }
        let pressed_ev = self.drain_events_inner();
        if self.sim_rig.joy_to_key.is_empty() {
            return PadActions::default();
        }
        let dt_clamped = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };
        #[cfg(target_os = "linux")]
        let live_devices: Vec<LiveHidDevice> = self.linux_evdev.live_devices();
        #[cfg(target_os = "linux")]
        let joy_latched_presses = &pressed_ev;

        #[cfg(not(target_os = "linux"))]
        let live_pairs: Vec<(GamepadId, LiveHidDevice)> = if let Some(gilrs) = self.gilrs.as_ref() {
            snapshot_connected_gilrs_devices(
                gilrs,
                &self.raw_axes,
                &self.deferred_raw_axes,
                &self.raw_buttons,
            )
        } else {
            Vec::new()
        };
        #[cfg(not(target_os = "linux"))]
        let live_devices: Vec<LiveHidDevice> =
            live_pairs.iter().map(|(_, d)| d.clone()).collect();
        #[cfg(not(target_os = "linux"))]
        let joy_latched_presses_owned: Vec<(usize, Option<MappedButton>, u32)> = pressed_ev
            .iter()
            .filter_map(|&(ev_id, btn, raw_code)| {
                live_pairs
                    .iter()
                    .position(|(id, _)| *id == ev_id)
                    .map(|dev_idx| (dev_idx, map_gilrs_button(btn), raw_code))
            })
            .collect();
        #[cfg(not(target_os = "linux"))]
        let joy_latched_presses = &joy_latched_presses_owned;

        let mut actions = PadActions::default();
        let _ = self.joy_eval.update_with_latched_presses_mode(
            &self.sim_rig.joy_to_key,
            &live_devices,
            joy_latched_presses,
            mode,
            dt_clamped,
            &mut actions,
        );
        actions
    }

    /// Non-driving HID monitor poll used while `[5] CONTROLS` is open: updates cached raw axes &
    /// buttons without driving vehicle physics and returns live device/axis/gate readings for live
    /// `[====|====]` calibration bars and anti-false-trigger HID capture.
    ///
    /// Does NOT call `stop_ffb()` internally so an active `FF_TEST` sequence (`0x004c5de0`) can
    /// drive uninterrupted wheel/gamepad forces; callers stop FFB when `!ffb_test.is_active()`.
    pub fn poll_controls_monitor(&mut self) -> SimRigLiveSnapshot {
        if !self.window_focused {
            return SimRigLiveSnapshot::default();
        }
        self.drain_events();
        #[cfg(target_os = "linux")]
        let devices: Vec<LiveHidDevice> = self.linux_evdev.live_devices();
        #[cfg(not(target_os = "linux"))]
        let devices: Vec<LiveHidDevice> = if let Some(gilrs) = self.gilrs.as_ref() {
            snapshot_connected_gilrs_devices(
                gilrs,
                &self.raw_axes,
                &self.deferred_raw_axes,
                &self.raw_buttons,
            )
            .into_iter()
            .map(|(_, d)| d)
            .collect()
        } else {
            Vec::new()
        };

        let mut axes_raw_cal = [(None, 0.0f32); 5];
        for (i, kind) in SimRigAxisKind::ALL.iter().enumerate() {
            let binding = self.sim_rig.axis(*kind);
            if let Some((raw, is_01)) = read_bound_axis(&devices, binding) {
                let cal = monitor_axis_calibrated(
                    *kind,
                    binding,
                    raw,
                    is_01,
                    self.settings.invert_steering,
                );
                axes_raw_cal[i] = (Some(raw), cal);
            }
        }
        // AX5-9: When Steering is AUTO (unbound), fall back to primary device `LeftStickX` so
        // `FF_TEST` Stage 3 (`CENTER SPRING`) responds to wheel rotation even before manual binding.
        if axes_raw_cal[0].0.is_none() {
            let primary_raw_x = select_primary_device(
                devices
                    .iter()
                    .enumerate()
                    .map(|(idx, d)| (idx, d.key.name.as_str())),
            )
            .and_then(|(idx, _)| {
                devices[idx]
                    .axes
                    .get(&HidAxisId::Mapped(MappedAxis::LeftStickX))
                    .copied()
            });
            if let Some(raw_x) = primary_raw_x.filter(|v| v.is_finite()) {
                let steer_cal = if self.settings.invert_steering {
                    -raw_x
                } else {
                    raw_x
                }
                .clamp(-1.0, 1.0);
                axes_raw_cal[0] = (Some(raw_x), steer_cal);
            }
        }
        let active_hshifter_gate = if self.sim_rig.hshifter.has_any_gate_bound() {
            read_bound_hshifter_gate(
                &devices,
                &self.sim_rig.hshifter,
                self.effective_dogleg_enabled(),
                self.active_car_max_gear,
            )
        } else {
            None
        };
        SimRigLiveSnapshot {
            devices,
            axes_raw_cal,
            active_hshifter_gate,
        }
    }

    /// Prints all connected HID gamepads / racing wheels (used by `--list-inputs`).
    pub fn print_connected_devices(&self) {
        #[cfg(target_os = "linux")]
        {
            if !self.linux_evdev.is_enabled() {
                println!("No gamepad/wheel subsystem available.");
                return;
            }
            let count = self.linux_evdev.print_devices();
            if count == 0 {
                println!("No connected gamepads or steering wheels detected.");
            }
        }
        #[cfg(not(target_os = "linux"))]
        {
            let mut count = 0usize;
            if let Some(gilrs) = &self.gilrs {
                for (id, gp) in gilrs.gamepads() {
                    if gp.is_connected() {
                        count += 1;
                        println!("  [{id:?}] {} (power: {:?})", gp.name(), gp.power_info());
                    }
                }
            }
            if count == 0 {
                if self.gilrs.is_none() {
                    println!("No gamepad/wheel subsystem available.");
                } else {
                    println!("No connected gamepads or steering wheels detected.");
                }
            }
        }
    }

    /// Polls pending HID events and merges analog controller axes/triggers, hardware H-shifter
    /// gates, manual clutch, ignition starter, and speed-sensitive digital keyboard steering.
    pub fn poll(
        &mut self,
        keys_down: &HashSet<KeyCode>,
        driving_keys_active: bool,
        auto_shift: bool,
        manual_clutch: bool,
        speed_mps: f32,
        dt: f32,
    ) -> (CarInputs, PadActions, bool) {
        let mut actions = PadActions::default();
        self.pending_gamepad_activity = false;
        let mut pad_steer = 0.0f32;
        let mut pad_throttle = 0.0f32;
        let mut pad_brake = 0.0f32;
        let mut pad_handbrake = 0.0f32;
        let mut pad_clutch = 0.0f32;
        let mut pad_ignition = false;
        let mut pad_hshifter_gate: Option<usize> = None;
        let mut any_shifter_connected = false;
        let mut pad_used = false;

        let dt_clamped = dt.clamp(0.0, 0.05);
        self.seq_up_cooldown_s = (self.seq_up_cooldown_s - dt_clamped).max(0.0);
        self.seq_down_cooldown_s = (self.seq_down_cooldown_s - dt_clamped).max(0.0);

        let mut raw_shift_up = false;
        let mut raw_shift_down = false;
        let effective_hpattern = self.effective_hpattern_enabled();

        if !self.window_focused {
            self.drain_events();
            self.pad_steer_state = 0.0;
        } else {
            #[cfg(target_os = "linux")]
            let (live_devices, legacy_pressed_events) = {
                let delta = self.linux_evdev.poll(false);
                for name in &delta.removed_names {
                    if is_dedicated_shifter_name(name) {
                        self.hshifter.reset();
                    } else {
                        self.maybe_disconnect_constant_force(name);
                    }
                }
                if !delta.removed_paths.is_empty()
                    && self
                        .linux_rumble
                        .as_ref()
                        .is_some_and(|r| delta.removed_paths.iter().any(|p| p == r.device_path()))
                    && let Some(mut old) = self.linux_rumble.take()
                {
                    old.stop();
                }
                for name in &delta.added_names {
                    if !is_dedicated_shifter_name(name) {
                        self.try_reprobe_constant_force(Some(name));
                    }
                }
                (self.linux_evdev.live_devices(), delta.pressed_buttons)
            };
            #[cfg(not(target_os = "linux"))]
            let (live_pairs, live_devices, legacy_pressed_events) = {
                for (k, v) in self.deferred_raw_axes.drain() {
                    self.raw_axes.insert(k, v);
                }
                let mut pressed_ev: Vec<(gilrs::GamepadId, Button, u32)> = Vec::new();
                let mut connected_name: Option<String> = None;
                let mut disconnected_names: Vec<String> = Vec::new();
                let pairs = if let Some(gilrs) = self.gilrs.as_mut() {
                    while let Some(ev) = next_gilrs_event_filtered(gilrs) {
                        match ev.event {
                            EventType::Connected => {
                                let gp = gilrs.gamepad(ev.id);
                                let name = gp.name().to_string();
                                eprintln!("Controller connected: {name}");
                                if !is_dedicated_shifter_name(&name) {
                                    connected_name = Some(name.clone());
                                    if self.primary_pad_id.is_none() {
                                        self.primary_pad_id = Some(ev.id);
                                        self.active_pad_name = Some(name);
                                    }
                                }
                            }
                            EventType::Disconnected => {
                                self.raw_axes.retain(|&(gid, _), _| gid != ev.id);
                                self.deferred_raw_axes.retain(|&(gid, _), _| gid != ev.id);
                                self.raw_buttons.retain(|&(gid, _), _| gid != ev.id);
                                let disconnected_name = gilrs.gamepad(ev.id).name().to_string();
                                if is_dedicated_shifter_name(&disconnected_name) {
                                    self.hshifter.reset();
                                } else {
                                    disconnected_names.push(disconnected_name);
                                }
                                if self.primary_pad_id == Some(ev.id) {
                                    self.pad_steer_state = 0.0;
                                    self.primary_pad_id = None;
                                }
                                if self.ff_state.as_ref().is_some_and(|st| st.device_id == ev.id)
                                    && let Some(mut old) = self.ff_state.take()
                                {
                                    old.stop_motors();
                                }
                                let next_primary = select_primary_device(
                                    gilrs
                                        .gamepads()
                                        .filter(|(_, gp)| gp.is_connected())
                                        .map(|(id, gp)| (id, gp.name().to_string())),
                                );
                                self.primary_pad_id = next_primary.as_ref().map(|(id, _)| *id);
                                self.active_pad_name = next_primary.map(|(_, name)| name);
                                if self.primary_pad_id.is_none() {
                                    self.pad_steer_state = 0.0;
                                }
                            }
                            EventType::AxisChanged(_, val, code) => {
                                if val.is_finite() {
                                    self.raw_axes.insert((ev.id, code.into_u32()), val);
                                }
                            }
                            EventType::ButtonReleased(_, code) => {
                                self.raw_buttons
                                    .insert((ev.id, code.into_u32()), (false, 0.0));
                            }
                            EventType::ButtonChanged(_, val, code) => {
                                let v = if val.is_finite() { val } else { 0.0 };
                                self.raw_buttons
                                    .insert((ev.id, code.into_u32()), (v > 0.5, v));
                            }
                            EventType::ButtonPressed(btn, code) => {
                                let raw_code = code.into_u32();
                                self.raw_buttons.insert((ev.id, raw_code), (true, 1.0));
                                pressed_ev.push((ev.id, btn, raw_code));
                            }
                            _ => {}
                        }
                    }
                    snapshot_connected_gilrs_devices(
                        gilrs,
                        &self.raw_axes,
                        &self.deferred_raw_axes,
                        &self.raw_buttons,
                    )
                } else {
                    Vec::new()
                };
                for name in &disconnected_names {
                    self.maybe_disconnect_constant_force(name);
                }
                if let Some(name) = connected_name {
                    self.try_reprobe_constant_force(Some(&name));
                }
                let devs: Vec<LiveHidDevice> = pairs.iter().map(|(_, d)| d.clone()).collect();
                (pairs, devs, pressed_ev)
            };

            // Legacy hardcoded gamepad button actions — suppressed per button/device whenever
            // claimed by an active `sim_rig.joy_to_key` binding or `sim_rig.hshifter` gate.
            #[cfg(target_os = "linux")]
            for &(dev_idx, mapped_btn, raw_code) in &legacy_pressed_events {
                let Some(dev) = live_devices.get(dev_idx) else {
                    continue;
                };
                if !routes_pad_actions(&dev.key.name) {
                    continue;
                }
                if is_legacy_button_overridden_by_sim_rig(
                    &self.sim_rig,
                    &live_devices,
                    dev_idx,
                    mapped_btn,
                    Some(raw_code),
                ) {
                    continue;
                }
                match mapped_btn {
                    Some(MappedButton::RightTrigger) => raw_shift_up = true,
                    Some(MappedButton::LeftTrigger) => raw_shift_down = true,
                    Some(MappedButton::North) => actions.cycle_cam = true,
                    Some(MappedButton::Select) => actions.call_for_help = true,
                    Some(MappedButton::Start) => actions.restart = true,
                    Some(MappedButton::West) => actions.toggle_auto_shift = true,
                    _ => {}
                }
            }
            #[cfg(not(target_os = "linux"))]
            for &(ev_id, btn, raw_code) in &legacy_pressed_events {
                let Some(dev_idx) = live_pairs.iter().position(|(id, _)| *id == ev_id) else {
                    continue;
                };
                if !routes_pad_actions(&live_devices[dev_idx].key.name) {
                    continue;
                }
                if is_legacy_button_overridden_by_sim_rig(
                    &self.sim_rig,
                    &live_devices,
                    dev_idx,
                    map_gilrs_button(btn),
                    Some(raw_code),
                ) {
                    continue;
                }
                match btn {
                    Button::RightTrigger => raw_shift_up = true,
                    Button::LeftTrigger => raw_shift_down = true,
                    Button::North => actions.cycle_cam = true,
                    Button::Select => actions.call_for_help = true,
                    Button::Start => actions.restart = true,
                    Button::West => actions.toggle_auto_shift = true,
                    _ => {}
                }
            }

            // 1. Multi-USB Joy-to-Key dispatch (driving context), forwarding intra-frame rising
            //    presses (`A6-O1-3`) so rapid press+release taps within one frame never drop.
            if !self.sim_rig.joy_to_key.is_empty() {
                #[cfg(target_os = "linux")]
                let joy_latched_presses = &legacy_pressed_events;
                #[cfg(not(target_os = "linux"))]
                let joy_latched_presses_owned: Vec<(usize, Option<MappedButton>, u32)> =
                    legacy_pressed_events
                        .iter()
                        .filter_map(|&(ev_id, btn, raw_code)| {
                            live_pairs
                                .iter()
                                .position(|(id, _)| *id == ev_id)
                                .map(|dev_idx| (dev_idx, map_gilrs_button(btn), raw_code))
                        })
                        .collect();
                #[cfg(not(target_os = "linux"))]
                let joy_latched_presses = &joy_latched_presses_owned;

                let mut joy_actions = PadActions::default();
                let joy_active = self.joy_eval.update_with_latched_presses(
                    &self.sim_rig.joy_to_key,
                    &live_devices,
                    joy_latched_presses,
                    false,
                    dt_clamped,
                    &mut joy_actions,
                );
                if joy_active {
                    pad_used = true;
                }
                raw_shift_up |= joy_actions.shift_up;
                raw_shift_down |= joy_actions.shift_down;
                actions.neutral |= joy_actions.neutral;
                actions.cycle_cam |= joy_actions.cycle_cam;
                actions.look_back_held |= joy_actions.look_back_held;
                actions.wipers |= joy_actions.wipers;
                actions.headlights |= joy_actions.headlights;
                actions.call_for_help |= joy_actions.call_for_help;
                actions.restart |= joy_actions.restart;
                actions.pause |= joy_actions.pause;
                actions.pacenote_earlier |= joy_actions.pacenote_earlier;
                actions.pacenote_later |= joy_actions.pacenote_later;
                if joy_actions.ignition_held {
                    pad_ignition = true;
                    actions.ignition_held = true;
                }
            }

            // 2. Explicit multi-USB bound analog axes (each axis may live on its own USB device).
            let mut steer_handled = false;
            if self.sim_rig.steer.is_bound() {
                steer_handled = true;
                if let Some((raw, _)) = read_bound_axis(&live_devices, &self.sim_rig.steer) {
                    let (cal_x, steer_raw) =
                        bound_steer_raw(&self.sim_rig.steer, raw, self.settings.invert_steering);
                    // Route explicit wheel axis through `PC_InputFilter.ini` `[STEER::AXIS]`
                    // (exact 1:1 linear passthrough when `Active=false`).
                    self.pad_steer_state = self.filter.steer_axis.step(
                        steer_raw,
                        self.pad_steer_state,
                        speed_mps,
                        dt_clamped,
                    );
                    if self.pad_steer_state.abs() > 0.001 || cal_x.abs() > 0.001 {
                        pad_steer = self.pad_steer_state;
                        pad_used = true;
                    }
                }
            }
            let mut throttle_handled = false;
            if self.sim_rig.throttle.is_bound() {
                throttle_handled = true;
                if let Some((raw, is_01)) = read_bound_axis(&live_devices, &self.sim_rig.throttle) {
                    let v = self.sim_rig.throttle.cal.calibrate_unipolar(raw, is_01);
                    if v > 0.0 {
                        pad_throttle = v;
                        pad_used = true;
                    }
                }
            }
            let mut brake_handled = false;
            if self.sim_rig.brake.is_bound() {
                brake_handled = true;
                if let Some((raw, is_01)) = read_bound_axis(&live_devices, &self.sim_rig.brake) {
                    let v = self.sim_rig.brake.cal.calibrate_unipolar(raw, is_01);
                    if v > 0.0 {
                        pad_brake = v;
                        pad_used = true;
                    }
                }
            }
            let mut clutch_handled = false;
            if self.sim_rig.clutch.is_bound() {
                clutch_handled = true;
                if let Some((raw, is_01)) = read_bound_axis(&live_devices, &self.sim_rig.clutch) {
                    let v = self.sim_rig.clutch.cal.calibrate_unipolar(raw, is_01);
                    if v > 0.0 {
                        pad_clutch = v;
                        pad_used = true;
                    }
                }
            }
            let mut handbrake_handled = false;
            if self.sim_rig.handbrake.is_bound() {
                handbrake_handled = true;
                if let Some((raw, is_01)) = read_bound_axis(&live_devices, &self.sim_rig.handbrake)
                {
                    let v = self.sim_rig.handbrake.cal.calibrate_unipolar(raw, is_01);
                    if v > 0.0 {
                        pad_handbrake = v;
                        pad_used = true;
                    }
                }
            }

            // 3. Legacy auto-detected primary gamepad fallback for any unbound axes.
            #[cfg(target_os = "linux")]
            {
                let primary_idx = select_primary_device(
                    live_devices
                        .iter()
                        .enumerate()
                        .map(|(idx, d)| (idx, d.key.name.as_str())),
                )
                .map(|(idx, _)| idx);
                if let Some(dev_idx) = primary_idx {
                    let dev = &live_devices[dev_idx];
                    if self.active_pad_name.as_deref() != Some(dev.key.name.as_str()) {
                        self.active_pad_name = Some(dev.key.name.clone());
                    }
                    if !steer_handled {
                        let raw_x = dev
                            .axes
                            .get(&HidAxisId::Mapped(MappedAxis::LeftStickX))
                            .copied()
                            .unwrap_or(0.0);
                        let (dz_x, steer_raw) =
                            unbound_stick_steer_raw(raw_x, self.settings.invert_steering);
                        self.pad_steer_state = self.filter.steer_stick.step(
                            steer_raw,
                            self.pad_steer_state,
                            speed_mps,
                            dt_clamped,
                        );
                        if self.pad_steer_state.abs() > 0.001 || dz_x.abs() > 0.001 {
                            pad_steer = self.pad_steer_state;
                            pad_used = true;
                        }
                    }

                    let primary_btn_free = |btn: MappedButton| -> bool {
                        !is_legacy_button_overridden_by_sim_rig(
                            &self.sim_rig,
                            &live_devices,
                            dev_idx,
                            Some(btn),
                            None,
                        )
                    };
                    let btn_pressed = |btn: MappedButton| -> bool {
                        dev.buttons
                            .get(&HidButtonId::Mapped(btn))
                            .is_some_and(|&(p, _)| p)
                    };
                    let rt_btn = dev
                        .axes
                        .get(&HidAxisId::Mapped(MappedAxis::ButtonAnalog(
                            MappedButton::RightTrigger2,
                        )))
                        .copied()
                        .or_else(|| {
                            dev.buttons
                                .get(&HidButtonId::Mapped(MappedButton::RightTrigger2))
                                .map(|&(_, v)| v)
                        });
                    let lt_btn = dev
                        .axes
                        .get(&HidAxisId::Mapped(MappedAxis::ButtonAnalog(
                            MappedButton::LeftTrigger2,
                        )))
                        .copied()
                        .or_else(|| {
                            dev.buttons
                                .get(&HidButtonId::Mapped(MappedButton::LeftTrigger2))
                                .map(|&(_, v)| v)
                        });
                    let rt_axis = dev
                        .axes
                        .get(&HidAxisId::Mapped(MappedAxis::RightZ))
                        .copied();
                    let lt_axis = dev
                        .axes
                        .get(&HidAxisId::Mapped(MappedAxis::LeftZ))
                        .copied();
                    let raw_aux = RawPadPedalsAndAux {
                        has_separate_pedals: rt_btn.is_some()
                            || lt_btn.is_some()
                            || rt_axis.is_some()
                            || lt_axis.is_some(),
                        rt_btn,
                        rt_axis,
                        lt_btn,
                        lt_axis,
                        combined_axis: dev
                            .axes
                            .get(&HidAxisId::Mapped(MappedAxis::LeftStickY))
                            .copied(),
                        handbrake_btn: (btn_pressed(MappedButton::East)
                            && primary_btn_free(MappedButton::East))
                            || (btn_pressed(MappedButton::South)
                                && primary_btn_free(MappedButton::South)),
                        handbrake_axis: dev
                            .axes
                            .get(&HidAxisId::Mapped(MappedAxis::RightStickX))
                            .copied(),
                        clutch_axis: dev
                            .axes
                            .get(&HidAxisId::Mapped(MappedAxis::RightStickY))
                            .copied(),
                    };
                    let (rt, lt, hb, cl) = resolve_pad_pedals_and_aux(&raw_aux, &self.settings);
                    if !throttle_handled && rt > 0.0 {
                        pad_throttle = rt;
                        pad_used = true;
                    }
                    if !brake_handled && lt > 0.0 {
                        pad_brake = lt;
                        pad_used = true;
                    }
                    if !handbrake_handled && hb > 0.0 {
                        pad_handbrake = hb;
                        pad_used = true;
                    }
                    if btn_pressed(MappedButton::RightThumb)
                        && primary_btn_free(MappedButton::RightThumb)
                    {
                        pad_ignition = true;
                        pad_used = true;
                    }
                    if !clutch_handled && cl > 0.0 {
                        pad_clutch = cl;
                        pad_used = true;
                    }
                } else {
                    self.active_pad_name = None;
                    if !steer_handled {
                        self.pad_steer_state = 0.0;
                    }
                }
            }
            #[cfg(not(target_os = "linux"))]
            if let Some(gilrs) = self.gilrs.as_ref() {
                let primary_id = select_primary_device(
                    gilrs
                        .gamepads()
                        .filter(|(_, g)| g.is_connected())
                        .map(|(id, g)| (id, g.name().to_string())),
                )
                .map(|(id, _)| id);
                if let Some(id) = primary_id {
                    let gp = gilrs.gamepad(id);
                    self.primary_pad_id = Some(id);
                    if self.active_pad_name.as_deref() != Some(gp.name()) {
                        self.active_pad_name = Some(gp.name().to_string());
                    }
                    if !steer_handled {
                        let raw_x = gp.value(Axis::LeftStickX);
                        let (dz_x, steer_raw) =
                            unbound_stick_steer_raw(raw_x, self.settings.invert_steering);
                        self.pad_steer_state = self.filter.steer_stick.step(
                            steer_raw,
                            self.pad_steer_state,
                            speed_mps,
                            dt_clamped,
                        );
                        if self.pad_steer_state.abs() > 0.001 || dz_x.abs() > 0.001 {
                            pad_steer = self.pad_steer_state;
                            pad_used = true;
                        }
                    }

                    let primary_dev_idx = live_pairs.iter().position(|(gid, _)| *gid == id);
                    let primary_btn_free = |btn: Button| -> bool {
                        let Some(dev_idx) = primary_dev_idx else {
                            return true;
                        };
                        !is_legacy_button_overridden_by_sim_rig(
                            &self.sim_rig,
                            &live_devices,
                            dev_idx,
                            map_gilrs_button(btn),
                            gp.button_code(btn).map(|c| c.into_u32()),
                        )
                    };
                    let has_separate_pedals = gp.button_code(Button::RightTrigger2).is_some()
                        || gp.button_code(Button::LeftTrigger2).is_some()
                        || gp.axis_code(Axis::RightZ).is_some()
                        || gp.axis_code(Axis::LeftZ).is_some();
                    let raw_aux = RawPadPedalsAndAux {
                        has_separate_pedals,
                        rt_btn: gp.button_data(Button::RightTrigger2).map(|d| d.value()),
                        rt_axis: gp.axis_data(Axis::RightZ).map(|d| d.value()),
                        lt_btn: gp.button_data(Button::LeftTrigger2).map(|d| d.value()),
                        lt_axis: gp.axis_data(Axis::LeftZ).map(|d| d.value()),
                        combined_axis: gp.axis_data(Axis::LeftStickY).map(|d| d.value()),
                        handbrake_btn: (gp.is_pressed(Button::East) && primary_btn_free(Button::East))
                            || (gp.is_pressed(Button::South) && primary_btn_free(Button::South)),
                        handbrake_axis: gp.axis_data(Axis::RightStickX).map(|d| d.value()),
                        clutch_axis: gp.axis_data(Axis::RightStickY).map(|d| d.value()),
                    };
                    let (rt, lt, hb, cl) = resolve_pad_pedals_and_aux(&raw_aux, &self.settings);
                    if !throttle_handled && rt > 0.0 {
                        pad_throttle = rt;
                        pad_used = true;
                    }
                    if !brake_handled && lt > 0.0 {
                        pad_brake = lt;
                        pad_used = true;
                    }
                    if !handbrake_handled && hb > 0.0 {
                        pad_handbrake = hb;
                        pad_used = true;
                    }
                    if gp.is_pressed(Button::RightThumb) && primary_btn_free(Button::RightThumb) {
                        pad_ignition = true;
                        pad_used = true;
                    }
                    if !clutch_handled && cl > 0.0 {
                        pad_clutch = cl;
                        pad_used = true;
                    }
                } else {
                    self.primary_pad_id = None;
                    self.active_pad_name = None;
                    if !steer_handled {
                        self.pad_steer_state = 0.0;
                    }
                }
            } else if !steer_handled {
                self.pad_steer_state = 0.0;
            }

            // 4. H-Shifter gates: explicit configured bindings (supports BOTH integrated G29/G27
            //    and standalone USB shifters), falling back to legacy dedicated-shifter heuristic.
            if self.sim_rig.hshifter.enabled && self.sim_rig.hshifter.has_any_gate_bound() {
                if self.effective_hpattern_enabled() {
                    any_shifter_connected = true;
                    if !auto_shift {
                        pad_hshifter_gate = read_bound_hshifter_gate(
                            &live_devices,
                            &self.sim_rig.hshifter,
                            self.effective_dogleg_enabled(),
                            self.active_car_max_gear,
                        );
                        if pad_hshifter_gate.is_some() {
                            pad_used = true;
                        }
                    }
                }
            } else if should_poll_legacy_dedicated_shifter(
                &self.sim_rig.hshifter,
                effective_hpattern,
            ) {
                let gate_buttons = [
                    (MappedButton::C, 0usize),            // Reverse
                    (MappedButton::South, 2usize),        // 1st
                    (MappedButton::East, 3usize),         // 2nd
                    (MappedButton::North, 4usize),        // 3rd
                    (MappedButton::West, 5usize),         // 4th
                    (MappedButton::LeftTrigger, 6usize),  // 5th
                    (MappedButton::RightTrigger, 7usize), // 6th
                ];
                for dev in &live_devices {
                    if !is_dedicated_shifter_name(&dev.key.name) {
                        continue;
                    }
                    any_shifter_connected = true;
                    if !auto_shift {
                        for (btn, gate) in gate_buttons {
                            if dev
                                .buttons
                                .get(&HidButtonId::Mapped(btn))
                                .is_some_and(|&(p, _)| p)
                            {
                                pad_hshifter_gate = Some(gate);
                                pad_used = true;
                                break;
                            }
                        }
                    }
                }
            }
        }

        // Apply sequential paddle anti-bounce debounce (`DeadzoneByTimeMSecGearShift`,
        // `RBRControls.dll!0x100301aa..0x1003024e` with opposite-direction cooldown cross-clear).
        let debounce_s = f32::from(self.sim_rig.hshifter.seq_debounce_ms) * 0.001;
        let (debounced_up, debounced_down) = step_sequential_shift_debounce(
            raw_shift_up,
            raw_shift_down,
            debounce_s,
            &mut self.seq_up_cooldown_s,
            &mut self.seq_down_cooldown_s,
        );
        if debounced_up {
            actions.shift_up = true;
        }
        if debounced_down {
            actions.shift_down = true;
        }

        if auto_shift || !any_shifter_connected {
            self.hshifter.reset();
        }
        let release_to_neutral = if self.sim_rig.hshifter.enabled {
            self.sim_rig.hshifter.release_to_neutral
        } else {
            true
        };
        let direct_gear = if auto_shift || !any_shifter_connected {
            None
        } else {
            self.hshifter
                .update_with_mode(pad_hshifter_gate, release_to_neutral)
        };

        // Keyboard controls using live rebindable `ControlBindings` (`RBR!0x005929a0`, `0x0057b420`),
        // retaining arrow keys as secondary defaults only when bound to WASD and the arrow key
        // is not explicitly bound to another action.
        let held = |act: BindAction, fallback: KeyCode| -> bool {
            let name = self.bindings.get(act).trim();
            if name.is_empty() {
                return false;
            }
            let primary = parse_key_code(name).unwrap_or(fallback);
            keys_down.contains(&primary)
        };
        let arrow_free = |arrow_name: &str| !self.bindings.is_key_bound(arrow_name);
        let kb_throttle = if driving_keys_active
            && (held(BindAction::Throttle, KeyCode::KeyW)
                || (self.bindings.throttle == "KeyW"
                    && arrow_free("ArrowUp")
                    && keys_down.contains(&KeyCode::ArrowUp)))
        {
            1.0
        } else {
            0.0
        };
        let kb_brake = if driving_keys_active
            && (held(BindAction::Brake, KeyCode::KeyS)
                || (self.bindings.brake == "KeyS"
                    && arrow_free("ArrowDown")
                    && keys_down.contains(&KeyCode::ArrowDown)))
        {
            1.0
        } else {
            0.0
        };
        let kb_left = driving_keys_active
            && (held(BindAction::SteerLeft, KeyCode::KeyA)
                || (self.bindings.steer_left == "KeyA"
                    && arrow_free("ArrowLeft")
                    && keys_down.contains(&KeyCode::ArrowLeft)));
        let kb_right = driving_keys_active
            && (held(BindAction::SteerRight, KeyCode::KeyD)
                || (self.bindings.steer_right == "KeyD"
                    && arrow_free("ArrowRight")
                    && keys_down.contains(&KeyCode::ArrowRight)));
        let kb_raw: f32 = match (kb_left, kb_right) {
            (true, false) => 1.0,
            (false, true) => -1.0,
            _ => 0.0,
        };
        // Authentic RBR `PC_InputFilter.ini` `[STEER::BUTTON_DIGITAL]` steering filter
        // (`RBR!0x0048af90` + `0x0048a4e0`: RiseRate, FallRate, MaxSpeedFade, MaxSpeedFadeSpeed).
        self.kb_steer_state = self.filter.steer_digital.step(
            kb_raw,
            self.kb_steer_state,
            speed_mps,
            dt_clamped,
        );
        let steer = merge_steering_inputs(kb_raw, &mut self.kb_steer_state, pad_steer);
        let kb_handbrake = if driving_keys_active && held(BindAction::Handbrake, KeyCode::Space) {
            1.0
        } else {
            0.0
        };
        let kb_clutch = if driving_keys_active && held(BindAction::Clutch, KeyCode::ShiftLeft) {
            1.0
        } else {
            0.0
        };
        let kb_ignition =
            driving_keys_active && held(BindAction::IgnitionStarter, KeyCode::KeyX);

        let raw_throttle = pad_throttle.max(kb_throttle);
        let raw_brake = pad_brake.max(kb_brake);
        let raw_handbrake = pad_handbrake.max(kb_handbrake);
        let raw_clutch = pad_clutch.max(kb_clutch);
        // Apply per-pedal retail/NGP `FE[116]` input filters (`CURVE1`, `CURVE2`, `I_RISERATE`,
        // `I_FALLRATE`; exact 1:1 passthrough under linear default `c1=1, c2=0, c3=0, rise=0, fall=0`).
        self.pedal_filter_states[0] = self
            .filter
            .throttle_axis
            .step(raw_throttle, self.pedal_filter_states[0], 0.0, dt_clamped)
            .clamp(0.0, 1.0);
        self.pedal_filter_states[1] = self
            .filter
            .footbrake_axis
            .step(raw_brake, self.pedal_filter_states[1], 0.0, dt_clamped)
            .clamp(0.0, 1.0);
        self.pedal_filter_states[2] = self
            .filter
            .handbrake_axis
            .step(raw_handbrake, self.pedal_filter_states[2], 0.0, dt_clamped)
            .clamp(0.0, 1.0);
        self.pedal_filter_states[3] = self
            .filter
            .clutch_axis
            .step(raw_clutch, self.pedal_filter_states[3], 0.0, dt_clamped)
            .clamp(0.0, 1.0);

        let inputs = CarInputs {
            throttle: self.pedal_filter_states[0],
            brake: self.pedal_filter_states[1],
            steer,
            handbrake: self.pedal_filter_states[2],
            clutch: self.pedal_filter_states[3],
            auto_shift,
            manual_clutch,
            direct_gear,
            ignition_starter: pad_ignition || kb_ignition,
        };

        let raw_h_1based = direct_gear.map_or(0u8, |g| (g + 1).min(255) as u8);
        self.async_poller.publish_packet(NgpControlPacket::pack(
            inputs.steer,
            inputs.throttle,
            inputs.brake,
            inputs.handbrake,
            inputs.clutch,
            actions.shift_up,
            actions.shift_down,
            raw_h_1based,
            self.live_gear_0based,
            0,
            u32::from(actions.look_back_held),
        ));

        (inputs, actions, pad_used)
    }

    /// Lightweight gamepad/wheel activity poll for frontend idle & `CAttractDaemon` abort
    /// (`RBR!0x005452b0..0x00545483`). Returns `true` when any connected controller presses a
    /// button or deflects an axis significantly (`|v| > 0.45`).
    pub fn poll_any_gamepad_activity(&mut self) -> bool {
        // `A6-O4-9`: ignore global HID activity while window lacks OS focus (matching `poll` &
        // `update_ffb_with_impact_state`), and clear any stale edge flag.
        if !self.window_focused {
            self.pending_gamepad_activity = false;
            return false;
        }
        let mut active = std::mem::take(&mut self.pending_gamepad_activity);
        #[cfg(target_os = "linux")]
        {
            let delta = self.linux_evdev.poll(false);
            for name in &delta.removed_names {
                if is_dedicated_shifter_name(name) {
                    self.hshifter.reset();
                } else {
                    self.maybe_disconnect_constant_force(name);
                }
            }
            if !delta.removed_paths.is_empty()
                && self
                    .linux_rumble
                    .as_ref()
                    .is_some_and(|r| delta.removed_paths.iter().any(|p| p == r.device_path()))
                && let Some(mut old) = self.linux_rumble.take()
            {
                old.stop();
            }
            for name in &delta.added_names {
                if !is_dedicated_shifter_name(name) {
                    self.try_reprobe_constant_force(Some(name));
                }
            }
            // `REG-A6-4`: mirror `drain_events_inner` hotplug sync (`active_pad_name`, `pad_steer_state`).
            if !delta.removed_names.is_empty() || !delta.added_names.is_empty() {
                let live = self.linux_evdev.live_devices();
                self.active_pad_name = select_primary_device(
                    live.iter()
                        .enumerate()
                        .map(|(idx, d)| (idx, d.key.name.as_str())),
                )
                .map(|(_, name)| name.to_string());
                if self.active_pad_name.is_none() {
                    self.pad_steer_state = 0.0;
                }
            }
            if delta.activity {
                active = true;
            }
        }
        #[cfg(not(target_os = "linux"))]
        {
            for (k, v) in self.deferred_raw_axes.drain() {
                self.raw_axes.insert(k, v);
            }
            let mut connected_name: Option<String> = None;
            let mut disconnected_names: Vec<String> = Vec::new();
            let mut newly_seen_axes: HashSet<(GamepadId, u32)> = HashSet::new();
            if let Some(gilrs) = self.gilrs.as_mut() {
                while let Some(ev) = next_gilrs_event_filtered(gilrs) {
                    match ev.event {
                        EventType::Connected => {
                            let gp = gilrs.gamepad(ev.id);
                            let name = gp.name().to_string();
                            if !is_dedicated_shifter_name(&name) {
                                connected_name = Some(name.clone());
                                if self.primary_pad_id.is_none() {
                                    self.primary_pad_id = Some(ev.id);
                                    self.active_pad_name = Some(name);
                                }
                            }
                        }
                        EventType::Disconnected => {
                            self.raw_axes.retain(|&(gid, _), _| gid != ev.id);
                            self.deferred_raw_axes.retain(|&(gid, _), _| gid != ev.id);
                            self.raw_buttons.retain(|&(gid, _), _| gid != ev.id);
                            let disconnected_name = gilrs.gamepad(ev.id).name().to_string();
                            if is_dedicated_shifter_name(&disconnected_name) {
                                self.hshifter.reset();
                            } else {
                                disconnected_names.push(disconnected_name);
                            }
                            if self.primary_pad_id == Some(ev.id) {
                                self.pad_steer_state = 0.0;
                                self.primary_pad_id = None;
                            }
                            if self.ff_state.as_ref().is_some_and(|st| st.device_id == ev.id)
                                && let Some(mut old) = self.ff_state.take()
                            {
                                old.stop_motors();
                            }
                            let next_primary = select_primary_device(
                                gilrs
                                    .gamepads()
                                    .filter(|(_, gp)| gp.is_connected())
                                    .map(|(id, gp)| (id, gp.name().to_string())),
                            );
                            self.primary_pad_id = next_primary.as_ref().map(|(id, _)| *id);
                            self.active_pad_name = next_primary.map(|(_, name)| name);
                            if self.primary_pad_id.is_none() {
                                self.pad_steer_state = 0.0;
                            }
                        }
                        EventType::ButtonPressed(_, code) => {
                            self.raw_buttons
                                .insert((ev.id, code.into_u32()), (true, 1.0));
                            active = true;
                        }
                        EventType::ButtonReleased(_, code) => {
                            self.raw_buttons
                                .insert((ev.id, code.into_u32()), (false, 0.0));
                        }
                        EventType::ButtonChanged(_, val, code) => {
                            let v = if val.is_finite() { val } else { 0.0 };
                            let prev = self
                                .raw_buttons
                                .insert((ev.id, code.into_u32()), (v > 0.5, v))
                                .is_some_and(|(p, _)| p);
                            if !prev && v > 0.5 {
                                active = true;
                            }
                        }
                        EventType::AxisChanged(_, val, code) => {
                            // `A6-O1-1` + `REG-A6-4`: Match `drain_events_inner`: silently seed
                            // first-seen axis resting baseline and defer same-frame burst samples.
                            active |= val.is_finite()
                                && record_axis_activity_sample(
                                    &mut self.raw_axes,
                                    &mut self.deferred_raw_axes,
                                    &mut newly_seen_axes,
                                    (ev.id, code.into_u32()),
                                    val,
                                );
                        }
                        _ => {}
                    }
                }
            }
            for name in &disconnected_names {
                self.maybe_disconnect_constant_force(name);
            }
            if let Some(name) = connected_name {
                self.try_reprobe_constant_force(Some(&name));
            }
        }
        active
    }
}

/// Shared non-Linux axis-activity baseline/burst tracker (`A6-O1-1`, `REG-A6-4`):
/// - First-seen axis (`Entry::Vacant`) seeds its resting baseline silently (`false`).
/// - Same-frame burst on a newly-seen axis (`newly_seen_axes.contains(&key)`) defers to
///   `deferred_raw_axes` without falsely firing user activity (`false`).
/// - Subsequent frames trigger activity (`true`) iff `|val - prev| > 0.25 && |val| > 0.45`.
#[cfg(any(not(target_os = "linux"), test))]
fn record_axis_activity_sample<K: Eq + std::hash::Hash + Copy>(
    raw_axes: &mut HashMap<K, f32>,
    deferred_raw_axes: &mut HashMap<K, f32>,
    newly_seen_axes: &mut HashSet<K>,
    key: K,
    val: f32,
) -> bool {
    match raw_axes.entry(key) {
        std::collections::hash_map::Entry::Vacant(e) => {
            e.insert(val);
            newly_seen_axes.insert(key);
            false
        }
        std::collections::hash_map::Entry::Occupied(mut e) => {
            if newly_seen_axes.contains(&key) {
                deferred_raw_axes.insert(key, val);
                false
            } else {
                let prev = *e.get();
                e.insert(val);
                (val - prev).abs() > 0.25 && val.abs() > 0.45
            }
        }
    }
}

/// Merges digital keyboard steering with analog gamepad steering without cancelling simultaneous
/// inputs to `0.0` or snapping KB unwind to `0.0` when pad pedals/buttons are pressed with centered
/// stick (`#7.11`).
#[must_use]
pub(crate) fn merge_steering_inputs(
    kb_raw: f32,
    kb_steer_state: &mut f32,
    pad_steer: f32,
) -> f32 {
    let pad_steer_active = pad_steer.abs() > 0.01;
    let kb_active = kb_raw.abs() > 0.01;
    if pad_steer_active && !kb_active {
        *kb_steer_state = 0.0;
    }
    let kb_steer = *kb_steer_state;
    if kb_active || (!pad_steer_active && kb_steer.abs() > 0.001) {
        kb_steer
    } else {
        pad_steer
    }
}

/// Loads `PC_InputFilter.ini` (fallback `PC_InputFilter.ini.bak`) from `game_root`.
#[must_use]
pub fn load_rbr_input_filter_baseline(game_root: &Path) -> InputFilterConfig {
    ["PC_InputFilter.ini", "PC_InputFilter.ini.bak"]
        .into_iter()
        .find_map(|rel| {
            let p = rbr_formats::vfs::resolve_path_ci(game_root, rel)
                .unwrap_or_else(|| game_root.join(rel));
            std::fs::read(&p)
                .ok()
                .map(|b| parse_input_filter_ini(&IniDoc::parse_bytes(&b)))
        })
        .unwrap_or_default()
}

fn load_rbr_input_configs(game_root: Option<&Path>) -> (InputFilterConfig, InputSettings) {
    let Some(root) = game_root else {
        return (InputFilterConfig::default(), InputSettings::default());
    };
    let filter = load_rbr_input_filter_baseline(root);
    let input_ini = rbr_formats::vfs::resolve_path_ci(root, "input.ini")
        .unwrap_or_else(|| root.join("input.ini"));
    let settings = std::fs::read(&input_ini)
        .ok()
        .map(|b| parse_input_ini(&IniDoc::parse_bytes(&b)))
        .unwrap_or_default();
    (filter, settings)
}

fn apply_deadzone(raw: f32, deadzone: f32) -> f32 {
    let mag = raw.abs();
    if mag <= deadzone {
        return 0.0;
    }
    let norm = ((mag - deadzone) / (1.0 - deadzone)).clamp(0.0, 1.0);
    norm.copysign(raw)
}

pub(crate) fn should_poll_legacy_dedicated_shifter(
    hs: &HShifterConfig,
    effective_hpattern: bool,
) -> bool {
    // Retail `RBRControls.dll!0x1002f149..0x1002f1e7`: never poll legacy standalone USB H-shifter
    // gates when H-shifter is disabled, when explicit gates are already bound, or when Sequential
    // mode / a sequential car disables H-pattern shifting.
    hs.enabled && !hs.has_any_gate_bound() && effective_hpattern
}

/// Retail sequential paddle anti-bounce evaluator (`RBRControls.dll!0x100301aa..0x1003024e`).
///
/// An accepted Shift-Up arms `up_cooldown_s = debounce_s` and cross-clears `down_cooldown_s = 0.0`
/// (`0x100301d0`), and an accepted Shift-Down arms `down_cooldown_s = debounce_s` and cross-clears
/// `up_cooldown_s = 0.0` (`0x1003023f`), so rapid mis-shift corrections (`Down -> Up -> Down`) are
/// never dropped.
pub(crate) fn step_sequential_shift_debounce(
    raw_up: bool,
    raw_down: bool,
    debounce_s: f32,
    up_cooldown_s: &mut f32,
    down_cooldown_s: &mut f32,
) -> (bool, bool) {
    let can_up = raw_up && *up_cooldown_s <= 0.0;
    let can_down = raw_down && *down_cooldown_s <= 0.0;
    if can_up && !can_down {
        *up_cooldown_s = debounce_s;
        *down_cooldown_s = 0.0;
    } else if can_down && !can_up {
        *down_cooldown_s = debounce_s;
        *up_cooldown_s = 0.0;
    } else if can_up && can_down {
        *up_cooldown_s = debounce_s;
        *down_cooldown_s = debounce_s;
    }
    (can_up, can_down)
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use super::*;

    #[test]
    fn hshifter_gate_tracker_holds_gate_and_returns_to_neutral_on_release() {
        let mut tr = HShifterGateTracker::default();
        assert_eq!(tr.update(None), None);
        assert_eq!(tr.update(Some(4)), Some(4)); // 3rd gear engaged
        assert_eq!(tr.update(None), Some(1)); // Released back to Neutral
        assert_eq!(tr.update(Some(0)), Some(0)); // Reverse engaged
        assert_eq!(tr.update(None), Some(1)); // Released back to Neutral
        tr.reset();
        assert_eq!(tr.update(None), None);
    }

    #[derive(Default)]
    struct MockMotorLog {
        gains: Vec<f32>,
        plays: usize,
        stops: usize,
    }

    #[derive(Clone)]
    struct MockHandle(Rc<RefCell<MockMotorLog>>);

    impl FfbHandle for MockHandle {
        fn set_gain(&self, gain: f32) {
            self.0.borrow_mut().gains.push(gain);
        }

        fn play(&self) {
            self.0.borrow_mut().plays += 1;
        }

        fn stop(&self) {
            self.0.borrow_mut().stops += 1;
        }
    }

    #[test]
    fn ffb_persistent_effects_avoid_reallocation_guard_nan_and_stop_cleanly() {
        type SharedMotorLog = Rc<RefCell<MockMotorLog>>;

        let mut state: Option<PersistentFfbEffects<u32, MockHandle>> = None;
        let create_count = Rc::new(RefCell::new(0usize));
        let logs: Rc<RefCell<Vec<(SharedMotorLog, SharedMotorLog)>>> =
            Rc::new(RefCell::new(Vec::new()));
        let cc_ref = Rc::clone(&create_count);
        let logs_ref = Rc::clone(&logs);
        let mut make_pair = move |_id: u32| {
            *cc_ref.borrow_mut() += 1;
            let s = Rc::new(RefCell::new(MockMotorLog::default()));
            let w = Rc::new(RefCell::new(MockMotorLog::default()));
            logs_ref.borrow_mut().push((Rc::clone(&s), Rc::clone(&w)));
            Some((MockHandle(s), MockHandle(w)))
        };

        // 100 consecutive active updates on device 1 must allocate exactly once and never re-play.
        for i in 0..100 {
            let ffb = 0.25 + 0.5 * ((i as f32) / 100.0);
            let impact = if i % 10 == 0 { 4_000.0 } else { 0.0 };
            apply_ffb_step(&mut state, Some(1), ffb, impact, 0.0, &mut make_pair);
        }
        assert_eq!(*create_count.borrow(), 1, "must reuse persistent Strong+Weak effects");
        assert_eq!(logs.borrow()[0].0.borrow().plays, 1);
        assert_eq!(logs.borrow()[0].1.borrow().plays, 1);
        assert_eq!(logs.borrow()[0].0.borrow().gains.len(), 100);
        assert!(
            logs.borrow()[0]
                .0
                .borrow()
                .gains
                .iter()
                .all(|g| g.is_finite() && *g >= 0.0 && *g <= 1.0)
        );

        // Non-finite inputs must stop motors safely without NaN gains or new allocations.
        apply_ffb_step(&mut state, Some(1), f32::NAN, f32::INFINITY, 0.0, &mut make_pair);
        assert_eq!(*create_count.borrow(), 1);
        assert_eq!(logs.borrow()[0].0.borrow().stops, 1);
        assert_eq!(*logs.borrow()[0].0.borrow().gains.last().unwrap(), 0.0);
        assert!(!state.as_ref().unwrap().playing);

        // Resuming activity on same device reuses the existing handles without recreating.
        apply_ffb_step(&mut state, Some(1), 0.7, 0.0, 0.0, &mut make_pair);
        assert_eq!(*create_count.borrow(), 1);
        assert_eq!(logs.borrow()[0].0.borrow().plays, 2);
        assert!(state.as_ref().unwrap().playing);

        // Switching FF device stops device 1 and allocates once for device 2.
        apply_ffb_step(&mut state, Some(2), 0.6, 0.0, 0.0, &mut make_pair);
        assert_eq!(*create_count.borrow(), 2);
        assert_eq!(logs.borrow()[0].0.borrow().stops, 2);
        assert_eq!(logs.borrow()[1].0.borrow().plays, 1);

        // Stop on pause/menu/focus loss silences motors while keeping device handles intact.
        state.as_mut().unwrap().stop_motors();
        assert_eq!(logs.borrow()[1].0.borrow().stops, 1);
        assert!(!state.as_ref().unwrap().playing);

        // Disconnect clears state cleanly.
        apply_ffb_step(&mut state, None, 0.9, 0.0, 0.0, &mut make_pair);
        assert!(state.is_none());
    }

    #[test]
    fn pedal_input_has_no_midpoint_dead_hole_and_inverts_monotonically() {
        let axes = [-1.0f32, -0.5, 0.0, 0.5, 1.0];
        let expected_normal = [0.0f32, 0.25, 0.5, 0.75, 1.0];
        let expected_inverted = [1.0f32, 0.75, 0.5, 0.25, 0.0];

        for (&ax, &exp) in axes.iter().zip(expected_normal.iter()) {
            let got = resolve_pedal_input(None, Some(ax), false);
            assert!(
                (got - exp).abs() < 1e-5,
                "normal axis={ax} expected {exp}, got {got}"
            );
        }
        for (&ax, &exp) in axes.iter().zip(expected_inverted.iter()) {
            let got = resolve_pedal_input(None, Some(ax), true);
            assert!(
                (got - exp).abs() < 1e-5,
                "inverted axis={ax} expected {exp}, got {got}"
            );
        }
        assert_eq!(resolve_pedal_input(None, None, false), 0.0);
        assert_eq!(resolve_pedal_input(None, None, true), 0.0);
        assert_eq!(resolve_pedal_input(None, Some(f32::NAN), true), 0.0);
        // Analog button source still works cleanly under both polarities.
        assert!((resolve_pedal_input(Some(0.6), None, false) - 0.6).abs() < 1e-5);
        assert!((resolve_pedal_input(Some(0.0), None, true) - 1.0).abs() < 1e-5);
        // Dual-source inverted regression: unpressed trigger button (0.0) must NOT pin an
        // inverted resting analog pedal axis (+1.0 -> 0.0) to 1.0.
        assert_eq!(resolve_pedal_input(Some(0.0), Some(1.0), true), 0.0);
        assert!((resolve_pedal_input(Some(0.0), Some(-1.0), true) - 1.0).abs() < 1e-5);
    }

    #[test]
    fn dedicated_shifter_routing_excludes_g29_and_suppresses_th8a_pad_actions() {
        let devices = [
            (0u32, "Thrustmaster TH8A Shifter"),
            (1u32, "Logitech G29 Driving Force Racing Wheel"),
        ];
        let (primary_id, _) = select_primary_device(devices).expect("wheel must be primary");
        assert_eq!(primary_id, 1, "TH8A at slot 0 must not steal primary wheel slot");

        assert!(is_dedicated_shifter_name("Thrustmaster TH8A Shifter"));
        assert!(is_dedicated_shifter_name("Thrustmaster TH8S"));
        assert!(is_dedicated_shifter_name("SHH Shifter Newt2"));
        assert!(!routes_pad_actions("Thrustmaster TH8A Shifter"));

        // Integrated wheels must NEVER be classified as dedicated H-shifters so wheel paddles
        // (`LeftTrigger`/`RightTrigger`) do not latch `HShifterGateTracker` into Neutral.
        for wheel in [
            "Logitech G27 Racing Wheel",
            "Logitech G29 Driving Force Racing Wheel",
            "Logitech G920 Driving Force Racing Wheel",
        ] {
            assert!(!is_dedicated_shifter_name(wheel), "{wheel} is a wheel, not a standalone shifter");
            assert!(routes_pad_actions(wheel), "{wheel} must route PadActions");
        }
    }

    #[test]
    fn parse_key_code_covers_extended_keys_and_reserved_rejection() {
        for code in [
            KeyCode::Backslash,
            KeyCode::IntlBackslash,
            KeyCode::Backspace,
            KeyCode::NumpadAdd,
            KeyCode::NumpadSubtract,
            KeyCode::NumpadMultiply,
            KeyCode::NumpadDivide,
            KeyCode::NumpadDecimal,
            KeyCode::NumpadEnter,
            KeyCode::CapsLock,
        ] {
            let name = key_code_name(code);
            assert_eq!(parse_key_code(&name), Some(code), "failed round-trip for {name}");
            assert!(!is_reserved_rebind_key(code), "{name} should be bindable");
        }
        for reserved in [
            KeyCode::Escape,
            KeyCode::Tab,
            KeyCode::Enter,
            KeyCode::SuperLeft,
            KeyCode::SuperRight,
            KeyCode::F7,
            KeyCode::F8,
            KeyCode::F10,
            KeyCode::F12,
        ] {
            assert!(
                is_reserved_rebind_key(reserved),
                "{reserved:?} must be rejected as reserved"
            );
        }
    }

    #[test]
    fn rebound_arrow_key_suppresses_alias_and_unbound_action_does_not_fallback() {
        let mut mgr = InputManager::new(false);
        let mut bindings = ControlBindings::default();
        // Bind Clutch to ArrowUp -> must suppress secondary ArrowUp throttle alias!
        bindings.set(BindAction::Clutch, "ArrowUp");
        // Bind Brake to KeyW -> clears Throttle to "" (unbound), which must NOT fall back to KeyW!
        bindings.set(BindAction::Brake, "KeyW");
        mgr.set_bindings(bindings);

        let mut down = HashSet::new();
        down.insert(KeyCode::ArrowUp);
        let (inp1, _, _) = mgr.poll(&down, true, true, true, 0.0, 1.0 / 60.0);
        assert_eq!(inp1.clutch, 1.0);
        assert_eq!(
            inp1.throttle, 0.0,
            "ArrowUp explicitly bound to Clutch must not fire secondary Throttle alias"
        );

        down.clear();
        down.insert(KeyCode::KeyW);
        let (inp2, _, _) = mgr.poll(&down, true, true, false, 0.0, 1.0 / 60.0);
        assert_eq!(inp2.brake, 1.0);
        assert_eq!(
            inp2.throttle, 0.0,
            "Throttle cleared by conflict must not silently fall back to KeyW"
        );
    }

    #[test]
    fn steering_merge_preserves_simultaneous_kb_and_pad_and_smooth_kb_unwind() {
        // 1. Simultaneous kb_raw = 1.0 + pad_steer = -0.5 must NOT cancel to 0.0.
        let mut kb_state = 0.72f32;
        let out_simul = merge_steering_inputs(1.0, &mut kb_state, -0.5);
        assert!(
            (out_simul - 0.72).abs() < 1e-5,
            "simultaneous KB + pad steering must produce deterministic non-zero output, got {out_simul}"
        );
        assert!((kb_state - 0.72).abs() < 1e-5);

        // 2. KB unwind (`kb_raw = 0.0`, `kb_state = 0.6`) with centered pad (`pad_steer = 0.0`)
        //    must continue decaying smoothly even if pad throttle/buttons are active.
        let mut kb_decay = 0.60f32;
        let out_decay = merge_steering_inputs(0.0, &mut kb_decay, 0.0);
        assert!(
            (out_decay - 0.60).abs() < 1e-5,
            "KB unwind must not snap to 0.0 when pad_steer == 0.0, got {out_decay}"
        );

        // 3. Active pad steering with released KB zeroes kb_steer_state and outputs pad_steer.
        let mut kb_old = 0.60f32;
        let out_pad = merge_steering_inputs(0.0, &mut kb_old, -0.45);
        assert!((out_pad - (-0.45)).abs() < 1e-5);
        assert_eq!(kb_old, 0.0);
    }

    #[test]
    fn unfocused_input_manager_drains_and_suppresses_pad_steering_state() {
        let mut mgr = InputManager::new(false);
        mgr.pad_steer_state = 0.75;
        assert!(mgr.window_focused());
        mgr.set_window_focused(false);
        assert!(!mgr.window_focused());
        assert_eq!(mgr.pad_steer_state, 0.0);
        let (inp, actions, pad_used) =
            mgr.poll(&HashSet::new(), true, true, false, 10.0, 1.0 / 60.0);
        assert!(!pad_used);
        assert_eq!(inp.steer, 0.0);
        assert!(!actions.restart && !actions.call_for_help && !actions.cycle_cam);
        mgr.set_window_focused(true);
        assert!(mgr.window_focused());
    }

    #[test]
    fn input_ini_combined_handbrake_and_clutch_invert_flags_work_and_keep_rest_neutral() {
        let normal = InputSettings::default();
        let inverted = InputSettings {
            invert_combined: true,
            invert_handbrake: true,
            invert_clutch: true,
            ..InputSettings::default()
        };

        // At rest (all axes 0.0), both normal and inverted settings must output 0.0 everywhere.
        let rest = RawPadPedalsAndAux {
            combined_axis: Some(0.0),
            handbrake_axis: Some(0.0),
            clutch_axis: Some(0.0),
            ..RawPadPedalsAndAux::default()
        };
        assert_eq!(resolve_pad_pedals_and_aux(&rest, &normal), (0.0, 0.0, 0.0, 0.0));
        assert_eq!(resolve_pad_pedals_and_aux(&rest, &inverted), (0.0, 0.0, 0.0, 0.0));

        // Combined pedal wheel (no separate RT/LT axes): +Y = throttle, -Y = brake; invert flips.
        let wheel_pos = RawPadPedalsAndAux {
            combined_axis: Some(0.8),
            handbrake_axis: Some(0.7),
            clutch_axis: Some(-0.6),
            ..RawPadPedalsAndAux::default()
        };
        let (t_n, b_n, hb_n, cl_n) = resolve_pad_pedals_and_aux(&wheel_pos, &normal);
        assert!(t_n > 0.7 && b_n == 0.0);
        assert!((hb_n - 0.7).abs() < 1e-5);
        assert!((cl_n - 0.6).abs() < 1e-5);

        let (t_i, b_i, hb_i, cl_i) = resolve_pad_pedals_and_aux(&wheel_pos, &inverted);
        assert!(t_i == 0.0 && b_i > 0.7, "invert_combined must flip +Y to brake");
        assert_eq!(hb_i, 0.0, "invert_handbrake must ignore +X");
        assert_eq!(cl_i, 0.0, "invert_clutch must ignore -Y");

        let wheel_neg = RawPadPedalsAndAux {
            combined_axis: Some(-0.8),
            handbrake_axis: Some(-0.7),
            clutch_axis: Some(0.6),
            ..RawPadPedalsAndAux::default()
        };
        let (t_i2, b_i2, hb_i2, cl_i2) = resolve_pad_pedals_and_aux(&wheel_neg, &inverted);
        assert!(t_i2 > 0.7 && b_i2 == 0.0, "invert_combined must flip -Y to throttle");
        assert!((hb_i2 - 0.7).abs() < 1e-5, "invert_handbrake must activate on -X");
        assert!((cl_i2 - 0.6).abs() < 1e-5, "invert_clutch must activate on +Y");

        // When separate triggers exist on hardware (even before first trigger event populates
        // `rt_btn`/`lt_btn`), LeftStickY must NOT leak into throttle/brake.
        let gamepad_before_first_trigger_press = RawPadPedalsAndAux {
            has_separate_pedals: true,
            combined_axis: Some(0.9),
            ..RawPadPedalsAndAux::default()
        };
        assert_eq!(
            resolve_pad_pedals_and_aux(&gamepad_before_first_trigger_press, &normal),
            (0.0, 0.0, 0.0, 0.0)
        );
        assert_eq!(
            resolve_pad_pedals_and_aux(&gamepad_before_first_trigger_press, &inverted),
            (0.0, 0.0, 0.0, 0.0)
        );

        let gamepad_with_triggers = RawPadPedalsAndAux {
            rt_btn: Some(0.0),
            lt_btn: Some(0.0),
            combined_axis: Some(0.9),
            ..RawPadPedalsAndAux::default()
        };
        assert_eq!(
            resolve_pad_pedals_and_aux(&gamepad_with_triggers, &normal),
            (0.0, 0.0, 0.0, 0.0)
        );

        // Non-finite axes must never produce NaN.
        let nan_axes = RawPadPedalsAndAux {
            combined_axis: Some(f32::NAN),
            handbrake_axis: Some(f32::INFINITY),
            clutch_axis: Some(f32::NEG_INFINITY),
            ..RawPadPedalsAndAux::default()
        };
        assert_eq!(resolve_pad_pedals_and_aux(&nan_axes, &inverted), (0.0, 0.0, 0.0, 0.0));

        // reset_steering_state clears both kb_steer_state and pad_steer_state.
        let mut mgr = InputManager::new(false);
        mgr.set_steer_states(0.85, -0.45);
        assert_eq!(mgr.steer_states(), (0.85, -0.45));
        mgr.reset_steering_state();
        assert_eq!(mgr.steer_states(), (0.0, 0.0));
    }

    #[test]
    fn multi_usb_hid_disambiguation_hshifter_dogleg_and_joy_to_key_hold_modes() {
        use rbr_formats::sim_rig::{AxisCalibration, JoyContext};

        let wheel_key = HidDeviceKey::new("Moza R9", Some((0x346e, 0x0002)), 0);
        let pedals_key = HidDeviceKey::new("Heusinkveld Sprint", Some((0x30b7, 0x1001)), 0);
        let box0_key = HidDeviceKey::new("USB Button Box", Some((0x1209, 0x0001)), 0);
        let box1_key = HidDeviceKey::new("USB Button Box", Some((0x1209, 0x0001)), 1);

        let mut wheel_axes = HashMap::new();
        wheel_axes.insert(HidAxisId::RawCode(0x0001_0030), -0.50);
        let mut wheel_btns = HashMap::new();
        wheel_btns.insert(HidButtonId::RawCode(0x0009_0002), (true, 1.0)); // physical gate 2

        let mut pedal_axes = HashMap::new();
        pedal_axes.insert(HidAxisId::RawCode(0x0001_0032), -0.80); // inverted brake pressed 90%

        let mut box0_axes = HashMap::new();
        box0_axes.insert(HidAxisId::Mapped(MappedAxis::DPadY), 1.0); // POV up
        let mut box1_btns = HashMap::new();
        box1_btns.insert(HidButtonId::RawCode(0x0009_0005), (true, 1.0));

        let devices = vec![
            LiveHidDevice {
                key: wheel_key.clone(),
                axes: wheel_axes,
                buttons: wheel_btns,
                ff_supported: true,
            },
            LiveHidDevice {
                key: pedals_key.clone(),
                axes: pedal_axes,
                buttons: HashMap::new(),
                ff_supported: false,
            },
            LiveHidDevice {
                key: box0_key.clone(),
                axes: box0_axes,
                buttons: HashMap::new(),
                ff_supported: false,
            },
            LiveHidDevice {
                key: box1_key.clone(),
                axes: HashMap::new(),
                buttons: box1_btns,
                ff_supported: false,
            },
        ];

        // 1. Multi-device axis & duplicate-name button box disambiguation.
        let steer_bind = AxisBinding {
            device: Some(wheel_key.clone()),
            axis: Some(HidAxisId::RawCode(0x0001_0030)),
            cal: AxisCalibration::default(),
        };
        let brake_bind = AxisBinding {
            device: Some(pedals_key),
            axis: Some(HidAxisId::RawCode(0x0001_0032)),
            cal: AxisCalibration {
                invert: true,
                ..AxisCalibration::default()
            },
        };
        let (raw_s, _) = read_bound_axis(&devices, &steer_bind).expect("wheel steer raw");
        assert!((raw_s + 0.50).abs() < 1e-5);
        let (raw_b, is_01) = read_bound_axis(&devices, &brake_bind).expect("pedal brake raw");
        assert!((brake_bind.cal.calibrate_unipolar(raw_b, is_01) - 0.90).abs() < 1e-5);

        let b0_test = ButtonBinding {
            device: Some(box0_key.clone()),
            button: HidButtonId::RawCode(0x0009_0005),
        };
        let b1_test = ButtonBinding {
            device: Some(box1_key.clone()),
            button: HidButtonId::RawCode(0x0009_0005),
        };
        assert!(!read_bound_button(&devices, &b0_test), "box 0 must not read box 1 button");
        assert!(read_bound_button(&devices, &b1_test), "box 1 must read its own button");

        // 2. Integrated wheel H-shifter gate + Dogleg 5-speed remap + AutoNeutral false/true.
        let mut hs = HShifterConfig {
            enabled: true,
            ..HShifterConfig::default()
        };
        hs.set_gate(
            2,
            Some(ButtonBinding {
                device: Some(wheel_key.clone()),
                button: HidButtonId::RawCode(0x0009_0002),
            }),
        );
        // Normal 6-speed: physical gate 2 -> 2nd gear (index 3).
        assert_eq!(read_bound_hshifter_gate(&devices, &hs, false, 7), Some(3));
        // Dogleg 5-speed (max_gear = 6): physical gate 2 -> 1st gear (index 2).
        assert_eq!(read_bound_hshifter_gate(&devices, &hs, true, 6), Some(2));
        // Dogleg disabled on 6-speed (max_gear = 7): physical gate 2 stays 2nd gear (index 3).
        assert_eq!(read_bound_hshifter_gate(&devices, &hs, true, 7), Some(3));

        let mut tracker = HShifterGateTracker::default();
        assert_eq!(tracker.update_with_mode(Some(3), false), Some(3));
        assert_eq!(tracker.update_with_mode(None, false), Some(3), "AutoNeutral=false keeps last gate");
        assert_eq!(tracker.update_with_mode(None, true), Some(1), "AutoNeutral=true returns Neutral");

        // 3. Joy-to-Key: shared button ShortHold (750 ms + 25 ms, 350 ms window) vs LongHold (1500 ms + 25 ms) + POV hat + Context.
        let shared_btn = b1_test;
        let pov_btn = ButtonBinding {
            device: Some(box0_key),
            button: HidButtonId::AxisThreshold {
                axis: HidAxisId::Mapped(MappedAxis::DPadY),
                positive: true,
                threshold: 0.5,
            },
        };
        let bindings = vec![
            JoyToKeyBinding {
                action: JoyAction::Wipers,
                button: shared_btn.clone(),
                trigger: JoyTriggerType::ShortHold,
                context: JoyContext::Driving,
            },
            JoyToKeyBinding {
                action: JoyAction::Headlights,
                button: shared_btn,
                trigger: JoyTriggerType::LongHold,
                context: JoyContext::Driving,
            },
            JoyToKeyBinding {
                action: JoyAction::PacenoteEarlier,
                button: pov_btn,
                trigger: JoyTriggerType::Instant,
                context: JoyContext::Driving,
            },
        ];
        let mut eval = JoyToKeyEvaluator::default();
        // Driving context suppressed when `in_menu == true`.
        let mut act = PadActions::default();
        eval.update(&bindings, &devices, true, 0.1, &mut act);
        assert!(!act.pacenote_earlier && !act.wipers && !act.headlights);

        // Hold for 850 ms in driving -> POV fires on frame 0 only; release at 850 ms fires ONLY ShortHold!
        let mut pov_fires = 0usize;
        let mut short_fires = 0usize;
        let mut long_fires = 0usize;
        for _ in 0..17 {
            let mut a = PadActions::default();
            eval.update(&bindings, &devices, false, 0.05, &mut a);
            if a.pacenote_earlier {
                pov_fires += 1;
            }
            if a.wipers {
                short_fires += 1;
            }
            if a.headlights {
                long_fires += 1;
            }
        }
        assert_eq!(pov_fires, 1, "POV hat Instant must fire once without repeat spam");
        assert_eq!(short_fires, 0, "ShortHold with LongHold sibling waits for release");
        assert_eq!(long_fires, 0);

        // Release shared button at 850 ms -> fires ShortHold only.
        let mut released_devs = devices.clone();
        released_devs[3].buttons.clear();
        let mut a_rel = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.05, &mut a_rel);
        assert!(a_rel.wipers && !a_rel.headlights);

        // Hold for 1550 ms -> fires LongHold at >= 1525 ms, and release does NOT fire ShortHold!
        for _ in 0..31 {
            let mut a = PadActions::default();
            eval.update(&bindings, &devices, false, 0.05, &mut a);
            if a.wipers {
                short_fires += 1;
            }
            if a.headlights {
                long_fires += 1;
            }
        }
        assert_eq!(long_fires, 1);
        assert_eq!(short_fires, 0);
        let mut a_rel2 = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.05, &mut a_rel2);
        assert!(!a_rel2.wipers && !a_rel2.headlights);

        // 4. ASCII live axis bars stay fixed-width and handle NaN safely.
        assert_eq!(format_live_axis_bar(0.0, true), "[----#----]");
        assert_eq!(format_live_axis_bar(-1.0, true), "[#---|----]");
        assert_eq!(format_live_axis_bar(1.0, true), "[----|---#]");
        assert_eq!(format_live_axis_bar(0.5, false), "[=====-----]");
        assert_eq!(format_live_axis_bar(f32::NAN, false), "[----------]");
    }

    #[test]
    fn audit_b_v2_sim_rig_bindings_suppress_conflicting_legacy_gamepad_buttons() {
        use rbr_formats::sim_rig::JoyContext;
        let pad_key = HidDeviceKey::new("Xbox Series Controller", Some((0x045e, 0x0b12)), 0);
        let wheel_key = HidDeviceKey::new("Logitech G29 Racing Wheel", Some((0x046d, 0xc24f)), 0);
        let devices = vec![
            LiveHidDevice {
                key: pad_key.clone(),
                axes: HashMap::new(),
                buttons: HashMap::new(),
                ff_supported: false,
            },
            LiveHidDevice {
                key: wheel_key.clone(),
                axes: HashMap::new(),
                buttons: HashMap::new(),
                ff_supported: true,
            },
        ];

        let mut cfg = SimRigConfig::default();
        // Bind Start -> Pause (All) and Select -> LongHold CallForHelp (Driving) on Xbox pad.
        cfg.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::Pause,
            button: ButtonBinding {
                device: Some(pad_key.clone()),
                button: HidButtonId::Mapped(MappedButton::Start),
            },
            trigger: JoyTriggerType::Instant,
            context: JoyContext::All,
        });
        cfg.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::CallForHelp,
            button: ButtonBinding {
                device: Some(pad_key.clone()),
                button: HidButtonId::RawCode(0xDEAD_BEEF),
            },
            trigger: JoyTriggerType::LongHold,
            context: JoyContext::Driving,
        });
        // Bind G29 H-shifter gate 1 to North on wheel (device 1).
        cfg.hshifter.enabled = true;
        cfg.hshifter.set_gate(
            1,
            Some(ButtonBinding {
                device: Some(wheel_key),
                button: HidButtonId::Mapped(MappedButton::North),
            }),
        );

        // Start & Select on Xbox pad MUST be suppressed from legacy hardcoded Restart/CFH!
        assert!(is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::Start),
            Some(0x01)
        ));
        assert!(is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::Select),
            Some(0xDEAD_BEEF)
        ));
        // Unbound West on Xbox pad MUST still allow legacy toggle_auto_shift.
        assert!(!is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::West),
            Some(0x02)
        ));
        // North on G29 (bound to H-shifter gate 1) MUST suppress legacy cycle_cam on G29,
        // while North on Xbox pad (device 0) remains unsuppressed!
        assert!(is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            1,
            Some(MappedButton::North),
            Some(0x03)
        ));
        assert!(!is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::North),
            Some(0x03)
        ));

        // V-14: Polled legacy handbrake (South/East) & ignition (RightThumb) suppress when bound,
        // and `raw_code: None` never falsely matches `RawCode(0)`.
        cfg.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::Wipers,
            button: ButtonBinding {
                device: Some(pad_key.clone()),
                button: HidButtonId::Mapped(MappedButton::South),
            },
            trigger: JoyTriggerType::Instant,
            context: JoyContext::Driving,
        });
        cfg.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::Headlights,
            button: ButtonBinding {
                device: Some(pad_key.clone()),
                button: HidButtonId::RawCode(0),
            },
            trigger: JoyTriggerType::Instant,
            context: JoyContext::Driving,
        });
        assert!(is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::South),
            None
        ));
        assert!(!is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::RightThumb),
            None
        ));
        assert!(is_legacy_button_overridden_by_sim_rig(
            &cfg,
            &devices,
            0,
            Some(MappedButton::RightThumb),
            Some(0)
        ));
    }

    #[test]
    fn stage1b4_if_m1_joy_to_key_retail_750_1500_ms_and_350_ms_shared_cutoff() {
        use rbr_formats::sim_rig::JoyContext;
        let box_key = HidDeviceKey::new("Button Box", Some((0x1209, 0x0001)), 0);
        let btn = ButtonBinding {
            device: Some(box_key.clone()),
            button: HidButtonId::RawCode(1),
        };
        let mut pressed_devs = vec![LiveHidDevice {
            key: box_key.clone(),
            axes: HashMap::new(),
            buttons: HashMap::new(),
            ff_supported: false,
        }];
        pressed_devs[0].buttons.insert(HidButtonId::RawCode(1), (true, 1.0));
        let released_devs = vec![LiveHidDevice {
            key: box_key,
            axes: HashMap::new(),
            buttons: HashMap::new(),
            ff_supported: false,
        }];
        let bindings = vec![
            JoyToKeyBinding {
                action: JoyAction::Wipers,
                button: btn.clone(),
                trigger: JoyTriggerType::ShortHold,
                context: JoyContext::Driving,
            },
            JoyToKeyBinding {
                action: JoyAction::Headlights,
                button: btn,
                trigger: JoyTriggerType::LongHold,
                context: JoyContext::Driving,
            },
        ];

        // (a) Hold 600 ms and release -> NEITHER fires (retail ShortHold threshold is 750 + 25 = 775 ms).
        let mut eval = JoyToKeyEvaluator::default();
        for _ in 0..12 {
            let mut a = PadActions::default();
            eval.update(&bindings, &pressed_devs, false, 0.05, &mut a);
            assert!(!a.wipers && !a.headlights);
        }
        let mut rel = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.05, &mut rel);
        assert!(
            !rel.wipers && !rel.headlights,
            "IF-M1: releasing at 600 ms must NOT fire ShortHold (retail threshold 775 ms)"
        );

        // (b) Hold 850 ms (inside [775 ms, 1100 ms)) and release -> ONLY ShortHold fires.
        for _ in 0..17 {
            let mut a = PadActions::default();
            eval.update(&bindings, &pressed_devs, false, 0.05, &mut a);
            assert!(!a.wipers && !a.headlights);
        }
        let mut rel2 = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.05, &mut rel2);
        assert!(
            rel2.wipers && !rel2.headlights,
            "IF-M1: releasing at 850 ms must fire ShortHold only"
        );

        // (c) Hold 1250 ms (past 750 + 350 = 1100 ms cutoff, before 1525 ms LongHold) and release -> NEITHER fires!
        for _ in 0..25 {
            let mut a = PadActions::default();
            eval.update(&bindings, &pressed_devs, false, 0.05, &mut a);
            assert!(
                !a.wipers && !a.headlights,
                "IF-M1: holding 1250 ms must NOT fire LongHold (retail threshold 1525 ms)"
            );
        }
        let mut rel3 = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.05, &mut rel3);
        assert!(
            !rel3.wipers && !rel3.headlights,
            "IF-M1: releasing at 1250 ms (past 1100 ms cutoff) must fire neither ShortHold nor LongHold"
        );

        // (d) Hold 1550 ms -> ONLY LongHold fires while held; release fires neither.
        let mut long_fired = false;
        for _ in 0..31 {
            let mut a = PadActions::default();
            eval.update(&bindings, &pressed_devs, false, 0.05, &mut a);
            assert!(!a.wipers);
            if a.headlights {
                long_fired = true;
            }
        }
        assert!(long_fired, "IF-M1: holding 1550 ms must fire LongHold");
        let mut rel4 = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.05, &mut rel4);
        assert!(!rel4.wipers && !rel4.headlights);
    }

    #[test]
    fn stage1b4_if_m3_disabled_or_sequential_hshifter_never_polls_legacy_shifter() {
        let mut hs_disabled_bound = HShifterConfig {
            enabled: false,
            ..HShifterConfig::default()
        };
        hs_disabled_bound.set_gate(
            1,
            Some(ButtonBinding {
                device: None,
                button: HidButtonId::RawCode(1),
            }),
        );
        assert!(
            !should_poll_legacy_dedicated_shifter(&hs_disabled_bound, true),
            "IF-M3: disabled H-shifter with bound gates must NOT fall back to legacy shifter"
        );

        let hs_disabled_default = HShifterConfig {
            enabled: false,
            ..HShifterConfig::default()
        };
        assert!(
            !should_poll_legacy_dedicated_shifter(&hs_disabled_default, true),
            "IF-M3: disabled H-shifter must NOT fall back to legacy shifter"
        );

        let hs_seq = HShifterConfig {
            enabled: true,
            ..HShifterConfig::default()
        };
        assert!(
            !should_poll_legacy_dedicated_shifter(&hs_seq, false),
            "IF-M3: sequential mode / sequential car must NOT poll legacy H-shifter"
        );
        assert!(
            should_poll_legacy_dedicated_shifter(&hs_seq, true),
            "IF-M3: enabled unbound H-shifter on H-pattern car may poll legacy dedicated shifter"
        );
    }

    #[test]
    fn stage1b4_if_l1_sequential_debounce_cross_clears_opposite_cooldown() {
        // Retail `RBRControls.dll!0x100301d0` / `0x1003023f`:
        // accepted Up clears Down timestamp (`0x101a1840 = 0`), accepted Down clears Up timestamp.
        let debounce_s = 0.060_f32; // 60 ms
        let mut up_cd = 0.0_f32;
        let mut down_cd = 0.0_f32;

        // t = 0 ms: Down accepted -> down_cd = 60 ms.
        let (u0, d0) = step_sequential_shift_debounce(false, true, debounce_s, &mut up_cd, &mut down_cd);
        assert!(!u0 && d0);
        // Advance 20 ms -> down_cd = 40 ms.
        up_cd = (up_cd - 0.020).max(0.0);
        down_cd = (down_cd - 0.020).max(0.0);

        // t = 20 ms: Up accepted -> MUST cross-clear down_cd to 0.0!
        let (u1, d1) = step_sequential_shift_debounce(true, false, debounce_s, &mut up_cd, &mut down_cd);
        assert!(u1 && !d1);
        // Advance 20 ms (t = 40 ms, still < 60 ms since initial Down) -> recovery Down MUST succeed!
        up_cd = (up_cd - 0.020).max(0.0);
        down_cd = (down_cd - 0.020).max(0.0);
        let (u2, d2) = step_sequential_shift_debounce(false, true, debounce_s, &mut up_cd, &mut down_cd);
        assert!(
            !u2 && d2,
            "IF-L1: accepted Shift-Up must cross-clear Shift-Down cooldown so rapid Down->Up->Down succeeds"
        );
    }

    #[test]
    fn stage1b4_if_l2_update_ffb_respects_intentional_zero_di_magnitude() {
        let mut mgr = InputManager::new(false);
        // Pass non-zero unshaped `ffb_output` paired with deadzone-zeroed `ffb_di_magnitude == 0`.
        mgr.update_ffb(0.25, 0, 0.0);
        assert_eq!(
            mgr.constant_force_magnitude(),
            0,
            "IF-L2: update_ffb must honor explicit ffb_di_magnitude == 0 instead of falling back to ffb_output"
        );
        mgr.update_ffb(0.0, -4_200, 0.0);
        assert_eq!(mgr.constant_force_magnitude(), -4_200);
    }

    #[test]
    fn residual_ngp_async_input_poller_and_control_packet_0x1008e380_0x1008ea30() {
        assert_eq!(std::mem::size_of::<NgpControlPacket>(), 32);
        // Verify exact `NGP.dll!0x1008ea5f..0x1008eaf8` 32-byte field offsets!
        assert_eq!(std::mem::offset_of!(NgpControlPacket, throttle), 0x00);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, brake), 0x04);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, handbrake), 0x08);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, clutch), 0x0c);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, steer), 0x10);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, flags), 0x14);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, target_gear), 0x18);
        assert_eq!(std::mem::offset_of!(NgpControlPacket, lookback_flags), 0x1c);

        // 1. `inputRate == 0` stays synchronous (`async_enabled == false`).
        let sync_poller = AsyncInputPoller::new(0, true);
        assert_eq!(sync_poller.rate_hz(), 0);
        assert!(!sync_poller.is_async_enabled());

        // 2. `inputRate > 1000` clamps to `1000` Hz without spawning an idle sleeper thread.
        let async_poller = AsyncInputPoller::new(5000, true);
        assert_eq!(async_poller.rate_hz(), 1000);
        assert!(async_poller.is_async_enabled());

        // 3. Control packet bitmask, default `target_gear == 0` when no H-shifter gate active,
        //    `h_shifter_gear - 1`, duplicate-gear suppression, and atomic steer.
        let p_no_h = NgpControlPacket::pack(0.0, 0.0, 0.0, 0.0, 0.0, false, false, 0, 1, 0, 0);
        assert_eq!(p_no_h.target_gear, 0);
        assert_eq!(p_no_h.flags, 0);
        let p_new_gear = NgpControlPacket::pack(
            -0.375, 0.8, 0.1, 0.0, 0.2, true, false, 4, 2, 0x20, 1,
        );
        assert_eq!(p_new_gear.target_gear, 3); // 4 - 1
        assert_eq!(
            p_new_gear.flags,
            NGP_CTRL_FLAG_SHIFT_UP | NGP_CTRL_FLAG_HSHIFTER_GEAR | NGP_CTRL_FLAG_AUX_10
        );
        let p_dup_gear = NgpControlPacket::pack(
            0.625, 0.9, 0.0, 0.0, 0.0, false, true, 4, 3, 0x40, 0,
        );
        assert_eq!(p_dup_gear.target_gear, 3);
        assert_eq!(
            p_dup_gear.flags,
            NGP_CTRL_FLAG_SHIFT_DOWN | NGP_CTRL_FLAG_AUX_20,
            "duplicate H-shifter target_gear == current_gear must suppress bit 2"
        );

        async_poller.publish_packet(p_new_gear);
        assert_eq!(async_poller.latest_steer().to_bits(), (-0.375f32).to_bits());
        async_poller.publish_packet(p_dup_gear);
        assert_eq!(async_poller.latest_steer().to_bits(), 0.625f32.to_bits());
        let drained = async_poller.drain_packets();
        assert_eq!(drained, vec![p_new_gear, p_dup_gear]);
    }

    #[test]
    fn regression_review_constant_force_disconnect_teardown_matches_wheel_name() {
        struct MockWheel(&'static str);
        impl crate::ffb::ConstantForceBackend for MockWheel {
            fn device_name(&self) -> &str {
                self.0
            }
            fn set_constant_force(&mut self, _di_magnitude: i32) -> bool {
                true
            }
            fn stop(&mut self) {}
        }
        let mut im = InputManager::new(false);
        im.constant_force = ConstantForceController::with_backend(
            Box::new(MockWheel("Logitech G29 Driving Force Racing Wheel")),
            0,
        );
        assert!(im.constant_force.is_connected());
        // Unrelated controller disconnect must leave wheel FFB intact.
        im.maybe_disconnect_constant_force("Xbox Wireless Controller");
        assert!(im.constant_force.is_connected());
        // Matching wheel disconnect tears down the stale controller so replug re-probes cleanly.
        im.maybe_disconnect_constant_force("logitech g29 driving force racing wheel");
        assert!(!im.constant_force.is_connected());
    }

    #[test]
    fn linux_evdev_mapping_tables_cover_wheels_gamepads_hats_and_paddles() {
        use super::linux_evdev_map::*;

        assert!((normalize_abs(0, 0, 65_535) - (-1.0)).abs() < 1e-5);
        assert!((normalize_abs(65_535, 0, 65_535) - 1.0).abs() < 1e-5);
        assert!(normalize_abs(0, -32_768, 32_768).abs() < 1e-5);
        assert_eq!(normalize_abs(5, 10, 10), 0.0);

        // Standard axes + Y-negation parity with `gilrs` Linux convention.
        assert_eq!(map_abs_code(ABS_X, true, true), Some((MappedAxis::LeftStickX, false)));
        assert_eq!(map_abs_code(ABS_Y, true, true), Some((MappedAxis::LeftStickY, true)));
        assert_eq!(map_abs_code(ABS_Z, true, true), Some((MappedAxis::LeftZ, false)));
        assert_eq!(map_abs_code(ABS_RZ, true, true), Some((MappedAxis::RightZ, false)));
        assert_eq!(map_abs_code(ABS_GAS, false, false), Some((MappedAxis::RightZ, false)));
        assert_eq!(map_abs_code(ABS_GAS, true, true), None);
        assert_eq!(map_abs_code(ABS_BRAKE, false, false), Some((MappedAxis::LeftZ, false)));
        assert_eq!(map_abs_code(ABS_HAT0X, false, false), Some((MappedAxis::DPadX, false)));
        assert_eq!(map_abs_code(ABS_HAT0Y, false, false), Some((MappedAxis::DPadY, true)));

        // Buttons + wheel paddle fallback when gamepad shoulders absent.
        assert_eq!(map_key_code(BTN_SOUTH, true), Some(MappedButton::South));
        assert_eq!(map_key_code(BTN_TR, true), Some(MappedButton::RightTrigger));
        assert_eq!(map_key_code(BTN_DPAD_UP, true), Some(MappedButton::DPadUp));
        assert_eq!(map_key_code(BTN_GEAR_UP, false), Some(MappedButton::RightTrigger));
        assert_eq!(map_key_code(BTN_GEAR_DOWN, false), Some(MappedButton::LeftTrigger));
        assert_eq!(map_key_code(BTN_GEAR_UP, true), None);

        // Hat-to-D-pad synthesis.
        assert_eq!(
            hat_axis_to_buttons(MappedAxis::DPadX, -1.0),
            Some([(MappedButton::DPadLeft, true), (MappedButton::DPadRight, false)])
        );
        assert_eq!(
            hat_axis_to_buttons(MappedAxis::DPadY, 1.0),
            Some([(MappedButton::DPadUp, true), (MappedButton::DPadDown, false)])
        );
    }

    #[test]
    fn outer_r1_a6_joy_to_key_latches_intra_frame_press_release_tap() {
        // A6-O1-3: a rapid press+release within a single poll frame leaves the live button state
        // `false`, but `latched_presses` carries the rising press edge so `Instant` actions fire!
        let dev_key = HidDeviceKey::new("Wheel Button Box".to_string(), Some((0x1234, 0x5678)), 0);
        let released_devs = vec![LiveHidDevice {
            key: dev_key.clone(),
            axes: HashMap::new(),
            buttons: HashMap::from([(HidButtonId::RawCode(42), (false, 0.0))]),
            ff_supported: false,
        }];
        let bindings = vec![JoyToKeyBinding {
            action: JoyAction::ShiftUp,
            button: ButtonBinding {
                device: Some(dev_key),
                button: HidButtonId::RawCode(42),
            },
            trigger: JoyTriggerType::Instant,
            context: rbr_formats::sim_rig::JoyContext::Driving,
        }];
        let mut eval = JoyToKeyEvaluator::default();

        // Without latched press, released snapshot does NOT fire.
        let mut acts_plain = PadActions::default();
        eval.update(&bindings, &released_devs, false, 0.016, &mut acts_plain);
        assert!(!acts_plain.shift_up);

        // With intra-frame latched press on device 0 raw_code 42, Instant action FIRES!
        let mut acts_tap = PadActions::default();
        let active = eval.update_with_latched_presses(
            &bindings,
            &released_devs,
            &[(0, None, 42)],
            false,
            0.016,
            &mut acts_tap,
        );
        assert!(active && acts_tap.shift_up, "A6-O1-3: intra-frame tap must trigger ShiftUp");

        // Subsequent frame with no press must NOT double-fire.
        let mut acts_next = PadActions::default();
        eval.update_with_latched_presses(&bindings, &released_devs, &[], false, 0.016, &mut acts_next);
        assert!(!acts_next.shift_up, "subsequent idle frame must not double-fire");

        // A6-R1-3 / A6-R2-2: Exercise production `apply_evdev_abs_sample` directly on intra-frame
        // POV hat (`ABS_HAT0Y`) press+release AND analog trigger (`ABS_Z` without digital L2)
        // fallback, proving rising edges latch into `pressed_out` and drive `JoyToKeyEvaluator`.
        let mut ev_axes = HashMap::new();
        let mut ev_buttons = HashMap::new();
        // Initial open seed (`init_presses` discarded, mirroring `EvdevDevice::try_open`).
        let mut init_presses = Vec::new();
        let _ = super::linux_evdev_map::apply_evdev_abs_sample(
            &mut ev_axes,
            &mut ev_buttons,
            true,
            true,
            true,
            false,
            false,
            super::linux_evdev_map::ABS_HAT0Y,
            0.0,
            &mut init_presses,
        );
        assert!(init_presses.is_empty());

        // Intra-frame hat tap: press `-1.0` (Y-negated -> `+1.0` = DPadUp) then release `0.0`!
        let mut frame_presses = Vec::new();
        assert!(super::linux_evdev_map::apply_evdev_abs_sample(
            &mut ev_axes,
            &mut ev_buttons,
            true,
            true,
            true,
            false,
            false,
            super::linux_evdev_map::ABS_HAT0Y,
            -1.0,
            &mut frame_presses,
        ));
        // Held sample must NOT duplicate rising edge; release returns live button state to `false`.
        let _ = super::linux_evdev_map::apply_evdev_abs_sample(
            &mut ev_axes,
            &mut ev_buttons,
            true,
            true,
            true,
            false,
            false,
            super::linux_evdev_map::ABS_HAT0Y,
            -1.0,
            &mut frame_presses,
        );
        let _ = super::linux_evdev_map::apply_evdev_abs_sample(
            &mut ev_axes,
            &mut ev_buttons,
            true,
            true,
            true,
            false,
            false,
            super::linux_evdev_map::ABS_HAT0Y,
            0.0,
            &mut frame_presses,
        );
        assert_eq!(
            frame_presses,
            vec![(
                Some(MappedButton::DPadUp),
                super::linux_evdev_map::encode_abs_raw_code(super::linux_evdev_map::ABS_HAT0Y)
            )],
            "A6-R2-2: production apply_evdev_abs_sample must emit exactly 1 latched DPadUp rising edge"
        );
        assert_eq!(
            ev_buttons.get(&HidButtonId::Mapped(MappedButton::DPadUp)),
            Some(&(false, 0.0)),
            "live button state is false after intra-frame release"
        );

        // Also test analog trigger (`ABS_Z` -> `LeftTrigger2`) when `has_digital_l2 == false`.
        let mut trig_presses = Vec::new();
        assert!(super::linux_evdev_map::apply_evdev_abs_sample(
            &mut ev_axes,
            &mut ev_buttons,
            true,
            true,
            true,
            false,
            false,
            super::linux_evdev_map::ABS_Z,
            0.8,
            &mut trig_presses,
        ));
        assert_eq!(
            trig_presses,
            vec![(
                Some(MappedButton::LeftTrigger2),
                super::linux_evdev_map::encode_abs_raw_code(super::linux_evdev_map::ABS_Z)
            )],
            "A6-R2-2: analog trigger fallback without digital L2 must latch rising LeftTrigger2 edge"
        );

        let dpad_dev_key = HidDeviceKey::new("Linux Wheel Hat".to_string(), Some((0x046d, 0xc24f)), 0);
        let hat_released_devs = vec![LiveHidDevice {
            key: dpad_dev_key.clone(),
            axes: ev_axes,
            buttons: ev_buttons,
            ff_supported: false,
        }];
        let hat_bindings = vec![JoyToKeyBinding {
            action: JoyAction::CycleCamera,
            button: ButtonBinding {
                device: Some(dpad_dev_key),
                button: HidButtonId::Mapped(MappedButton::DPadUp),
            },
            trigger: JoyTriggerType::Instant,
            context: rbr_formats::sim_rig::JoyContext::Driving,
        }];
        let mut hat_eval = JoyToKeyEvaluator::default();
        let mut hat_acts = PadActions::default();
        let latched: Vec<(usize, Option<MappedButton>, u32)> = frame_presses
            .iter()
            .map(|&(m, r)| (0, m, r))
            .collect();
        let hat_fired = hat_eval.update_with_latched_presses(
            &hat_bindings,
            &hat_released_devs,
            &latched,
            false,
            0.016,
            &mut hat_acts,
        );
        assert!(
            hat_fired && hat_acts.cycle_cam,
            "A6-R1-3 / A6-R2-2: latched POV hat DPadUp edge from apply_evdev_abs_sample must trigger CycleCamera"
        );
    }

    #[test]
    fn outer_r2_a6_r2_3_joy_poll_mode_and_a1_o2_2_hpattern_autodetect() {
        use rbr_formats::sim_rig::{
            HShifterMode, JoyContext, RbrControlsCarEntry, RbrControlsEngagement,
        };

        // 1. TOS-2 (`A1-O2-2`): `effective_hpattern_enabled` under `HShifterMode::AutoDetect`
        //    maps `h_pattern: None` (`-1`/omitted) -> `true`, `Some(false)` -> `false`, `Some(true)` -> `true`.
        let mut mgr = InputManager::new(false);
        mgr.sim_rig.hshifter.enabled = true;
        mgr.sim_rig.hshifter.mode = HShifterMode::AutoDetect;
        let mk_car = |h_pattern: Option<bool>| RbrControlsCarEntry {
            car_slot: Some(53),
            car_name: Some("TestCar".into()),
            h_pattern,
            engagement: RbrControlsEngagement::Synchro,
            dogleg: false,
        };
        mgr.set_active_car_gearbox(Some(mk_car(None)), 6);
        assert!(
            mgr.effective_hpattern_enabled(),
            "TOS-2: AutoDetect with h_pattern=None (-1) must default to H-pattern enabled"
        );
        mgr.set_active_car_gearbox(Some(mk_car(Some(false))), 6);
        assert!(
            !mgr.effective_hpattern_enabled(),
            "TOS-2: AutoDetect with h_pattern=Some(false) must disable H-pattern"
        );
        mgr.set_active_car_gearbox(Some(mk_car(Some(true))), 6);
        assert!(
            mgr.effective_hpattern_enabled(),
            "TOS-2: AutoDetect with h_pattern=Some(true) must enable H-pattern"
        );

        // 2. A6-R2-3: `JoyPollMode` allows UI-bound (`default_context`) AND legacy `Driving`-context
        //    `RestartStage` in `Pause` (`RBRControls.dll!0x10016b0f..0x10016b17`), allows
        //    `CycleCamera`/`RestartStage`/`PacenoteEarlier`/`PacenoteLater` in `Replay`, preserves
        //    edge-detection across `Driving -> Pause` hold (zero unpause bounce), and keeps
        //    `Driving`-only bindings (`Wipers`) gated in `Menu`/`Pause`/`Replay`.
        let dev_key = HidDeviceKey::new("SimButtonBox", None, 0);
        let bindings = vec![
            JoyToKeyBinding {
                action: JoyAction::Pause,
                button: ButtonBinding {
                    device: Some(dev_key.clone()),
                    button: HidButtonId::RawCode(1),
                },
                trigger: JoyTriggerType::Instant,
                context: JoyAction::Pause.default_context(),
            },
            JoyToKeyBinding {
                action: JoyAction::RestartStage,
                button: ButtonBinding {
                    device: Some(dev_key.clone()),
                    button: HidButtonId::RawCode(2),
                },
                trigger: JoyTriggerType::Instant,
                context: JoyContext::Driving, // legacy saved `sim_rig.ini` / `RBRControls.ini`
            },
            JoyToKeyBinding {
                action: JoyAction::CycleCamera,
                button: ButtonBinding {
                    device: Some(dev_key.clone()),
                    button: HidButtonId::RawCode(3),
                },
                trigger: JoyTriggerType::Instant,
                context: JoyContext::Driving, // legacy saved `sim_rig.ini`
            },
            JoyToKeyBinding {
                action: JoyAction::Wipers,
                button: ButtonBinding {
                    device: Some(dev_key.clone()),
                    button: HidButtonId::RawCode(4),
                },
                trigger: JoyTriggerType::Instant,
                context: JoyContext::Driving,
            },
        ];
        let mk_dev = |pressed: &[u32]| {
            let mut buttons = HashMap::new();
            for &c in pressed {
                buttons.insert(HidButtonId::RawCode(c), (true, 1.0));
            }
            vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: HashMap::new(),
                buttons,
                ff_supported: false,
            }]
        };
        let mut eval = JoyToKeyEvaluator::default();
        // Frame 1 (Driving): press Pause button -> fires `pause`.
        let mut a1 = PadActions::default();
        eval.update_with_latched_presses_mode(&bindings, &mk_dev(&[1]), &[], JoyPollMode::Driving, 0.016, &mut a1);
        assert!(a1.pause, "Pause must fire on rising edge in Driving");
        // Frame 2 (Pause): STILL holding Pause button, while pressing Restart + Wipers ->
        // Pause must NOT bounce-unpause, Restart MUST fire (even with Driving context!), Wipers stays gated!
        let mut a2 = PadActions::default();
        eval.update_with_latched_presses_mode(&bindings, &mk_dev(&[1, 2, 4]), &[], JoyPollMode::Pause, 0.016, &mut a2);
        assert!(!a2.pause, "A6-O2-3: holding Pause across Driving -> Pause must not bounce-unpause");
        assert!(a2.restart, "A6-R2-3: RestartStage must fire in Pause even with Driving context");
        assert!(!a2.wipers, "Driving-only Wipers must stay gated in Pause");
        // Frame 3 (Menu): RestartStage with Driving context stays gated in main Menu.
        let mut a3 = PadActions::default();
        eval.update_with_latched_presses_mode(&bindings, &mk_dev(&[2, 3, 4]), &[], JoyPollMode::Menu, 0.016, &mut a3);
        assert!(!a3.restart && !a3.cycle_cam && !a3.wipers, "Driving context stays gated in Menu");
        // Frame 4 (Replay): CycleCamera, RestartStage, PacenoteEarlier, PacenoteLater fire, while Wipers stays gated.
        let mut bindings_replay = bindings.clone();
        bindings_replay.push(JoyToKeyBinding {
            action: JoyAction::PacenoteEarlier,
            button: ButtonBinding {
                device: Some(dev_key.clone()),
                button: HidButtonId::RawCode(5),
            },
            trigger: JoyTriggerType::Instant,
            context: JoyContext::Driving,
        });
        let mut a4 = PadActions::default();
        eval.update_with_latched_presses_mode(&bindings_replay, &mk_dev(&[2, 3, 4, 5]), &[], JoyPollMode::Replay, 0.016, &mut a4);
        assert!(
            a4.cycle_cam && a4.restart && a4.pacenote_earlier && !a4.wipers,
            "A6-R2-3: Replay fires CycleCamera, RestartStage & PacenoteEarlier while gating Wipers"
        );
        // Shared ShortHold (Pause, All) + LongHold (RestartStage, Driving) on same button in Pause
        // must detect sibling LongHold via `mode.allows_binding(other)` so releasing at 850 ms fires ShortHold!
        let shared_btn = ButtonBinding {
            device: Some(dev_key.clone()),
            button: HidButtonId::RawCode(9),
        };
        let shared_binds = vec![
            JoyToKeyBinding {
                action: JoyAction::Pause,
                button: shared_btn.clone(),
                trigger: JoyTriggerType::ShortHold,
                context: JoyContext::All,
            },
            JoyToKeyBinding {
                action: JoyAction::RestartStage,
                button: shared_btn,
                trigger: JoyTriggerType::LongHold,
                context: JoyContext::Driving,
            },
        ];
        let mut eval_sh = JoyToKeyEvaluator::default();
        for _ in 0..17 {
            let mut a = PadActions::default();
            eval_sh.update_with_latched_presses_mode(&shared_binds, &mk_dev(&[9]), &[], JoyPollMode::Pause, 0.05, &mut a);
            assert!(!a.pause && !a.restart, "has_sibling_long must defer ShortHold until release in Pause");
        }
        let mut a_rel = PadActions::default();
        eval_sh.update_with_latched_presses_mode(&shared_binds, &mk_dev(&[]), &[], JoyPollMode::Pause, 0.05, &mut a_rel);
        assert!(a_rel.pause && !a_rel.restart, "releasing at 850 ms in Pause must fire deferred ShortHold");

        // 3. `InputManager::poll_joy_to_key` preserves `joy_eval` slots when focused and
        //    directly resets them when `window_focused == false` (bypassing `set_window_focused`
        //    so `poll_joy_to_key`'s own unfocused guard is discriminated).
        mgr.sim_rig.joy_to_key = bindings;
        mgr.joy_eval = eval;
        assert!(!mgr.joy_eval.slots.is_empty());
        mgr.window_focused = true;
        let _ = mgr.poll_joy_to_key(JoyPollMode::Pause, 0.016);
        assert!(
            !mgr.joy_eval.slots.is_empty(),
            "focused poll_joy_to_key must preserve joy_eval slots across frames"
        );
        mgr.window_focused = false;
        assert!(!mgr.joy_eval.slots.is_empty(), "precondition: slots still populated prior to unfocused poll");
        let _ = mgr.poll_joy_to_key(JoyPollMode::Pause, 0.016);
        assert!(
            mgr.joy_eval.slots.is_empty(),
            "unfocused poll_joy_to_key must drain and reset joy_eval directly"
        );
    }

    #[test]
    fn parked_a6_8_poll_any_gamepad_activity_consumes_latched_activity() {
        // A6-8: `poll_joy_to_key()` calls `drain_events_inner()` before `poll_any_gamepad_activity()`
        // runs in Menu / Attract Replay frames, so HID activity observed during `drain_events_inner()`
        // must latch in `pending_gamepad_activity` until consumed by `poll_any_gamepad_activity()`,
        // while `drain_events()` / focus loss clears any stale latch.
        let mut mgr = InputManager::new(false);
        assert!(!mgr.poll_any_gamepad_activity());

        mgr.pending_gamepad_activity = true;
        assert!(
            mgr.poll_any_gamepad_activity(),
            "A6-8: poll_any_gamepad_activity must observe latched activity drained earlier in the frame"
        );
        assert!(
            !mgr.poll_any_gamepad_activity(),
            "A6-8: latched activity must be consumed once so subsequent idle polls return false"
        );

        mgr.pending_gamepad_activity = true;
        mgr.set_window_focused(false);
        assert!(
            !mgr.poll_any_gamepad_activity(),
            "A6-8: focus loss / drain_events must discard stale latched gamepad activity"
        );
    }

    #[test]
    fn outer_r4_a6_o4_7_8_9_10_input_polarity_deadzone_focus_and_constant_force() {
        use std::sync::{Arc, Mutex};
        use crate::ffb::{ConstantForceBackend, ConstantForceController};

        // 1. `A6-O4-7`: Bound `sim_rig.steer` honors `input.ini` `InvertSteeringAxis` in both
        //    live driving (`bound_steer_raw`) and Controls Monitor (`monitor_axis_calibrated`).
        let steer_bind = rbr_formats::sim_rig::AxisBinding::default();
        let (_, norm_steer) = bound_steer_raw(&steer_bind, 0.5, false);
        let (_, inv_steer) = bound_steer_raw(&steer_bind, 0.5, true);
        assert!((norm_steer - (-0.5)).abs() < 1e-5 && (inv_steer - 0.5).abs() < 1e-5);
        let mon_norm = monitor_axis_calibrated(SimRigAxisKind::Steer, &steer_bind, 0.5, false, false);
        let mon_inv = monitor_axis_calibrated(SimRigAxisKind::Steer, &steer_bind, 0.5, false, true);
        assert!((mon_norm - 0.5).abs() < 1e-5 && (mon_inv - (-0.5)).abs() < 1e-5);

        // 2. `A6-O4-8`: Unbound `LeftStickX` passes sub-5% deflections through without a
        //    fabricated `0.05` deadzone.
        let (dz_small, steer_small) = unbound_stick_steer_raw(0.03, false);
        assert!(
            (dz_small - 0.03).abs() < 1e-6 && (steer_small - (-0.03)).abs() < 1e-6,
            "A6-O4-8: 3% stick deflection must not be zeroed by a fabricated 0.05 deadzone"
        );

        // 3. `A6-O4-9`: `poll_any_gamepad_activity` stays silent and discards pending activity
        //    when `window_focused == false` (directly bypassing `set_window_focused`).
        let mut mgr = InputManager::new(false);
        mgr.window_focused = false;
        mgr.pending_gamepad_activity = true;
        assert!(
            !mgr.poll_any_gamepad_activity(),
            "A6-O4-9: unfocused poll_any_gamepad_activity must return false"
        );
        assert!(
            !mgr.pending_gamepad_activity,
            "A6-O4-9: unfocused poll_any_gamepad_activity must clear stale pending flag"
        );

        // 4. `A6-O4-10`: Directional `ConstantForce` receives exact `ffb_di_magnitude` with zero
        //    synthetic impact-jolt injection even under a 30,000 N·s crash + heavy bumps.
        struct RecordingBackend(Arc<Mutex<Vec<i32>>>);
        impl ConstantForceBackend for RecordingBackend {
            fn device_name(&self) -> &str {
                "MockWheel"
            }
            fn set_constant_force(&mut self, di_magnitude: i32) -> bool {
                self.0.lock().unwrap().push(di_magnitude);
                true
            }
            fn stop(&mut self) {}
        }
        let log = Arc::new(Mutex::new(Vec::<i32>::new()));
        mgr.window_focused = true;
        mgr.constant_force =
            ConstantForceController::with_backend(Box::new(RecordingBackend(Arc::clone(&log))), 0);
        mgr.update_ffb_with_impact_state(0.25, 2500, 30_000.0, 1230.0, [5.0, 5.0], 0.016);
        mgr.update_ffb_with_impact_state(0.0, 0, 30_000.0, 1230.0, [5.0, 5.0], 0.016);
        let sent = log.lock().unwrap().clone();
        assert_eq!(
            sent,
            vec![2500, 0],
            "A6-O4-10: ConstantForce must send exact ffb_di_magnitude without synthetic impact jolt"
        );

        // 5. `A6-O1-1` + `REG-A6-4`: Initial resting axis (`-1.0`) and same-frame burst (`0.0 -> -1.0`)
        //    must NOT falsely report gamepad activity; genuine next-frame movement MUST report true.
        let mut raw_axes: HashMap<u32, f32> = HashMap::new();
        let mut deferred_raw_axes: HashMap<u32, f32> = HashMap::new();
        let mut newly_seen: HashSet<u32> = HashSet::new();
        assert!(
            !record_axis_activity_sample(&mut raw_axes, &mut deferred_raw_axes, &mut newly_seen, 1, 0.0),
            "A6-O1-1: first-seen axis baseline must not report activity"
        );
        assert!(
            !record_axis_activity_sample(&mut raw_axes, &mut deferred_raw_axes, &mut newly_seen, 1, -1.0),
            "REG-A6-4: same-frame burst on newly-seen axis must defer silently without activity"
        );
        assert_eq!(deferred_raw_axes.get(&1), Some(&-1.0));
        // Frame 2: drain deferred resting value `-1.0` -> real pedal press to `+0.8` reports activity!
        for (k, v) in deferred_raw_axes.drain() {
            raw_axes.insert(k, v);
        }
        newly_seen.clear();
        assert!(
            record_axis_activity_sample(&mut raw_axes, &mut deferred_raw_axes, &mut newly_seen, 1, 0.8),
            "A6-O1-1: genuine next-frame deflection from -1.0 to +0.8 must report activity"
        );
    }
}
