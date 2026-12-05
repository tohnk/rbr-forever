//! Unified native gamepad / steering wheel & pedal input (`gilrs`) merged with keyboard controls.
//!
//! Supports DualSense, Xbox, Switch Pro, and USB racing wheels/pedals across macOS, Linux, and
//! Windows, gracefully falling back to keyboard-only mode if HID access is unavailable.

use std::collections::HashSet;
use std::path::Path;
use std::time::Instant;

use gilrs::ff::{BaseEffect, BaseEffectType, Effect, EffectBuilder, Repeat, Replay, Ticks};
use gilrs::{Axis, Button, EventType, GamepadId, Gilrs};
use rbr_formats::ini::{
    IniDoc, InputFilterConfig, InputSettings, parse_input_filter_ini, parse_input_ini,
};
use rbr_formats::profile::{BindAction, ControlBindings};
use rbr_physics::CarInputs;
use winit::keyboard::KeyCode;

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

/// Discrete one-shot actions triggered from a connected controller this frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct PadActions {
    pub shift_up: bool,
    pub shift_down: bool,
    pub cycle_cam: bool,
    pub call_for_help: bool,
    pub restart: bool,
    pub toggle_auto_shift: bool,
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
    /// a physical gate, `None` when in the center neutral channel).
    pub fn update(&mut self, held_gate: Option<usize>) -> Option<usize> {
        if let Some(gate) = held_gate {
            self.engaged = true;
            self.active_gate = Some(gate);
            Some(gate)
        } else if self.engaged {
            self.active_gate = Some(1);
            Some(1)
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

fn compute_ffb_targets(ffb_output: f32, impact_impulse_ns: f32) -> FfbTargets {
    let ffb_clean = if ffb_output.is_finite() { ffb_output } else { 0.0 };
    let impact_clean = if impact_impulse_ns.is_finite() {
        impact_impulse_ns.max(0.0)
    } else {
        0.0
    };
    let rack_mag = (ffb_clean.abs() * 0.85).clamp(0.0, 1.0);
    let impact_mag = (impact_clean / 8_000.0).clamp(0.0, 1.0);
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

trait FfbHandle {
    fn set_gain(&self, gain: f32);
    fn play(&self);
    fn stop(&self);
}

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

struct PersistentFfbEffects<Id, H> {
    device_id: Id,
    strong: H,
    weak: H,
    playing: bool,
}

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

fn apply_ffb_step<Id, H, F>(
    state: &mut Option<PersistentFfbEffects<Id, H>>,
    active_device: Option<Id>,
    ffb_output: f32,
    impact_impulse_ns: f32,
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

    let targets = compute_ffb_targets(ffb_output, impact_impulse_ns);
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
    gilrs: Option<Gilrs>,
    pub active_pad_name: Option<String>,
    primary_pad_id: Option<GamepadId>,
    /// Loaded `PC_InputFilter.ini` steering filter channels (`STEER::BUTTON_DIGITAL`, `STEER::STICK`, `STEER::AXIS`).
    filter: InputFilterConfig,
    /// Loaded `input.ini` `[Settings]` axis inversion flags.
    settings: InputSettings,
    /// User-configurable keyboard action bindings (`RBR!0x0055d220`, `saves/keybindings.ini`).
    bindings: ControlBindings,
    /// Filtered digital keyboard steering state (`-1.0` right .. `+1.0` left).
    kb_steer_state: f32,
    /// Filtered analog gamepad stick steering state (`-1.0` right .. `+1.0` left).
    pad_steer_state: f32,
    /// Continuous USB H-shifter gate state tracker (auto-returns to Neutral on release).
    hshifter: HShifterGateTracker,
    /// Tracks whether the OS window currently has focus; when `false`, `gilrs` events are drained
    /// without feeding live steering/pedals/buttons into the vehicle.
    window_focused: bool,
    /// Persistent Strong + Weak `Repeat::Infinitely` force-feedback effects per connected FF device
    /// (updated via `set_gain`/`play`/`stop` without leaking `gilrs` `VecMap` effect IDs).
    ff_state: Option<PersistentFfbEffects<GamepadId, Effect>>,
    last_ff_update: Instant,
}

impl InputManager {
    #[must_use]
    pub fn new(enable_gamepad: bool) -> Self {
        Self::new_with_game_root(enable_gamepad, None)
    }

    /// Reloads `PC_InputFilter.ini` and `input.ini` from `game_root` after a live game-folder
    /// switch without resetting the active `gilrs` HID connection.
    pub fn reload_game_root_configs(&mut self, game_root: Option<&Path>) {
        let (filter, settings) = load_rbr_input_configs(game_root);
        self.filter = filter;
        self.settings = settings;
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
                gilrs: None,
                active_pad_name: None,
                primary_pad_id: None,
                filter,
                settings,
                bindings: ControlBindings::default(),
                kb_steer_state: 0.0,
                pad_steer_state: 0.0,
                hshifter: HShifterGateTracker::default(),
                window_focused: true,
                ff_state: None,
                last_ff_update: now,
            };
        }
        match Gilrs::new() {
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
                    hshifter: HShifterGateTracker::default(),
                    window_focused: true,
                    ff_state: None,
                    last_ff_update: now,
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
                    hshifter: HShifterGateTracker::default(),
                    window_focused: true,
                    ff_state: None,
                    last_ff_update: now,
                }
            }
        }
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

    /// Updates live keyboard control bindings (`RBR!0x0055d220`).
    pub fn set_bindings(&mut self, bindings: ControlBindings) {
        self.bindings = bindings;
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
        if let Some(st) = self.ff_state.as_mut() {
            st.stop_motors();
        }
    }

    /// Drives connected force-feedback / rumble HID hardware from NGP 7.5 shaped steering FFB
    /// output (`-1.0..=1.0`) and rigid-body impact impulses (N·s) using persistent Strong+Weak
    /// `Repeat::Infinitely` effects updated via `set_gain`/`play`/`stop`.
    pub fn update_ffb(&mut self, ffb_output: f32, impact_impulse_ns: f32) {
        if self.last_ff_update.elapsed().as_millis() < 35 {
            return;
        }
        self.last_ff_update = Instant::now();

        let Some(gilrs) = self.gilrs.as_mut() else {
            return;
        };
        let preferred_ff_id = self.primary_pad_id.filter(|&id| {
            let gp = gilrs.gamepad(id);
            gp.is_connected() && gp.is_ff_supported() && !is_dedicated_shifter_name(gp.name())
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
            |id| create_gilrs_ffb_pair(gilrs, id),
        );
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

    /// Drains queued `gilrs` events while preserving hotplug connect/disconnect tracking and
    /// discarding buffered `ButtonPressed` actions (called during pause, menu open, replay
    /// playback, and while unfocused so stale presses never fire on resume).
    pub fn drain_events(&mut self) {
        let Some(gilrs) = self.gilrs.as_mut() else {
            return;
        };
        while let Some(ev) = gilrs.next_event() {
            match ev.event {
                EventType::Connected => {
                    let name = gilrs.gamepad(ev.id).name().to_string();
                    eprintln!("Controller connected: {name}");
                    if !is_dedicated_shifter_name(&name) && self.primary_pad_id.is_none() {
                        self.primary_pad_id = Some(ev.id);
                        self.active_pad_name = Some(name);
                    }
                }
                EventType::Disconnected => {
                    let disconnected_name = gilrs.gamepad(ev.id).name().to_string();
                    if is_dedicated_shifter_name(&disconnected_name) {
                        self.hshifter.reset();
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
                _ => {}
            }
        }
    }

    /// Prints all connected HID gamepads / racing wheels (used by `--list-inputs`).
    pub fn print_connected_devices(&self) {
        let Some(gilrs) = &self.gilrs else {
            println!("No gamepad/wheel subsystem available.");
            return;
        };
        let mut count = 0usize;
        for (id, gp) in gilrs.gamepads() {
            if gp.is_connected() {
                count += 1;
                println!("  [{id:?}] {} (power: {:?})", gp.name(), gp.power_info());
            }
        }
        if count == 0 {
            println!("No connected gamepads or steering wheels detected.");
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

        if !self.window_focused {
            self.drain_events();
            self.pad_steer_state = 0.0;
        } else if let Some(gilrs) = self.gilrs.as_mut() {
            while let Some(ev) = gilrs.next_event() {
                match ev.event {
                    EventType::Connected => {
                        let name = gilrs.gamepad(ev.id).name().to_string();
                        eprintln!("Controller connected: {name}");
                        if !is_dedicated_shifter_name(&name) && self.primary_pad_id.is_none() {
                            self.primary_pad_id = Some(ev.id);
                            self.active_pad_name = Some(name);
                        }
                    }
                    EventType::Disconnected => {
                        let disconnected_name = gilrs.gamepad(ev.id).name().to_string();
                        if is_dedicated_shifter_name(&disconnected_name) {
                            self.hshifter.reset();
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
                    EventType::ButtonPressed(btn, _) => {
                        let gp = gilrs.gamepad(ev.id);
                        if routes_pad_actions(gp.name()) {
                            match btn {
                                Button::RightTrigger => actions.shift_up = true,
                                Button::LeftTrigger => actions.shift_down = true,
                                Button::North => actions.cycle_cam = true,
                                Button::Select => actions.call_for_help = true,
                                Button::Start => actions.restart = true,
                                Button::West => actions.toggle_auto_shift = true,
                                _ => {}
                            }
                        }
                    }
                    _ => {}
                }
            }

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
                // Steering: LeftStickX (-1 = left, +1 = right in gilrs -> negate for CarInputs +1 = left).
                // Apply deadzone + `PC_InputFilter.ini` `[STEER::STICK]` (`RBR!0x0048af90`).
                let raw_x = gp.value(Axis::LeftStickX);
                let dz_x = apply_deadzone(raw_x, 0.05);
                let steer_raw = if self.settings.invert_steering {
                    dz_x
                } else {
                    -dz_x
                };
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

                // Pedals, combined wheel axis, analog handbrake, and analog clutch honoring all
                // `input.ini` `[Settings]` inversion flags. Check hardware mapping codes as well as
                // live state so dual-trigger gamepads never leak `LeftStickY` into combined pedals
                // before the first trigger press populates `gilrs` `GamepadState`.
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
                    handbrake_btn: gp.is_pressed(Button::East) || gp.is_pressed(Button::South),
                    handbrake_axis: gp.axis_data(Axis::RightStickX).map(|d| d.value()),
                    clutch_axis: gp.axis_data(Axis::RightStickY).map(|d| d.value()),
                };
                let (rt, lt, hb, cl) = resolve_pad_pedals_and_aux(&raw_aux, &self.settings);
                if rt > 0.0 {
                    pad_throttle = rt;
                    pad_used = true;
                }
                if lt > 0.0 {
                    pad_brake = lt;
                    pad_used = true;
                }
                if hb > 0.0 {
                    pad_handbrake = hb;
                    pad_used = true;
                }

                // Ignition starter: RightThumb click on pad/wheel.
                if gp.is_pressed(Button::RightThumb) {
                    pad_ignition = true;
                    pad_used = true;
                }

                if cl > 0.0 {
                    pad_clutch = cl;
                    pad_used = true;
                }
            } else {
                self.primary_pad_id = None;
                self.active_pad_name = None;
                self.pad_steer_state = 0.0;
            }

            // Standalone dedicated USB H-shifter HID devices (Thrustmaster TH8A/TH8S, SHH,
            // Fanatec ClubSport Shifter, etc.) — never match integrated wheels (`G27`/`G29`/`G920`)
            // so wheel paddles never latch the H-shifter Neutral tracker.
            for (id, gp) in gilrs.gamepads() {
                if !gp.is_connected()
                    || !is_dedicated_shifter_name(gp.name())
                    || Some(id) == self.primary_pad_id
                {
                    continue;
                }
                any_shifter_connected = true;
                if !auto_shift {
                    let gate_buttons = [
                        (Button::C, 0usize),            // Reverse
                        (Button::South, 2usize),        // 1st
                        (Button::East, 3usize),         // 2nd
                        (Button::North, 4usize),        // 3rd
                        (Button::West, 5usize),         // 4th
                        (Button::LeftTrigger, 6usize),  // 5th
                        (Button::RightTrigger, 7usize), // 6th
                    ];
                    for (btn, gate) in gate_buttons {
                        if gp.is_pressed(btn) {
                            pad_hshifter_gate = Some(gate);
                            pad_used = true;
                            break;
                        }
                    }
                }
            }
        }
        if auto_shift || !any_shifter_connected {
            self.hshifter.reset();
        }
        let direct_gear = if auto_shift || !any_shifter_connected {
            None
        } else {
            self.hshifter.update(pad_hshifter_gate)
        };

        // Keyboard controls using live rebindable `ControlBindings` (`RBR!0x0055d220`),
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

        let inputs = CarInputs {
            throttle: pad_throttle.max(kb_throttle),
            brake: pad_brake.max(kb_brake),
            steer,
            handbrake: pad_handbrake.max(kb_handbrake),
            clutch: pad_clutch.max(kb_clutch),
            auto_shift,
            manual_clutch,
            direct_gear,
            ignition_starter: pad_ignition || kb_ignition,
        };

        (inputs, actions, pad_used)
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
    [
        game_root.join("PC_InputFilter.ini"),
        game_root.join("PC_InputFilter.ini.bak"),
    ]
    .into_iter()
    .find_map(|p| {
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
    let settings = std::fs::read(root.join("input.ini"))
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
            apply_ffb_step(&mut state, Some(1), ffb, impact, &mut make_pair);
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
        apply_ffb_step(&mut state, Some(1), f32::NAN, f32::INFINITY, &mut make_pair);
        assert_eq!(*create_count.borrow(), 1);
        assert_eq!(logs.borrow()[0].0.borrow().stops, 1);
        assert_eq!(*logs.borrow()[0].0.borrow().gains.last().unwrap(), 0.0);
        assert!(!state.as_ref().unwrap().playing);

        // Resuming activity on same device reuses the existing handles without recreating.
        apply_ffb_step(&mut state, Some(1), 0.7, 0.0, &mut make_pair);
        assert_eq!(*create_count.borrow(), 1);
        assert_eq!(logs.borrow()[0].0.borrow().plays, 2);
        assert!(state.as_ref().unwrap().playing);

        // Switching FF device stops device 1 and allocates once for device 2.
        apply_ffb_step(&mut state, Some(2), 0.6, 0.0, &mut make_pair);
        assert_eq!(*create_count.borrow(), 2);
        assert_eq!(logs.borrow()[0].0.borrow().stops, 2);
        assert_eq!(logs.borrow()[1].0.borrow().plays, 1);

        // Stop on pause/menu/focus loss silences motors while keeping device handles intact.
        state.as_mut().unwrap().stop_motors();
        assert_eq!(logs.borrow()[1].0.borrow().stops, 1);
        assert!(!state.as_ref().unwrap().playing);

        // Disconnect clears state cleanly.
        apply_ffb_step(&mut state, None, 0.9, 0.0, &mut make_pair);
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
}
