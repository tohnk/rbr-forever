//! Unified native gamepad / steering wheel & pedal input (`gilrs`) merged with keyboard controls.
//!
//! Supports DualSense, Xbox, Switch Pro, and USB racing wheels/pedals across macOS, Linux, and
//! Windows, gracefully falling back to keyboard-only mode if HID access is unavailable.

use std::collections::HashSet;
use std::path::Path;
use std::time::Instant;

use gilrs::ff::{BaseEffect, BaseEffectType, Effect, EffectBuilder, Repeat, Replay, Ticks};
use gilrs::{Axis, Button, EventType, Gilrs};
use rbr_formats::ini::{
    IniDoc, InputFilterConfig, InputSettings, parse_input_filter_ini, parse_input_ini,
};
use rbr_formats::profile::{BindAction, ControlBindings};
use rbr_physics::CarInputs;
use winit::keyboard::KeyCode;

/// Formats a [`KeyCode`] to its canonical persisted binding name (`"KeyW"`, `"Space"`, etc.).
#[must_use]
pub fn key_code_name(code: KeyCode) -> String {
    format!("{code:?}")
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
        "Comma" => KeyCode::Comma,
        "Period" => KeyCode::Period,
        "Slash" => KeyCode::Slash,
        "Semicolon" => KeyCode::Semicolon,
        "Quote" => KeyCode::Quote,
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

    /// Resets the tracker (e.g. when switching back to sequential/automatic mode).
    pub fn reset(&mut self) {
        self.engaged = false;
        self.active_gate = None;
    }
}

/// Manages optional `gilrs` HID state and produces merged [`CarInputs`] each frame using RBR's
/// authentic `PC_InputFilter.ini` & `input.ini` steering filter (`RBR!0x0048b310`, `0x0048af90`,
/// `0x0048a4e0`).
pub struct InputManager {
    gilrs: Option<Gilrs>,
    pub active_pad_name: Option<String>,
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
    /// Active force-feedback effect handle and update rate-limiter.
    ff_effect: Option<Effect>,
    last_ff_update: Instant,
}

impl InputManager {
    #[must_use]
    pub fn new(enable_gamepad: bool) -> Self {
        Self::new_with_game_root(enable_gamepad, None)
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
                filter,
                settings,
                bindings: ControlBindings::default(),
                kb_steer_state: 0.0,
                pad_steer_state: 0.0,
                hshifter: HShifterGateTracker::default(),
                ff_effect: None,
                last_ff_update: now,
            };
        }
        match Gilrs::new() {
            Ok(gilrs) => {
                let first_name = gilrs
                    .gamepads()
                    .find(|(_, gp)| gp.is_connected())
                    .map(|(_, gp)| gp.name().to_string());
                if let Some(name) = &first_name {
                    eprintln!("Input controller detected: {name}");
                }
                Self {
                    gilrs: Some(gilrs),
                    active_pad_name: first_name,
                    filter,
                    settings,
                    bindings: ControlBindings::default(),
                    kb_steer_state: 0.0,
                    pad_steer_state: 0.0,
                    hshifter: HShifterGateTracker::default(),
                    ff_effect: None,
                    last_ff_update: now,
                }
            }
            Err(err) => {
                eprintln!("Gamepad/wheel subsystem unavailable ({err}); using keyboard controls");
                Self {
                    gilrs: None,
                    active_pad_name: None,
                    filter,
                    settings,
                    bindings: ControlBindings::default(),
                    kb_steer_state: 0.0,
                    pad_steer_state: 0.0,
                    hshifter: HShifterGateTracker::default(),
                    ff_effect: None,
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

    /// Returns whether `code` is currently bound to `action`.
    #[must_use]
    pub fn matches_action(&self, action: BindAction, code: KeyCode) -> bool {
        parse_key_code(self.bindings.get(action)) == Some(code)
    }

    /// Drives connected force-feedback / rumble HID hardware from NGP 7.5 shaped steering FFB
    /// output (`-1.0..=1.0`) and rigid-body impact impulses (N·s). Safely no-ops when no FF-capable
    /// controller is connected.
    pub fn update_ffb(&mut self, ffb_output: f32, impact_impulse_ns: f32) {
        if self.last_ff_update.elapsed().as_millis() < 35 {
            return;
        }
        self.last_ff_update = Instant::now();

        let Some(gilrs) = self.gilrs.as_mut() else {
            return;
        };
        let Some((id, _)) = gilrs
            .gamepads()
            .find(|(_, gp)| gp.is_connected() && gp.is_ff_supported())
        else {
            self.ff_effect = None;
            return;
        };

        let rack_mag = (ffb_output.abs() * 0.85).clamp(0.0, 1.0);
        let impact_mag = (impact_impulse_ns / 8_000.0).clamp(0.0, 1.0);
        if rack_mag < 0.06 && impact_mag < 0.12 {
            if let Some(eff) = self.ff_effect.take() {
                let _ = eff.stop();
            }
            return;
        }

        let strong = ((impact_mag.max(rack_mag * 0.65)) * f32::from(u16::MAX)) as u16;
        let weak = (rack_mag * f32::from(u16::MAX)) as u16;
        let duration = Ticks::from_ms(80);
        let replay = Replay {
            play_for: duration,
            ..Replay::default()
        };
        if let Some(old) = self.ff_effect.take() {
            let _ = old.stop();
        }
        if let Ok(eff) = EffectBuilder::new()
            .add_effect(BaseEffect {
                kind: BaseEffectType::Strong { magnitude: strong },
                scheduling: replay,
                ..BaseEffect::default()
            })
            .add_effect(BaseEffect {
                kind: BaseEffectType::Weak { magnitude: weak },
                scheduling: replay,
                ..BaseEffect::default()
            })
            .repeat(Repeat::For(duration))
            .gamepads(&[id])
            .finish(gilrs)
        {
            let _ = eff.play();
            self.ff_effect = Some(eff);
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
        let mut pad_used = false;

        let dt_clamped = dt.clamp(0.0, 0.05);

        if let Some(gilrs) = self.gilrs.as_mut() {
            while let Some(ev) = gilrs.next_event() {
                match ev.event {
                    EventType::Connected => {
                        let name = gilrs.gamepad(ev.id).name().to_string();
                        eprintln!("Controller connected: {name}");
                        self.active_pad_name = Some(name);
                    }
                    EventType::Disconnected => {
                        self.active_pad_name = gilrs
                            .gamepads()
                            .find(|(_, gp)| gp.is_connected())
                            .map(|(_, gp)| gp.name().to_string());
                    }
                    EventType::ButtonPressed(btn, _) => match btn {
                        Button::RightTrigger => actions.shift_up = true,
                        Button::LeftTrigger => actions.shift_down = true,
                        Button::North => actions.cycle_cam = true,
                        Button::Select => actions.call_for_help = true,
                        Button::Start => actions.restart = true,
                        Button::West => actions.toggle_auto_shift = true,
                        _ => {}
                    },
                    _ => {}
                }
            }

            if let Some((_, gp)) = gilrs.gamepads().find(|(_, g)| g.is_connected()) {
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

                // Throttle: RightTrigger2 analog button (0..1) or RightZ axis.
                let rt_btn = gp.button_data(Button::RightTrigger2).map_or(0.0, |d| d.value());
                let rt_axis = ((gp.value(Axis::RightZ) + 1.0) * 0.5).clamp(0.0, 1.0);
                let mut rt = rt_btn.max(if gp.value(Axis::RightZ).abs() > 0.01 { rt_axis } else { 0.0 });
                if self.settings.invert_throttle && rt > 0.0 {
                    rt = 1.0 - rt;
                }
                if rt > 0.03 {
                    pad_throttle = rt.clamp(0.0, 1.0);
                    pad_used = true;
                }

                // Brake: LeftTrigger2 analog button (0..1) or LeftZ axis.
                let lt_btn = gp.button_data(Button::LeftTrigger2).map_or(0.0, |d| d.value());
                let lt_axis = ((gp.value(Axis::LeftZ) + 1.0) * 0.5).clamp(0.0, 1.0);
                let mut lt = lt_btn.max(if gp.value(Axis::LeftZ).abs() > 0.01 { lt_axis } else { 0.0 });
                if self.settings.invert_brake && lt > 0.0 {
                    lt = 1.0 - lt;
                }
                if lt > 0.03 {
                    pad_brake = lt.clamp(0.0, 1.0);
                    pad_used = true;
                }

                // Handbrake: East (B / Circle) or South (A / Cross).
                if gp.is_pressed(Button::East) || gp.is_pressed(Button::South) {
                    pad_handbrake = 1.0;
                    pad_used = true;
                }

                // Ignition starter: RightThumb click on pad/wheel.
                if gp.is_pressed(Button::RightThumb) {
                    pad_ignition = true;
                    pad_used = true;
                }

                // Optional clutch on right stick Y pull.
                let ry = gp.value(Axis::RightStickY);
                if ry < -0.15 {
                    pad_clutch = (-ry).clamp(0.0, 1.0);
                    pad_used = true;
                }
            }

            // Secondary USB H-shifter HID device detection (Logitech/Thrustmaster/Fanatec shifters
            // enumerate as a second gamepad whose held buttons correspond to gates 1..6 + Reverse).
            if !auto_shift {
                for (_, gp) in gilrs.gamepads() {
                    if !gp.is_connected() {
                        continue;
                    }
                    let name_low = gp.name().to_ascii_lowercase();
                    if name_low.contains("shifter") || name_low.contains("th8") || name_low.contains("g27") || name_low.contains("g29") || name_low.contains("g920") {
                        let gate_buttons = [
                            (Button::C, 0usize),           // Reverse
                            (Button::South, 2usize),       // 1st
                            (Button::East, 3usize),        // 2nd
                            (Button::North, 4usize),       // 3rd
                            (Button::West, 5usize),        // 4th
                            (Button::LeftTrigger, 6usize), // 5th
                            (Button::RightTrigger, 7usize),// 6th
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
        }
        if auto_shift {
            self.hshifter.reset();
        }
        let direct_gear = if auto_shift {
            None
        } else {
            self.hshifter.update(pad_hshifter_gate)
        };

        // Keyboard controls using live rebindable `ControlBindings` (`RBR!0x0055d220`),
        // retaining arrow keys as secondary defaults when bound to WASD.
        let held = |act: BindAction, fallback: KeyCode| -> bool {
            let primary = parse_key_code(self.bindings.get(act)).unwrap_or(fallback);
            keys_down.contains(&primary)
        };
        let kb_throttle = if driving_keys_active
            && (held(BindAction::Throttle, KeyCode::KeyW)
                || (self.bindings.throttle == "KeyW" && keys_down.contains(&KeyCode::ArrowUp)))
        {
            1.0
        } else {
            0.0
        };
        let kb_brake = if driving_keys_active
            && (held(BindAction::Brake, KeyCode::KeyS)
                || (self.bindings.brake == "KeyS" && keys_down.contains(&KeyCode::ArrowDown)))
        {
            1.0
        } else {
            0.0
        };
        let kb_left = driving_keys_active
            && (held(BindAction::SteerLeft, KeyCode::KeyA)
                || (self.bindings.steer_left == "KeyA" && keys_down.contains(&KeyCode::ArrowLeft)));
        let kb_right = driving_keys_active
            && (held(BindAction::SteerRight, KeyCode::KeyD)
                || (self.bindings.steer_right == "KeyD" && keys_down.contains(&KeyCode::ArrowRight)));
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
        if pad_used && pad_steer.abs() > 0.01 {
            self.kb_steer_state = 0.0;
        }
        let kb_steer = self.kb_steer_state;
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
            steer: if kb_raw.abs() > 0.01 || (!pad_used && kb_steer.abs() > 0.001) {
                kb_steer
            } else {
                pad_steer
            },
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

fn load_rbr_input_configs(game_root: Option<&Path>) -> (InputFilterConfig, InputSettings) {
    let Some(root) = game_root else {
        return (InputFilterConfig::default(), InputSettings::default());
    };
    let filter = [root.join("PC_InputFilter.ini"), root.join("PC_InputFilter.ini.bak")]
        .into_iter()
        .find_map(|p| {
            std::fs::read(&p)
                .ok()
                .map(|b| parse_input_filter_ini(&IniDoc::parse_bytes(&b)))
        })
        .unwrap_or_default();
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
}
