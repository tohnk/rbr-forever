//! Stage B `FidelityMode` configuration toggle.
//!
//! Stage A (`FidelityMode::AuthenticNgp75`, the default) preserves strict 1:1
//! retail RBR 1.02 SSE + NGP 7.5 rev 779 behavior, including documented retail
//! quirks cataloged in `stage-b-backlog.md`.
//!
//! Stage B (`FidelityMode::StageBEnhanced`, opt-in) enables clean, isolated
//! fixes for documented retail bugs without altering binary wire formats.

/// Rules/simulation fidelity mode persisted in `[FIDELITY] mode = ...` of `controls.ini`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum FidelityMode {
    /// Strict 1:1 faithful RBR 1.02 SSE + NGP 7.5 rev 779 behavior (Stage A default).
    #[default]
    AuthenticNgp75,
    /// Opt-in Stage B enhanced mode enabling documented retail-bug fixes (`STAGE-B-S4-1`).
    StageBEnhanced,
}

impl FidelityMode {
    /// All supported fidelity modes in UI toggle order.
    pub const ALL: [Self; 2] = [Self::AuthenticNgp75, Self::StageBEnhanced];

    /// Canonical lowercase INI token persisted under `[FIDELITY] mode = ...`.
    #[must_use]
    pub const fn ini_value(self) -> &'static str {
        match self {
            Self::AuthenticNgp75 => "authentic",
            Self::StageBEnhanced => "stage_b",
        }
    }

    /// Parses a `[FIDELITY] mode` value (case/whitespace/quote tolerant).
    #[must_use]
    pub fn from_ini_value(raw: &str) -> Option<Self> {
        match raw.trim().trim_matches('"').to_ascii_lowercase().as_str() {
            "authentic" | "authentic_ngp75" | "authenticngp75" | "stage_a" | "retail" => {
                Some(Self::AuthenticNgp75)
            }
            "stage_b" | "stage_b_enhanced" | "stagebenhanced" | "enhanced" => {
                Some(Self::StageBEnhanced)
            }
            _ => None,
        }
    }

    /// Toggles between `AuthenticNgp75` and `StageBEnhanced`.
    #[must_use]
    pub const fn toggle(self) -> Self {
        match self {
            Self::AuthenticNgp75 => Self::StageBEnhanced,
            Self::StageBEnhanced => Self::AuthenticNgp75,
        }
    }

    /// Human-readable menu value label in `[5] CONTROLS`.
    #[must_use]
    pub const fn menu_label(self) -> &'static str {
        match self {
            Self::AuthenticNgp75 => "AUTHENTIC (NGP 7.5)",
            Self::StageBEnhanced => "STAGE B ENHANCED",
        }
    }

    /// Compact menu badge label for `[5] CONTROLS`.
    #[must_use]
    pub const fn menu_badge(self) -> &'static str {
        match self {
            Self::AuthenticNgp75 => "STAGE A",
            Self::StageBEnhanced => "STAGE B",
        }
    }

    /// In-stage HUD badge text. Returns `None` in Authentic mode so Stage A renders 0 extra quads.
    #[must_use]
    pub const fn hud_badge(self) -> Option<&'static str> {
        match self {
            Self::AuthenticNgp75 => None,
            Self::StageBEnhanced => Some("STAGE B"),
        }
    }

    /// `STAGE-B-S4-1`: replaces retail `RBR!0x00576710` `f32` `addss`/`subss`
    /// crossing test with a strict monotonic one-shot charge latch.
    #[must_use]
    pub const fn fixes_outside_assistance_double_charge(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S2-1`: restores missing `is_steered` guard in retail
    /// `CWheel::UpdateKnuckleAngVelLocal` (`rbr_sse_non4gb:0x0053aef0`) so unsteered rear toe
    /// links never inject phantom steering-rate wheel gyroscopic precession torque.
    #[must_use]
    pub const fn fixes_rear_wheel_gyro_steer_rate(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S4-2`: accumulates stage race time in `f64` instead of retail's single-`f32`
    /// `CHUD+0x140` accumulator (`rbr_sse_non4gb:0x00573d90`), eliminating multi-second drift on
    /// long stages while keeping Stage A (`AuthenticNgp75`) 0-ULP faithful to retail `CHUD+0x140`.
    #[must_use]
    pub const fn uses_f64_stage_clock(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fidelity_mode_defaults_badges_and_toggle() {
        assert_eq!(FidelityMode::default(), FidelityMode::AuthenticNgp75);
        assert_eq!(FidelityMode::AuthenticNgp75.hud_badge(), None);
        assert_eq!(FidelityMode::StageBEnhanced.hud_badge(), Some("STAGE B"));
        assert!(!FidelityMode::AuthenticNgp75.fixes_outside_assistance_double_charge());
        assert!(!FidelityMode::AuthenticNgp75.fixes_rear_wheel_gyro_steer_rate());
        assert!(!FidelityMode::AuthenticNgp75.uses_f64_stage_clock());
        assert!(FidelityMode::StageBEnhanced.fixes_rear_wheel_gyro_steer_rate());
        assert!(FidelityMode::StageBEnhanced.uses_f64_stage_clock());
        assert!(FidelityMode::StageBEnhanced.fixes_outside_assistance_double_charge());
        assert_eq!(
            FidelityMode::AuthenticNgp75.toggle(),
            FidelityMode::StageBEnhanced
        );
        assert_eq!(
            FidelityMode::StageBEnhanced.toggle(),
            FidelityMode::AuthenticNgp75
        );
    }

    #[test]
    fn fidelity_mode_ini_roundtrip_and_aliases() {
        for mode in FidelityMode::ALL {
            assert_eq!(FidelityMode::from_ini_value(mode.ini_value()), Some(mode));
        }
        assert_eq!(
            FidelityMode::from_ini_value("  \"AUTHENTIC_NGP75\" "),
            Some(FidelityMode::AuthenticNgp75)
        );
        assert_eq!(
            FidelityMode::from_ini_value("Stage_B_Enhanced"),
            Some(FidelityMode::StageBEnhanced)
        );
        assert_eq!(
            FidelityMode::from_ini_value("retail"),
            Some(FidelityMode::AuthenticNgp75)
        );
        assert_eq!(
            FidelityMode::from_ini_value("enhanced"),
            Some(FidelityMode::StageBEnhanced)
        );
        assert_eq!(FidelityMode::from_ini_value("bogus"), None);
        assert_eq!(FidelityMode::from_ini_value(""), None);
    }
}
