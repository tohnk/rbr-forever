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

    /// `STAGE-B-S2-2`: propagates 64-zone bodywork deformation impulses to all outgoing graph
    /// neighbors instead of retail's C++ short-circuit `||` (`rbr_sse_non4gb:0x004edf66`).
    #[must_use]
    pub const fn fixes_deform_neighbor_propagation(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S4-3` & `STAGE-B-S4-6`: fixes Service Park `NRepair` bugs — full bodywork deform
    /// zeroing (`0x00500870`), gearbox oil restoration (`0x005005f0`), sorted radiator (`0.90`) &
    /// turbo-hosing (`[0.0, 0.02, 0.05]`) thresholds (`0x00500d60`/`0x00500cb0`), tier-4 clamp for
    /// `turbo_damage`/`turbo_oil_damage > 0.80` (`0x00500b90`), and symmetric `repair.ini`
    /// differential `pid 90/91` (`FrontDiff`/`CenterDiff`) mapping against `CDrive::CDamage`.
    #[must_use]
    pub const fn fixes_service_park_nrepair_bugs(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S4-4` & `STAGE-B-S4-6`: fixes Season/AI rating and repair bugs — `CAICar` severe
    /// damage checks (`part_damage >= 2` instead of `== 2`, `0x005cce30/60/90`), `CAIDriver`
    /// level-7 injury technique penalty (`max(1, base - 2)` instead of `base`, `0x005cd370`), and
    /// severity-first AI Service Park Pass-3 repair priority (`0x005ca649`).
    #[must_use]
    pub const fn fixes_ai_damage_and_injury_bugs(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S2-4` & `STAGE-B-S2-5`: fixes passenger proper-acceleration gravity sign
    /// (`a_world - g` instead of retail `a_world + g`, `0x0052319f`) and restores co-driver
    /// interior G-force shake (`0x00523210`, hardcoded to `car_id = 0` in retail).
    #[must_use]
    pub const fn fixes_passenger_proper_accel_and_codriver_shake(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S2-4`: pushes chase camera spheres along the exact closest-point-on-triangle
    /// separation vector (`0x004fe5e0`) instead of over-pushing along the infinite face normal on
    /// grazing triangle edges/corners.
    #[must_use]
    pub const fn fixes_chase_cam_closest_point_sphere_push(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S2-5`: applies symmetric `|lat_proj|` low-speed static-scrub relaxation instead
    /// of retail's one-sided `lat_proj > 0.0` (`rbr_sse_non4gb:0x00531e80`).
    #[must_use]
    pub const fn fixes_static_scrub_symmetry(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S4-7`: uses exact `1 / 1609.344` (`0.0006213712`) miles conversion for both
    /// Imperial remaining and driven HUD distances (`0x0055c158`/`0x0055c0f4`).
    #[must_use]
    pub const fn fixes_imperial_hud_distance(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S2-5`, `STAGE-B-S4-7`, `STAGE-B-S6-8`: fixes weather & wind bugs — `ApplyNiceWeather`
    /// snow temperature (`-10.0°C` instead of `15.0°C`, `0x004aa6ee`), dynamic Season stage
    /// precipitation evolution instead of flat `target == start` (`0x005d0640`/`0x005d0660`),
    /// `>= 24.0` wall-clock midnight wrap (`0x004a9a20`), and 3D particle wind vertical drag
    /// (`0x005d8b00`).
    #[must_use]
    pub const fn fixes_weather_and_wind_bugs(self) -> bool {
        matches!(self, Self::StageBEnhanced)
    }

    /// `STAGE-B-S6-10`: restores vanilla `map_id == 94` Tarmac fallback when no `Tracks.ini`
    /// surface override is present (`ngp_dll:0x100d12b3` vs `rbr_sse_non4gb:0x004a1330`).
    #[must_use]
    pub const fn fixes_tracks_ini_map94_tarmac(self) -> bool {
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
        let a = FidelityMode::AuthenticNgp75;
        let b = FidelityMode::StageBEnhanced;
        assert!(!a.fixes_outside_assistance_double_charge());
        assert!(!a.fixes_rear_wheel_gyro_steer_rate());
        assert!(!a.uses_f64_stage_clock());
        assert!(!a.fixes_deform_neighbor_propagation());
        assert!(!a.fixes_service_park_nrepair_bugs());
        assert!(!a.fixes_ai_damage_and_injury_bugs());
        assert!(!a.fixes_passenger_proper_accel_and_codriver_shake());
        assert!(!a.fixes_chase_cam_closest_point_sphere_push());
        assert!(!a.fixes_static_scrub_symmetry());
        assert!(!a.fixes_imperial_hud_distance());
        assert!(!a.fixes_weather_and_wind_bugs());
        assert!(!a.fixes_tracks_ini_map94_tarmac());
        assert!(b.fixes_outside_assistance_double_charge());
        assert!(b.fixes_rear_wheel_gyro_steer_rate());
        assert!(b.uses_f64_stage_clock());
        assert!(b.fixes_deform_neighbor_propagation());
        assert!(b.fixes_service_park_nrepair_bugs());
        assert!(b.fixes_ai_damage_and_injury_bugs());
        assert!(b.fixes_passenger_proper_accel_and_codriver_shake());
        assert!(b.fixes_chase_cam_closest_point_sphere_push());
        assert!(b.fixes_static_scrub_symmetry());
        assert!(b.fixes_imperial_hud_distance());
        assert!(b.fixes_weather_and_wind_bugs());
        assert!(b.fixes_tracks_ini_map94_tarmac());
        assert_eq!(a.toggle(), b);
        assert_eq!(b.toggle(), a);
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
