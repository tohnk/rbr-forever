//! Speed-adaptive rally co-driver pacenote scheduler.
//!
//! Consumes sorted [`DlsCalloutNote`] records from a stage's `.dls` driveline trigger channel and
//! a [`PaceNoteCatalog`] (`Plugins/PaceNote/`), triggering both HUD pacenote badges and ordered
//! `.ogg` voice clips dynamically ahead of the car based on current speed.

use std::path::PathBuf;

use rbr_formats::dls::DlsCalloutNote;
use rbr_formats::pacenote::{NoteDirection, NoteSeverity, PaceNoteCatalog, quantize_callout_distance};

/// Active pacenote badge state rendered by the 2D GPU HUD.
#[derive(Debug, Clone, PartialEq)]
pub struct HudPaceNote {
    pub note_id: u32,
    pub label: String,
    pub short_code: String,
    pub severity: NoteSeverity,
    pub direction: NoteDirection,
    pub note_distance_m: f32,
    pub distance_ahead_m: f32,
    pub next_gap_m: Option<u32>,
    pub age_s: f32,
}

/// Emitted when a pacenote enters the speed-adaptive co-driver callout window.
#[derive(Debug, Clone)]
pub struct PaceNoteTrigger {
    pub hud_note: HudPaceNote,
    pub voice_clips: Vec<PathBuf>,
}

/// Tracks upcoming `.dls` pacenotes along the stage driveline.
#[derive(Debug, Clone)]
pub struct PaceNoteScheduler {
    notes: Vec<DlsCalloutNote>,
    catalog: PaceNoteCatalog,
    next_idx: usize,
    active: Option<HudPaceNote>,
}

impl PaceNoteScheduler {
    #[must_use]
    pub fn new(notes: Vec<DlsCalloutNote>, catalog: PaceNoteCatalog) -> Self {
        Self {
            notes,
            catalog,
            next_idx: 0,
            active: None,
        }
    }

    #[must_use]
    pub fn note_count(&self) -> usize {
        self.notes.len()
    }

    #[must_use]
    pub fn catalog(&self) -> &PaceNoteCatalog {
        &self.catalog
    }

    /// Currently displayed HUD pacenote callout (if within active display window).
    #[must_use]
    pub fn active_note(&self) -> Option<&HudPaceNote> {
        self.active.as_ref()
    }

    /// Resets the scheduler to the start of a stage (or post-recovery driveline distance).
    pub fn seek_to_distance(&mut self, current_dist_m: f32) {
        self.next_idx = self
            .notes
            .partition_point(|n| n.distance_m < current_dist_m + 5.0);
        self.active = None;
    }

    /// Peeks the next unfired pacenote ahead of `current_dist_m` (useful for HUD preview right at
    /// the start line before the car moves).
    #[must_use]
    pub fn peek_next(&self, current_dist_m: f32) -> Option<HudPaceNote> {
        let idx = self.next_idx;
        let note = *self.notes.get(idx)?;
        let (label, short_code, severity, direction) =
            self.catalog.format_callout(note.note_id, note.flags)?;
        let next_gap_m = self.gap_to_following(idx);
        Some(HudPaceNote {
            note_id: note.note_id,
            label,
            short_code,
            severity,
            direction,
            note_distance_m: note.distance_m,
            distance_ahead_m: (note.distance_m - current_dist_m).max(0.0),
            next_gap_m: next_gap_m.and_then(quantize_callout_distance),
            age_s: 0.0,
        })
    }

    /// Advances the scheduler for the car's current driveline distance and ground speed (m/s),
    /// returning any newly triggered pacenotes (and their `.ogg` voice clip lists).
    pub fn update(
        &mut self,
        current_dist_m: f32,
        speed_mps: f32,
        dt: f32,
    ) -> Vec<PaceNoteTrigger> {
        let mut fired = Vec::new();

        // Speed-adaptive co-driver lead distance: ~42 m off the line, up to ~125 m at flat-out WRC pace.
        let lead_m = (42.0 + speed_mps.max(0.0) * 2.8).clamp(42.0, 125.0);

        // Catch up if the car somehow jumped far ahead (skip notes > 18m behind the car).
        while self.next_idx < self.notes.len()
            && self.notes[self.next_idx].distance_m < current_dist_m - 18.0
        {
            self.next_idx += 1;
        }

        while self.next_idx < self.notes.len()
            && current_dist_m + lead_m >= self.notes[self.next_idx].distance_m
        {
            let idx = self.next_idx;
            let note = self.notes[idx];
            self.next_idx += 1;

            let Some((label, short_code, severity, direction)) =
                self.catalog.format_callout(note.note_id, note.flags)
            else {
                continue;
            };

            let raw_gap = self.gap_to_following(idx);
            let voice_clips = self
                .catalog
                .sound_clips_for(note.note_id, note.flags, raw_gap);

            let hud_note = HudPaceNote {
                note_id: note.note_id,
                label,
                short_code,
                severity,
                direction,
                note_distance_m: note.distance_m,
                distance_ahead_m: (note.distance_m - current_dist_m).max(0.0),
                next_gap_m: raw_gap.and_then(quantize_callout_distance),
                age_s: 0.0,
            };
            self.active = Some(hud_note.clone());
            fired.push(PaceNoteTrigger {
                hud_note,
                voice_clips,
            });
        }

        // Update live countdown distance and expire active badge well past the corner.
        if let Some(active) = &mut self.active {
            active.age_s += dt.max(0.0);
            active.distance_ahead_m = (active.note_distance_m - current_dist_m).max(0.0);
            let passed_by_m = current_dist_m - active.note_distance_m;
            if passed_by_m > 22.0 && active.age_s > 1.2 {
                self.active = None;
            }
        }

        fired
    }

    fn gap_to_following(&self, idx: usize) -> Option<f32> {
        let cur = self.notes.get(idx)?;
        let next = self.notes.get(idx + 1)?;
        let gap = next.distance_m - cur.distance_m;
        (1.0..=550.0).contains(&gap).then_some(gap)
    }
}
