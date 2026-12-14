//! Speed-adaptive rally co-driver pacenote scheduler.
//!
//! Consumes sorted [`DlsCalloutNote`] records from a stage's `.dls` driveline trigger channel and
//! a [`PaceNoteCatalog`] (`Plugins/PaceNote/`), triggering both HUD pacenote badges and ordered
//! `.ogg` voice clips dynamically ahead of the car based on current speed.

use std::path::PathBuf;

use rbr_formats::dls::{DlsCalloutNote, DlsControlNote};
use rbr_formats::pacenote::{
    NoteDirection, NoteSeverity, PaceNoteCatalog, PaceNoteLinkHint, flags as pacenote_flags,
};

/// `PaceNote.dll` dynamic callout control IDs (`PaceNote.dll!0x10036736..0x10036fe5`).
pub const CALLOUT_ADJUST_NOTE_ID: u32 = 0x0fea;
pub const EMPTY_CALL_NOTE_ID: u32 = 0x0feb;
pub const CALLOUT_TIME_NOTE_ID: u32 = 0x0ff5;
pub const CALLOUT_DISTANCE_NOTE_ID: u32 = 0x0ff6;

/// Retail `.dls` `DISTANCE_CALL` marker ID (`0x0d = 13`): carries explicit straight distance call
/// permission for the preceding note (`RBR!0x00476bf0` `E12_SeekD`) and clears pending `AND` links
/// (`RBR!0x004b663f`).
pub const DISTANCE_CALL_NOTE_ID: u32 = 13;

/// Default retail co-driver callout lead time in seconds (`RBR!0x004783b0`, `DAT_01660b74 = 4.0`).
pub const DEFAULT_CALLOUT_LEAD_S: f32 = 4.0;

/// Retail `CPaceNoteHandler` `NO_INTO` next-note IDs that suppress trailing `INTO`/`ONTO` (`0x004b6650`).
const NO_INTO_NEXT_NOTE_IDS: [u32; 8] = [16, 19, 20, 22, 28, 29, 30, 31];

/// Short connector callout between consecutive pacenotes (`<= 10 m` snapped = `INTO`/`ONTO`, `15 m` snapped = pending `AND`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PaceNoteLink {
    Into,
    Onto,
    And,
}

/// Active pacenote badge state rendered by the 2D GPU HUD.
#[derive(Debug, Clone, PartialEq)]
pub struct HudPaceNote {
    pub note_id: u32,
    pub flags: u32,
    pub label: String,
    pub short_code: String,
    pub severity: NoteSeverity,
    pub direction: NoteDirection,
    pub note_distance_m: f32,
    pub distance_ahead_m: f32,
    pub next_gap_m: Option<u32>,
    pub next_link: Option<PaceNoteLink>,
    pub age_s: f32,
}

/// Upcoming 3D in-world pacenote billboard entry returned by [`PaceNoteScheduler::upcoming_3d_notes`]
/// (`RBR!0x00576680`, up to 4 upcoming visible notes along the stage driveline).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Upcoming3dPacenote {
    /// Stable per-note key for the 8-slot smooth-settle ring buffer (`0x00574440`).
    pub stable_key: u64,
    pub note_id: u32,
    pub distance_m: f32,
    pub severity: NoteSeverity,
    pub direction: NoteDirection,
}

/// Lightweight cursor snapshot of [`PaceNoteScheduler`] for Quick Rewind / Practice Checkpoints
/// (avoids cloning the entire stage pacenote vector on every 5 Hz snapshot).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PaceNoteCursorSnapshot {
    pub next_idx: usize,
    pub prev_dist_m: Option<f32>,
    pub active: Option<HudPaceNote>,
    pub notes_fingerprint: u64,
    /// Sparse per-note firing distances (`(note_index, car_dist_when_fired_m)`) so reverse
    /// re-arming after Quick Rewind / Checkpoint Recall matches the original run identically.
    pub fired_at_dist_m: Vec<(u32, f32)>,
    /// Retail `CPaceNoteHandler+0x54` pending `AND` link prefixed onto the next spoken note.
    pub pending_and: bool,
    /// Active `PaceNote.dll` control-note cursor & dynamic lead overrides (`D1-1`).
    pub next_control_idx: usize,
    pub active_callout_time_s: f32,
    pub active_callout_time_sticky: bool,
    pub active_callout_distance_m: f32,
    pub active_callout_distance_sticky: bool,
    pub active_callout_adjust_a: f32,
    pub active_callout_adjust_sticky: bool,
}

fn compute_next_link(
    catalog: &PaceNoteCatalog,
    note_id: u32,
    flags: u32,
    raw_gap: Option<f32>,
    next_note_id: Option<u32>,
    next_link_hint: PaceNoteLinkHint,
) -> Option<PaceNoteLink> {
    let dist = raw_gap?;
    if (flags & pacenote_flags::STICKY) != 0 || next_link_hint == PaceNoteLinkHint::Suppress {
        return None;
    }
    // `PaceNote.dll!0x10042070` (`A1-O1-8` / `A4-O1-5`): quantize via the catalog's range map
    // (which applies `floor()` first and honors custom `< 30 m` `range_buckets`).
    let snapped = catalog.quantize_distance_m(dist)?;
    if snapped <= 10 {
        if note_id == 22 || next_note_id.is_some_and(|nid| NO_INTO_NEXT_NOTE_IDS.contains(&nid)) {
            return None;
        }
        Some(match next_link_hint {
            PaceNoteLinkHint::Onto => PaceNoteLink::Onto,
            PaceNoteLinkHint::Into => PaceNoteLink::Into,
            PaceNoteLinkHint::Default => {
                // `PaceNote.dll!0x100351a2..0x10035220` (`D1-3`): `link=` comes from the NEXT note
                // (`%edi`), defaulting `BRIDGE (27)` to `ONTO`.
                if next_note_id == Some(27) {
                    PaceNoteLink::Onto
                } else {
                    PaceNoteLink::Into
                }
            }
            PaceNoteLinkHint::Suppress => return None,
        })
    } else if snapped < 30 {
        Some(PaceNoteLink::And)
    } else {
        None
    }
}

fn compute_next_gap_m(
    catalog: &PaceNoteCatalog,
    flags: u32,
    explicit_distance_m: Option<f32>,
) -> Option<u32> {
    if (flags & pacenote_flags::NO_LINK) != 0 {
        return None;
    }
    explicit_distance_m
        .and_then(|m| catalog.quantize_distance_m(m))
        .filter(|&b| b >= 30)
}

fn sanitize_and_sort_control_notes(mut notes: Vec<DlsControlNote>) -> Vec<DlsControlNote> {
    notes.retain(|n| n.distance_m.is_finite() && n.value.is_finite());
    for n in &mut notes {
        n.flags = pacenote_flags::sanitize_callout_flags(n.flags);
        n.distance_m = n.distance_m.max(0.0);
    }
    notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
    notes
}

fn sanitize_and_sort_notes(mut notes: Vec<DlsCalloutNote>) -> Vec<DlsCalloutNote> {
    notes.retain(|n| n.distance_m.is_finite());
    for n in &mut notes {
        n.flags = pacenote_flags::sanitize_callout_flags(n.flags);
        n.distance_m = n.distance_m.max(0.0);
    }
    notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
    notes
}

/// Emitted when a pacenote enters the speed-adaptive co-driver callout window.
#[derive(Debug, Clone)]
pub struct PaceNoteTrigger {
    pub hud_note: HudPaceNote,
    pub voice_clips: Vec<PathBuf>,
}

/// Tracks upcoming `.dls` pacenotes along the stage driveline (`RBR!0x004783b0`).
#[derive(Debug, Clone)]
pub struct PaceNoteScheduler {
    default_notes: Vec<DlsCalloutNote>,
    notes: Vec<DlsCalloutNote>,
    /// Car driveline distance at which each note was fired (`None` if unfired/re-armed).
    fired_at_dist_m: Vec<Option<f32>>,
    catalog: PaceNoteCatalog,
    /// Co-driver callout lead time in seconds (`RBR!0x004783b0` `DAT_01660b74`, default `4.0 s`).
    callout_lead_s: f32,
    next_idx: usize,
    prev_dist_m: Option<f32>,
    active: Option<HudPaceNote>,
    /// Retail `CPaceNoteHandler+0x54` pending `AND` link prefixed onto the next spoken note.
    pending_and: bool,
    /// Optional `PaceNote.dll` dynamic callout control notes (`0x0fea`, `0x0feb`, `0x0ff5`, `0x0ff6`).
    control_notes: Vec<DlsControlNote>,
    next_control_idx: usize,
    active_callout_time_s: f32,
    active_callout_time_sticky: bool,
    active_callout_distance_m: f32,
    active_callout_distance_sticky: bool,
    active_callout_adjust_a: f32,
    active_callout_adjust_sticky: bool,
}

impl PaceNoteScheduler {
    #[must_use]
    pub fn new(notes: Vec<DlsCalloutNote>, catalog: PaceNoteCatalog) -> Self {
        let sorted = sanitize_and_sort_notes(notes);
        Self::new_with_defaults(sorted.clone(), sorted, catalog)
    }

    /// Constructs a scheduler retaining the immutable stage-default note list alongside an active
    /// (possibly user-overridden) note list.
    #[must_use]
    pub fn new_with_defaults(
        default_notes: Vec<DlsCalloutNote>,
        active_notes: Vec<DlsCalloutNote>,
        catalog: PaceNoteCatalog,
    ) -> Self {
        let default_notes = sanitize_and_sort_notes(default_notes);
        let notes = sanitize_and_sort_notes(active_notes);
        let fired_at_dist_m = vec![None; notes.len()];
        Self {
            default_notes,
            notes,
            fired_at_dist_m,
            catalog,
            callout_lead_s: DEFAULT_CALLOUT_LEAD_S,
            next_idx: 0,
            prev_dist_m: None,
            active: None,
            pending_and: false,
            control_notes: Vec::new(),
            next_control_idx: 0,
            active_callout_time_s: 0.0,
            active_callout_time_sticky: false,
            active_callout_distance_m: 0.0,
            active_callout_distance_sticky: false,
            active_callout_adjust_a: 0.0,
            active_callout_adjust_sticky: false,
        }
    }

    /// Returns `true` if `note_id` has a retail 3D in-world pacenote billboard style
    /// (`RBR!0x005721c0` 33-entry table: `0..=12`, `14`, `16..=20`, `25..=28`, `32`).
    #[must_use]
    pub const fn is_3d_visual_pacenote_id(note_id: u32) -> bool {
        matches!(note_id, 0..=12 | 14 | 16..=20 | 25..=28 | 32)
    }

    /// Returns up to `max_count` (typically `4`, `RBR!0x00576680`) upcoming visible 3D pacenotes
    /// at or ahead of `car_dist_m`, filtering strictly to retail 3D-visual IDs (`0x005721c0`)
    /// so non-visual / control notes never consume the 4-slot cap.
    ///
    /// Provenance: rbr_sse_non4gb:0x00576680, rbr_sse_non4gb:0x00574440, rbr_sse_non4gb:0x005721c0
    #[must_use]
    pub fn upcoming_3d_notes(&self, car_dist_m: f32, max_count: usize) -> Vec<Upcoming3dPacenote> {
        if max_count == 0 || !car_dist_m.is_finite() {
            return Vec::new();
        }
        let start = self.notes.partition_point(|n| n.distance_m < car_dist_m);
        let mut out = Vec::with_capacity(max_count.min(4));
        for (idx, note) in self.notes.iter().enumerate().skip(start) {
            if out.len() >= max_count {
                break;
            }
            if !Self::is_3d_visual_pacenote_id(note.note_id) {
                continue;
            }
            let (severity, direction) = self
                .catalog
                .get(note.note_id)
                .map_or((NoteSeverity::Hazard, NoteDirection::None), |d| {
                    (d.severity, d.direction)
                });
            let stable_key = ((idx as u64) << 32)
                | (u64::from(note.note_id) << 16)
                | (note.distance_m.to_bits() as u64 & 0xFFFF);
            out.push(Upcoming3dPacenote {
                stable_key,
                note_id: note.note_id,
                distance_m: note.distance_m,
                severity,
                direction,
            });
        }
        out
    }

    /// Returns the attached `PaceNote.dll` dynamic callout control notes.
    #[must_use]
    pub fn control_notes(&self) -> &[DlsControlNote] {
        &self.control_notes
    }

    /// Attaches `PaceNote.dll` dynamic callout control notes (`0x0fea CALLOUT_ADJUST`,
    /// `0x0feb EMPTY_CALL`, `0x0ff5 CALLOUT_TIME`, `0x0ff6 CALLOUT_DISTANCE`) parsed from `.dls`,
    /// BTB `pacenotes.ini`, or stage override INIs (`D1-1`).
    pub fn set_control_notes(&mut self, control_notes: Vec<DlsControlNote>) {
        self.control_notes = sanitize_and_sort_control_notes(control_notes);
        let cutoff = self.prev_dist_m.unwrap_or(0.0);
        self.recompute_sticky_controls_up_to(cutoff);
    }

    fn reset_active_controls(&mut self) {
        self.active_callout_time_s = 0.0;
        self.active_callout_time_sticky = false;
        self.active_callout_distance_m = 0.0;
        self.active_callout_distance_sticky = false;
        self.active_callout_adjust_a = 0.0;
        self.active_callout_adjust_sticky = false;
    }

    fn clear_non_sticky_controls(&mut self) {
        if !self.active_callout_time_sticky {
            self.active_callout_time_s = 0.0;
        }
        if !self.active_callout_distance_sticky {
            self.active_callout_distance_m = 0.0;
        }
        if !self.active_callout_adjust_sticky {
            self.active_callout_adjust_a = 0.0;
        }
    }

    fn apply_control_note(&mut self, cn: DlsControlNote) {
        let sticky = (cn.flags & pacenote_flags::STICKY) != 0;
        match cn.note_id {
            CALLOUT_ADJUST_NOTE_ID => {
                self.active_callout_adjust_a = cn.value;
                self.active_callout_adjust_sticky = sticky;
            }
            CALLOUT_TIME_NOTE_ID => {
                self.active_callout_time_s = cn.value;
                self.active_callout_time_sticky = sticky;
            }
            CALLOUT_DISTANCE_NOTE_ID => {
                self.active_callout_distance_m = cn.value;
                self.active_callout_distance_sticky = sticky;
            }
            EMPTY_CALL_NOTE_ID => {
                self.pending_and = false;
                self.clear_non_sticky_controls();
            }
            _ => {}
        }
    }

    /// Replays all sticky control notes at `distance_m <= cutoff_dist_m` and sets `next_control_idx`
    /// to the first control note strictly after `cutoff_dist_m`.
    fn recompute_sticky_controls_up_to(&mut self, cutoff_dist_m: f32) {
        self.reset_active_controls();
        let mut idx = 0usize;
        while idx < self.control_notes.len() && self.control_notes[idx].distance_m <= cutoff_dist_m {
            let cn = self.control_notes[idx];
            if (cn.flags & pacenote_flags::STICKY) != 0 {
                self.apply_control_note(cn);
            }
            idx += 1;
        }
        self.next_control_idx = idx;
    }

    /// Exact `PaceNote.dll!0x10033535..0x10033598` lead distance formula (`D1-1`):
    /// `max(0.0, (base_lead_s + callout_time_s) * v + (|a| >= 0.01 ? 0.5 * v^2 / a : 0.0) + callout_distance_m)`.
    #[must_use]
    fn current_effective_lead_m(&self, speed_mps: f32) -> f32 {
        let v = speed_mps.max(0.0);
        let brake_m = if self.active_callout_adjust_a.abs() >= 0.01 {
            0.5 * v * v / self.active_callout_adjust_a
        } else {
            0.0
        };
        ((self.callout_lead_s + self.active_callout_time_s) * v
            + brake_m
            + self.active_callout_distance_m)
            .max(0.0)
    }

    fn note_is_link_suppressed(&self, note_id: u32) -> bool {
        self.catalog
            .get(note_id)
            .is_some_and(|d| d.link_hint == PaceNoteLinkHint::Suppress)
    }

    fn resolve_next_link_and_gap(
        &self,
        note: DlsCalloutNote,
        following: Option<(f32, u32)>,
        explicit_dist: Option<(f32, u32)>,
    ) -> (Option<u32>, Option<PaceNoteLink>) {
        // Exact `PaceNote.dll!0x10033977 -> 0x100348b0 -> 0x10033e8e -> 0x100351a2` (`D1-R1`):
        // `link=` suppresses *incoming* link targeting (`%edi`, checked in `explicit_distance_call_after`
        // & `gap_to_following`), NEVER outgoing links/distances from the current note (`KEEP LEFT`,
        // `KEEP RIGHT`, `KEEP MIDDLE`, etc. emit their authored `DISTANCE_CALL` and short links).
        // Only `FINISH (22)` suppresses trailing links/distances.
        if note.note_id == 22 {
            return (None, None);
        }
        let target_note_id = explicit_dist
            .map(|(_, nid)| nid)
            .or_else(|| following.map(|(_, nid)| nid));
        let next_link_hint = target_note_id.map_or(PaceNoteLinkHint::Default, |nid| {
            self.catalog.get(nid).map_or(
                if nid == 27 {
                    PaceNoteLinkHint::Onto
                } else {
                    PaceNoteLinkHint::Default
                },
                |d| d.link_hint,
            )
        });
        let gap_for_link = explicit_dist
            .map(|(g, _)| g)
            .or_else(|| following.map(|(g, _)| g));
        let next_link = compute_next_link(
            &self.catalog,
            note.note_id,
            note.flags,
            gap_for_link,
            target_note_id,
            next_link_hint,
        );
        let next_gap_m = compute_next_gap_m(&self.catalog, note.flags, explicit_dist.map(|(g, _)| g));
        (next_gap_m, next_link)
    }

    /// Adjusts the co-driver callout lead time (`0.05..=8.0 s`, matching `RBR!0x0056d968` /
    /// `0x00596868` `DAT_01660b74` UI slider bounds: min `0.05 s`, max `8.0 s`, step `0.5 s`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0056d968, rbr_sse_non4gb:0x004783b0
    pub fn set_callout_lead_s(&mut self, lead_s: f32) {
        if lead_s.is_finite() {
            self.callout_lead_s = lead_s.clamp(0.05, 8.0);
        }
    }

    /// Active co-driver callout lead time in seconds (`RBR!0x004783b0`).
    #[must_use]
    pub const fn callout_lead_s(&self) -> f32 {
        self.callout_lead_s
    }

    /// Hot-swaps the active RSF voice pack & pacenote style catalog mid-stage, clearing any
    /// old-style HUD callout so the next callout reflects the active style immediately.
    pub fn set_catalog(&mut self, catalog: PaceNoteCatalog) {
        self.catalog = catalog;
        self.active = None;
    }

    #[must_use]
    pub fn note_count(&self) -> usize {
        self.notes.len()
    }

    #[must_use]
    pub fn notes(&self) -> &[DlsCalloutNote] {
        &self.notes
    }

    #[must_use]
    pub fn default_notes(&self) -> &[DlsCalloutNote] {
        &self.default_notes
    }

    /// Returns `true` when the active pacenote list differs from the stage's original `.dls`/BTB
    /// default pacenotes.
    #[must_use]
    pub fn is_modified_from_default(&self) -> bool {
        if self.notes.len() != self.default_notes.len() {
            return true;
        }
        self.notes.iter().zip(self.default_notes.iter()).any(|(a, b)| {
            a.note_id != b.note_id
                || a.flags != b.flags
                || (a.distance_m - b.distance_m).abs() >= 1e-3
        })
    }

    /// Inserts a new pacenote stably sorted by distance, resyncing cursor state at
    /// `current_dist_m`, and returns the inserted index.
    pub fn insert_note(&mut self, mut note: DlsCalloutNote, current_dist_m: f32) -> usize {
        let fallback_dist = if current_dist_m.is_finite() {
            current_dist_m.max(0.0)
        } else {
            0.0
        };
        note.distance_m = if note.distance_m.is_finite() {
            note.distance_m.max(0.0)
        } else {
            fallback_dist
        };
        note.flags = pacenote_flags::sanitize_callout_flags(note.flags);
        let idx = self.notes.partition_point(|n| n.distance_m <= note.distance_m);
        self.notes.insert(idx, note);
        self.fired_at_dist_m.resize(self.notes.len(), None);
        self.seek_to_distance(current_dist_m);
        idx
    }

    /// Updates an existing pacenote at `idx` (re-sorting if its distance changed), resyncing
    /// cursor state at `current_dist_m`, and returns its new sorted index.
    pub fn update_note(
        &mut self,
        idx: usize,
        note: DlsCalloutNote,
        current_dist_m: f32,
    ) -> Option<usize> {
        if idx >= self.notes.len() {
            return None;
        }
        self.notes.remove(idx);
        let new_idx = self.insert_note(note, current_dist_m);
        Some(new_idx)
    }

    /// Removes the pacenote at `idx`, resyncing cursor state at `current_dist_m`, and returns the
    /// removed note.
    pub fn remove_note(&mut self, idx: usize, current_dist_m: f32) -> Option<DlsCalloutNote> {
        if idx >= self.notes.len() {
            return None;
        }
        let removed = self.notes.remove(idx);
        self.fired_at_dist_m.resize(self.notes.len(), None);
        self.seek_to_distance(current_dist_m);
        Some(removed)
    }

    /// Replaces the active pacenote list while preserving [`Self::default_notes`] untouched, and
    /// resyncs cursor state at `current_dist_m`.
    pub fn replace_notes(&mut self, notes: Vec<DlsCalloutNote>, current_dist_m: f32) {
        self.notes = sanitize_and_sort_notes(notes);
        self.fired_at_dist_m = vec![None; self.notes.len()];
        self.seek_to_distance(current_dist_m);
    }

    /// Restores the active pacenote list back to [`Self::default_notes`] and resyncs at
    /// `current_dist_m`.
    pub fn reset_to_defaults(&mut self, current_dist_m: f32) {
        let defaults = self.default_notes.clone();
        self.replace_notes(defaults, current_dist_m);
    }

    /// Pure in-memory (zero disk I/O) HUD formatting of the pacenote at `idx` for 60 FPS editor
    /// list rendering, falling back to `CUSTOM #<id>` for unknown custom note IDs.
    #[must_use]
    pub fn format_editor_note_at(&self, idx: usize, current_dist_m: f32) -> Option<HudPaceNote> {
        let &note = self.notes.get(idx)?;
        let following = self.gap_to_following(idx);
        let explicit_dist = self.explicit_distance_call_after(idx);
        let (label, short_code, severity, direction) = if note.note_id == DISTANCE_CALL_NOTE_ID {
            (
                "DISTANCE CALL".to_string(),
                "DIST".to_string(),
                NoteSeverity::Info,
                NoteDirection::None,
            )
        } else {
            self.catalog
                .format_callout(note.note_id, note.flags)
                .unwrap_or_else(|| {
                    (
                        format!("CUSTOM #{}", note.note_id),
                        format!("#{}", note.note_id),
                        NoteSeverity::Info,
                        NoteDirection::None,
                    )
                })
        };
        let (next_gap_m, next_link) = self.resolve_next_link_and_gap(note, following, explicit_dist);
        Some(HudPaceNote {
            note_id: note.note_id,
            flags: note.flags,
            label,
            short_code,
            severity,
            direction,
            note_distance_m: note.distance_m,
            distance_ahead_m: (note.distance_m - current_dist_m).max(0.0),
            next_gap_m,
            next_link,
            age_s: 0.0,
        })
    }

    /// Builds an on-demand audio/HUD audition trigger for the note at `idx` (resolves `.ogg` clips
    /// from the active voice pack, including modifier & link/distance clips).
    #[must_use]
    pub fn preview_trigger_for_index(
        &self,
        idx: usize,
        current_dist_m: f32,
    ) -> Option<PaceNoteTrigger> {
        let &note = self.notes.get(idx)?;
        let following = self.gap_to_following(idx);
        let explicit_dist = self.explicit_distance_call_after(idx);
        self.preview_trigger_for_note_ext(note, following, explicit_dist, current_dist_m)
    }

    /// Builds an on-demand audio/HUD audition trigger for an arbitrary [`DlsCalloutNote`].
    #[must_use]
    pub fn preview_trigger_for_note(
        &self,
        note: DlsCalloutNote,
        raw_gap_m: Option<f32>,
        current_dist_m: f32,
    ) -> Option<PaceNoteTrigger> {
        self.preview_trigger_for_note_ext(
            note,
            raw_gap_m.map(|g| (g, 0)),
            raw_gap_m.map(|g| (g, 0)),
            current_dist_m,
        )
    }

    fn preview_trigger_for_note_ext(
        &self,
        note: DlsCalloutNote,
        following: Option<(f32, u32)>,
        explicit_dist_m: Option<(f32, u32)>,
        current_dist_m: f32,
    ) -> Option<PaceNoteTrigger> {
        let clean_flags = pacenote_flags::sanitize_callout_flags(note.flags);
        let (label, short_code, severity, direction) = self
            .catalog
            .format_callout(note.note_id, clean_flags)
            .unwrap_or_else(|| {
                (
                    format!("CUSTOM #{}", note.note_id),
                    format!("#{}", note.note_id),
                    NoteSeverity::Info,
                    NoteDirection::None,
                )
            });
        let clean_note = DlsCalloutNote {
            flags: clean_flags,
            ..note
        };
        let (next_gap_m, next_link) =
            self.resolve_next_link_and_gap(clean_note, following, explicit_dist_m);
        let trailing_clip = match next_link {
            Some(PaceNoteLink::Into) => Some("into.ogg"),
            Some(PaceNoteLink::Onto) => Some("onto.ogg"),
            _ => None,
        };
        let voice_clips = self.catalog.sound_clips_for_retail(
            note.note_id,
            clean_flags,
            false,
            trailing_clip,
            next_gap_m.map(|g| g as f32),
        );
        Some(PaceNoteTrigger {
            hud_note: HudPaceNote {
                note_id: note.note_id,
                flags: clean_flags,
                label,
                short_code,
                severity,
                direction,
                note_distance_m: note.distance_m,
                distance_ahead_m: (note.distance_m - current_dist_m).max(0.0),
                next_gap_m,
                next_link,
                age_s: 0.0,
            },
            voice_clips,
        })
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

    /// Lightweight fingerprint of the current sorted pacenote list so practice snapshot restores
    /// automatically detect Pacenote Editor mutations (note ID, flags, or distance) and fall back
    /// to [`Self::resync_for_practice`].
    #[must_use]
    pub fn notes_fingerprint(&self) -> u64 {
        const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;
        let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ (self.notes.len() as u64);
        h = h.wrapping_mul(FNV_PRIME);
        for n in &self.notes {
            h ^= u64::from(n.note_id);
            h = h.wrapping_mul(FNV_PRIME);
            h ^= u64::from(n.flags);
            h = h.wrapping_mul(FNV_PRIME);
            h ^= u64::from(n.distance_m.to_bits());
            h = h.wrapping_mul(FNV_PRIME);
        }
        h
    }

    /// Captures the scheduler cursor without cloning the `notes` vector.
    #[must_use]
    pub fn capture_cursor(&self) -> PaceNoteCursorSnapshot {
        let fired_at_dist_m = self
            .fired_at_dist_m
            .iter()
            .enumerate()
            .filter_map(|(i, d)| d.map(|dist| (i as u32, dist)))
            .collect();
        PaceNoteCursorSnapshot {
            next_idx: self.next_idx,
            prev_dist_m: self.prev_dist_m,
            active: self.active.clone(),
            notes_fingerprint: self.notes_fingerprint(),
            fired_at_dist_m,
            pending_and: self.pending_and,
            next_control_idx: self.next_control_idx,
            active_callout_time_s: self.active_callout_time_s,
            active_callout_time_sticky: self.active_callout_time_sticky,
            active_callout_distance_m: self.active_callout_distance_m,
            active_callout_distance_sticky: self.active_callout_distance_sticky,
            active_callout_adjust_a: self.active_callout_adjust_a,
            active_callout_adjust_sticky: self.active_callout_adjust_sticky,
        }
    }

    /// Restores a previously captured cursor cleanly with zero audio burst and exact reverse
    /// re-arming thresholds. If the note list was edited in Pacenote Editor since capture
    /// (`notes_fingerprint` mismatch), falls back cleanly to [`Self::resync_for_practice`].
    pub fn restore_cursor(
        &mut self,
        snap: &PaceNoteCursorSnapshot,
        current_dist_m: f32,
        speed_mps: f32,
    ) {
        if snap.notes_fingerprint != self.notes_fingerprint() || snap.next_idx > self.notes.len() {
            self.resync_for_practice(current_dist_m, speed_mps);
            return;
        }
        let dist = if current_dist_m.is_finite() {
            current_dist_m
        } else {
            0.0
        };
        self.next_idx = snap.next_idx;
        self.prev_dist_m = snap.prev_dist_m.or(Some(dist));
        self.active = snap.active.clone();
        self.pending_and = snap.pending_and;
        self.next_control_idx = snap.next_control_idx.min(self.control_notes.len());
        self.active_callout_time_s = snap.active_callout_time_s;
        self.active_callout_time_sticky = snap.active_callout_time_sticky;
        self.active_callout_distance_m = snap.active_callout_distance_m;
        self.active_callout_distance_sticky = snap.active_callout_distance_sticky;
        self.active_callout_adjust_a = snap.active_callout_adjust_a;
        self.active_callout_adjust_sticky = snap.active_callout_adjust_sticky;
        self.fired_at_dist_m.clear();
        self.fired_at_dist_m.resize(self.notes.len(), None);
        for &(idx, fired_dist) in &snap.fired_at_dist_m {
            if let Some(slot) = self.fired_at_dist_m.get_mut(idx as usize) {
                *slot = Some(fired_dist);
            }
        }
    }

    /// Resynchronizes the scheduler after an Instant Sector Jump (or Pacenote Editor invalidation)
    /// so notes already inside the `[dist + 5 m, dist + lead_m]` lead window do NOT burst-fire all
    /// at once in audio, while the imminent corner is displayed on the HUD and all notes beyond
    /// `dist + lead_m` call normally.
    pub fn resync_for_practice(&mut self, current_dist_m: f32, speed_mps: f32) {
        let dist = if current_dist_m.is_finite() {
            current_dist_m
        } else {
            0.0
        };
        let speed = if speed_mps.is_finite() {
            speed_mps.max(0.0)
        } else {
            0.0
        };
        // Replay sticky control notes up to `dist` and across the resulting lookahead window (`D1-1`).
        self.recompute_sticky_controls_up_to(dist);
        while self.next_control_idx < self.control_notes.len() {
            let lead_now = self.current_effective_lead_m(speed);
            let cn = self.control_notes[self.next_control_idx];
            if cn.distance_m > dist + lead_now {
                break;
            }
            if (cn.flags & pacenote_flags::STICKY) != 0 {
                self.apply_control_note(cn);
            }
            self.next_control_idx += 1;
        }
        let lead_m = self.current_effective_lead_m(speed);
        let first_idx = self.notes.partition_point(|n| n.distance_m < dist + 5.0);
        let after_lead = self
            .notes
            .partition_point(|n| n.distance_m <= dist + lead_m);

        self.fired_at_dist_m.resize(self.notes.len(), None);
        for (i, slot) in self.fired_at_dist_m.iter_mut().enumerate() {
            if i < after_lead {
                let d = self.notes[i].distance_m;
                *slot = Some((d - lead_m).min(dist));
            } else {
                *slot = None;
            }
        }
        self.next_idx = after_lead;
        self.prev_dist_m = Some(dist);
        self.pending_and = false;

        // Display the first imminent formattable note inside the lead window on the HUD without
        // queuing a multi-note audio burst (skipping audio-only spoken link/modifier system IDs
        // `{0x0ff2..=0x0ff4, 0x0ff8..=0x0ffd}` per `A1-R2-1`, keeping `0x0fed` `CAUTION_WATER`).
        self.active = None;
        for idx in first_idx..after_lead {
            let note = self.notes[idx];
            if note.note_id == DISTANCE_CALL_NOTE_ID
                || note.note_id == EMPTY_CALL_NOTE_ID
                || is_audio_only_spoken_system_id(note.note_id)
            {
                continue;
            }
            if let Some((label, short_code, severity, direction)) =
                self.catalog.format_callout(note.note_id, note.flags)
            {
                let following = self.gap_to_following(idx);
                let explicit_dist = self.explicit_distance_call_after(idx);
                let (next_gap_m, next_link) =
                    self.resolve_next_link_and_gap(note, following, explicit_dist);
                self.active = Some(HudPaceNote {
                    note_id: note.note_id,
                    flags: note.flags,
                    label,
                    short_code,
                    severity,
                    direction,
                    note_distance_m: note.distance_m,
                    distance_ahead_m: (note.distance_m - dist).max(0.0),
                    next_gap_m,
                    next_link,
                    age_s: 0.0,
                });
                break;
            }
        }
    }

    /// Resets the scheduler to the start of a stage (or post-recovery driveline distance).
    pub fn seek_to_distance(&mut self, current_dist_m: f32) {
        let dist = if current_dist_m.is_finite() {
            current_dist_m
        } else {
            0.0
        };
        self.next_idx = self
            .notes
            .partition_point(|n| n.distance_m < dist + 5.0);
        self.fired_at_dist_m.fill(None);
        self.prev_dist_m = Some(dist);
        self.active = None;
        self.pending_and = false;
        self.recompute_sticky_controls_up_to(dist);
    }

    /// Peeks the next unfired pacenote ahead of `current_dist_m` (useful for HUD preview right at
    /// the start line before the car moves).
    #[must_use]
    pub fn peek_next(&self, current_dist_m: f32) -> Option<HudPaceNote> {
        let mut idx = self.next_idx;
        while let Some(&note) = self.notes.get(idx) {
            if note.note_id != DISTANCE_CALL_NOTE_ID
                && note.note_id != EMPTY_CALL_NOTE_ID
                && !is_audio_only_spoken_system_id(note.note_id)
                && let Some((label, short_code, severity, direction)) =
                    self.catalog.format_callout(note.note_id, note.flags)
            {
                let following = self.gap_to_following(idx);
                let explicit_dist = self.explicit_distance_call_after(idx);
                let (next_gap_m, next_link) =
                    self.resolve_next_link_and_gap(note, following, explicit_dist);
                return Some(HudPaceNote {
                    note_id: note.note_id,
                    flags: note.flags,
                    label,
                    short_code,
                    severity,
                    direction,
                    note_distance_m: note.distance_m,
                    distance_ahead_m: (note.distance_m - current_dist_m).max(0.0),
                    next_gap_m,
                    next_link,
                    age_s: 0.0,
                });
            }
            idx += 1;
        }
        None
    }

    /// Advances the scheduler for the car's current driveline distance and driveline-tangent speed
    /// (`dot150`, m/s), returning any newly triggered pacenotes (and their `.ogg` voice clip lists).
    ///
    /// Provenance: rbr_sse_non4gb:0x004783b0, rbr_sse_non4gb:0x00476bf0, rbr_sse_non4gb:0x004b5760, rbr_sse_non4gb:0x004b663f
    pub fn update(
        &mut self,
        current_dist_m: f32,
        speed_mps: f32,
        dt: f32,
    ) -> Vec<PaceNoteTrigger> {
        let mut fired = Vec::new();
        if !current_dist_m.is_finite() {
            return fired;
        }
        let speed_mps = if speed_mps.is_finite() { speed_mps } else { 0.0 };
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };

        // Retail `RBR!0x004783b0` (`0x0047883a`) + `PaceNote.dll!0x10033535..0x10033598`: speed-proportional
        // lookahead modulated by active dynamic control notes (`0x0fea`/`0x0ff5`/`0x0ff6`).
        let initial_lead_m = self.current_effective_lead_m(speed_mps);

        // Re-arm visited notes ONLY when the car physically moves backwards along the driveline
        // AND retreats well behind both where the note was called and its lead trigger point
        // (`ReadMe.PaceNote.txt`). Braking while moving forward shrinks `lead_m` without reversing
        // and must NEVER re-arm an already-called corner.
        let moving_backward = self
            .prev_dist_m
            .is_some_and(|prev| current_dist_m < prev);
        if moving_backward {
            let mut rewound = false;
            while self.next_idx > 0 {
                let prev_i = self.next_idx - 1;
                let note_dist = self.notes[prev_i].distance_m;
                let rearm_below = self.fired_at_dist_m[prev_i]
                    .map_or(note_dist - (initial_lead_m + 18.0), |fired_d| {
                        (fired_d - 18.0).min(note_dist - (initial_lead_m + 18.0))
                    });
                if current_dist_m < rearm_below {
                    self.fired_at_dist_m[prev_i] = None;
                    self.next_idx -= 1;
                    rewound = true;
                } else {
                    break;
                }
            }
            if rewound {
                self.pending_and = false;
                let rewind_cutoff = self
                    .notes
                    .get(self.next_idx)
                    .map_or(current_dist_m, |n| (n.distance_m - 1e-3).min(current_dist_m));
                self.recompute_sticky_controls_up_to(rewind_cutoff);
            }
        }
        self.prev_dist_m = Some(current_dist_m);

        // Catch up if the car somehow jumped far ahead (skip notes > 18m behind the car,
        // applying any sticky control notes passed along the way).
        while self.next_control_idx < self.control_notes.len()
            && self.control_notes[self.next_control_idx].distance_m < current_dist_m - 18.0
        {
            let cn = self.control_notes[self.next_control_idx];
            self.next_control_idx += 1;
            if (cn.flags & pacenote_flags::STICKY) != 0 {
                self.apply_control_note(cn);
            }
        }
        while self.next_idx < self.notes.len()
            && self.notes[self.next_idx].distance_m < current_dist_m - 18.0
        {
            if matches!(
                self.notes[self.next_idx].note_id,
                DISTANCE_CALL_NOTE_ID | EMPTY_CALL_NOTE_ID
            ) {
                self.pending_and = false;
            }
            self.next_idx += 1;
        }

        // Interleave control notes (`0x0fea`/`0x0feb`/`0x0ff5`/`0x0ff6`) and callout notes in
        // strict driveline distance order (`PaceNote.dll!0x1003393a..0x10033961`, `D1-1`).
        loop {
            let lead_m = self.current_effective_lead_m(speed_mps);
            let trigger_dist = current_dist_m + lead_m;
            let next_cn_dist = self
                .control_notes
                .get(self.next_control_idx)
                .filter(|cn| cn.distance_m <= trigger_dist)
                .map(|cn| cn.distance_m);
            let next_note_dist = self
                .notes
                .get(self.next_idx)
                .filter(|n| n.distance_m <= trigger_dist)
                .map(|n| n.distance_m);

            match (next_cn_dist, next_note_dist) {
                (Some(cd), Some(nd)) if cd <= nd => {
                    let cn = self.control_notes[self.next_control_idx];
                    self.next_control_idx += 1;
                    self.apply_control_note(cn);
                    continue;
                }
                (Some(_), None) => {
                    let cn = self.control_notes[self.next_control_idx];
                    self.next_control_idx += 1;
                    self.apply_control_note(cn);
                    continue;
                }
                (_, Some(_)) => {}
                (None, None) => break,
            }

            let idx = self.next_idx;
            let note = self.notes[idx];
            self.fired_at_dist_m[idx] = Some(current_dist_m);
            self.next_idx += 1;

            // Retail `RBR!0x004b663f`: `DISTANCE_CALL (13)` and `PaceNote.dll` `EMPTY_CALL (0x0feb)`
            // clear pending links and emit no HUD badge.
            if note.note_id == DISTANCE_CALL_NOTE_ID || note.note_id == EMPTY_CALL_NOTE_ID {
                self.pending_and = false;
                if note.note_id == EMPTY_CALL_NOTE_ID {
                    self.clear_non_sticky_controls();
                }
                continue;
            }

            let Some((label, short_code, severity, direction)) =
                self.catalog.format_callout(note.note_id, note.flags)
            else {
                continue;
            };

            // Retail `PaceNote.dll!0x1003393a..0x10033961` (`D1-1`): non-sticky control notes
            // reset to `0.0` immediately after the next spoken pacenote fires.
            self.clear_non_sticky_controls();

            let prefix_and = std::mem::take(&mut self.pending_and);
            let following = self.gap_to_following(idx);
            let explicit_dist = self.explicit_distance_call_after(idx);
            let (next_gap_m, next_link) =
                self.resolve_next_link_and_gap(note, following, explicit_dist);

            // Retail `RBR!0x004b5760` + `0x004b6650`: `<= 10 m` appends `INTO`/`ONTO` on this note,
            // while `< 30 m` (15 m bucket) arms `pending_and` so `and.ogg` prefixes the NEXT note!
            let trailing_link_clip = match next_link {
                Some(PaceNoteLink::Into) => Some("into.ogg"),
                Some(PaceNoteLink::Onto) => Some("onto.ogg"),
                Some(PaceNoteLink::And) => {
                    self.pending_and = true;
                    None
                }
                None => None,
            };
            let voice_clips = self.catalog.sound_clips_for_retail(
                note.note_id,
                note.flags,
                prefix_and,
                trailing_link_clip,
                next_gap_m.map(|g| g as f32),
            );

            let hud_note = HudPaceNote {
                note_id: note.note_id,
                flags: note.flags,
                label,
                short_code,
                severity,
                direction,
                note_distance_m: note.distance_m,
                distance_ahead_m: (note.distance_m - current_dist_m).max(0.0),
                next_gap_m,
                next_link,
                age_s: 0.0,
            };
            // `A1-R2-1`: standalone spoken link/modifier system IDs (`0x0ff2..=0x0ff4`,
            // `0x0ff8..=0x0ffd`, e.g. `Bareyo/pacenotes.ini` `[P86]`/`[P113]` `0x0ff3` placed
            // `+0.10 m` after `LEFT 3` / `SIX RIGHT`) emit voice audio via `PaceNoteTrigger`
            // without overwriting the active 2D HUD corner badge (`0x0fed` `CAUTION_WATER` stays
            // visible as a hazard).
            if !is_audio_only_spoken_system_id(note.note_id) {
                self.active = Some(hud_note.clone());
            }
            fired.push(PaceNoteTrigger {
                hud_note,
                voice_clips,
            });
        }

        // Update live countdown distance and expire active badge well past the corner.
        if let Some(active) = &mut self.active {
            active.age_s += dt;
            active.distance_ahead_m = (active.note_distance_m - current_dist_m).max(0.0);
            let passed_by_m = current_dist_m - active.note_distance_m;
            if passed_by_m > 22.0 && active.age_s > 1.2 {
                self.active = None;
            }
        }

        fired
    }

    /// Retail `E12_SeekD` (`RBR!0x00476bf0`) + `E12_DistToNext` (`0x00476b10`, `RG2-1`) +
    /// `PaceNote.dll!0x10033c49..0x10034210` (`D1-3`, `A4-O1-4`, `A4-1`): skip intervening
    /// non-distance stage markers (`21..=24`) and control notes (`0xfec`, `0xfee`, `0xfef`,
    /// `0xff5..=0xff7`, `0xffe..=0xfff`) to check for `DISTANCE_CALL (13)`, then scan via
    /// `PaceNote.dll!0x10033da0(note, dl=1)` (`skip_suppressed = true` at `0x10033c9c`) to
    /// measure from that marker to the next link-bearing target note within `(0.0, 1000.0] m`.
    fn explicit_distance_call_after(&self, idx: usize) -> Option<(f32, u32)> {
        let mut scan = idx + 1;
        while let Some(n) = self.notes.get(scan) {
            if matches!(
                n.note_id,
                21..=24 | 0x0fec | 0x0fee | 0x0fef | 0x0ff5..=0x0ff7 | 0x0ffe..=0x0fff
            ) {
                scan += 1;
                continue;
            }
            break;
        }
        let next = self.notes.get(scan)?;
        if next.note_id != DISTANCE_CALL_NOTE_ID {
            return None;
        }
        let spoken = self.find_link_target_after(scan + 1, true)?;
        let gap = spoken.distance_m - next.distance_m;
        (gap.is_finite() && gap > 0.0 && gap <= 1000.0).then_some((gap, spoken.note_id))
    }

    /// Retail `PaceNote.dll!0x10034c86 -> 0x10033da0(note, dl=0)` (`skip_suppressed = false`):
    /// scan for the immediate following link target note within `(0.0, 1000.0] m`.
    fn gap_to_following(&self, idx: usize) -> Option<(f32, u32)> {
        let cur = self.notes.get(idx)?;
        let next = self.find_link_target_after(idx + 1, false)?;
        let gap = next.distance_m - cur.distance_m;
        (gap.is_finite() && gap > 0.0 && gap <= 1000.0).then_some((gap, next.note_id))
    }

    /// Exact `PaceNote.dll!0x10033da0` (`0x10033f34..0x100340df`, `A4-1`, `A4-O2-4`) forward target scan:
    /// - Skips `0x0fea` (`CALLOUT_ADJUST`), `jt1` skip set `{13, 21..=24}`, `jt2` skip set
    ///   `{0x0fec, 0x0fee, 0x0fef, 0x0ff2..=0x0ff7, 0x0ffe..=0x0fff}`, and undefined notes.
    /// - `0x0feb` (`EMPTY_CALL`) enters the `[PACENOTE::EMPTY_CALL]` `link=` check (defaulting to
    ///   `Suppress` matching shipped `Extended.ini` / `Rbr-Enhanced.ini` empty `link=`): returns
    ///   `None` immediately when `skip_suppressed == false` (`dl = 0`, implicit short-link scan) or
    ///   continues scanning when `skip_suppressed == true` (`dl = 1`, explicit `DISTANCE_CALL (13)`).
    fn find_link_target_after(&self, start_idx: usize, skip_suppressed: bool) -> Option<&DlsCalloutNote> {
        for n in self.notes.get(start_idx..)? {
            if matches!(
                n.note_id,
                13 | 21..=24
                    | CALLOUT_ADJUST_NOTE_ID
                    | 0x0fec
                    | 0x0fee
                    | 0x0fef
                    | 0x0ff2..=0x0ff7
                    | 0x0ffe..=0x0fff
            ) {
                continue;
            }
            if n.note_id == EMPTY_CALL_NOTE_ID {
                let suppressed = self
                    .catalog
                    .get(EMPTY_CALL_NOTE_ID)
                    .is_none_or(|d| d.link_hint == PaceNoteLinkHint::Suppress);
                if suppressed {
                    if skip_suppressed {
                        continue;
                    }
                    return None;
                }
            }
            if self.catalog.format_callout(n.note_id, n.flags).is_none() {
                continue;
            }
            if self.note_is_link_suppressed(n.note_id) {
                if skip_suppressed {
                    continue;
                }
                return None;
            }
            return Some(n);
        }
        None
    }
}

/// Retail `PaceNote.dll!0x10033703..0x10033875` (`A1-R2-1`): standalone spoken link/modifier
/// system IDs (`ONTO`/`INTO`/`AND`, `TIGHTENS`/`TIGHTENSBAD`/`CUT`/`DONTCUT`/`LONG`/`MAYBE`)
/// speak co-driver audio without occupying the 2D HUD corner badge (unlike `0x0fed` `CAUTION_WATER`).
#[inline]
const fn is_audio_only_spoken_system_id(note_id: u32) -> bool {
    matches!(note_id, 0x0ff2..=0x0ff4 | 0x0ff8..=0x0ffd)
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use rbr_formats::dls::DlsCalloutNote;
    use rbr_formats::pacenote::{PaceNoteCatalog, flags as pn_flags};

    use super::{PaceNoteLink, PaceNoteScheduler};

    #[test]
    fn scheduler_surfaces_flags_and_into_onto_and_links() {
        let catalog = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent_rbr_root"));
        let notes = vec![
            DlsCalloutNote {
                note_id: 0, // Hairpin Left (gap 12m -> snaps to 10 => INTO)
                flags: pn_flags::DONT_CUT | pn_flags::TIGHTENS_BAD,
                distance_m: 100.0,
            },
            DlsCalloutNote {
                note_id: 27, // Bridge (gap 10m -> snaps to 10 => ONTO)
                flags: pn_flags::NARROWS,
                distance_m: 112.0,
            },
            DlsCalloutNote {
                note_id: 8, // Medium Right (gap 20m -> snaps to 15 => pending AND prefixed to next note)
                flags: pn_flags::LONG,
                distance_m: 122.0,
            },
            DlsCalloutNote {
                note_id: 3, // Medium Left (STICKY suppresses link even with 10m gap)
                flags: pn_flags::STICKY,
                distance_m: 142.0,
            },
            DlsCalloutNote {
                note_id: 6, // Easy Right (explicit DISTANCE_CALL 13 -> 80m after marker 13 snaps to 70m!)
                flags: 0,
                distance_m: 152.0,
            },
            DlsCalloutNote {
                note_id: super::DISTANCE_CALL_NOTE_ID,
                flags: 0,
                distance_m: 153.0,
            },
            DlsCalloutNote {
                note_id: 22, // Finish (skipped by retail 0x00476bc4 LUT for DISTANCE_CALL target!)
                flags: 0,
                distance_m: 190.0,
            },
            DlsCalloutNote {
                note_id: 2, // Easy Left (80m after DISTANCE_CALL 13 @ 153.0 -> snaps to retail 70m bucket)
                flags: 0,
                distance_m: 233.0,
            },
        ];

        let mut sched = PaceNoteScheduler::new(notes, catalog);
        let peek0 = sched.peek_next(0.0).expect("peek first note");
        assert_eq!(peek0.note_id, 0);
        assert_eq!(peek0.flags, pn_flags::DONT_CUT | pn_flags::TIGHTENS_BAD);
        // D1-3 (`PaceNote.dll!0x100351a2`): `link=` comes from the NEXT note (`27 = Bridge` -> `ONTO`).
        assert_eq!(peek0.next_link, Some(PaceNoteLink::Onto));
        assert_eq!(peek0.next_gap_m, None);

        let mut fired = Vec::new();
        for step in 0..=26 {
            fired.extend(sched.update(step as f32 * 10.0, 20.0, 0.016));
        }
        assert_eq!(fired.len(), 7);
        assert_eq!(fired[0].hud_note.next_link, Some(PaceNoteLink::Onto));
        assert_eq!(fired[1].hud_note.next_link, Some(PaceNoteLink::Into));
        assert_eq!(fired[2].hud_note.next_link, Some(PaceNoteLink::And));
        assert_eq!(fired[3].hud_note.next_link, None);
        assert_eq!(fired[4].hud_note.next_link, None);
        assert_eq!(fired[4].hud_note.next_gap_m, Some(70));

        // RG2-1 regression: long corner entry (201.2 m) -> DISTANCE_CALL 13 exit (390.52 m)
        // -> next corner (395.50 m) must compute 4.98 m (INTO), NOT 194.3 m ("200")!
        let long_notes = vec![
            DlsCalloutNote {
                note_id: 5,
                flags: 0,
                distance_m: 201.20,
            },
            DlsCalloutNote {
                note_id: super::DISTANCE_CALL_NOTE_ID,
                flags: 0,
                distance_m: 390.52,
            },
            DlsCalloutNote {
                note_id: 2,
                flags: 0,
                distance_m: 395.50,
            },
        ];
        let mut sched_long = PaceNoteScheduler::new(
            long_notes,
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent_rbr_root")),
        );
        let fired_long = sched_long.update(180.0, 20.0, 0.016);
        assert_eq!(fired_long.len(), 1);
        assert_eq!(fired_long[0].hud_note.next_gap_m, None);
        assert_eq!(fired_long[0].hud_note.next_link, Some(PaceNoteLink::Into));
    }

    #[test]
    fn scheduler_crud_sort_cursor_sync_and_reset_defaults() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let catalog = PaceNoteCatalog::load_from_game_root(&root);
        let initial = vec![
            DlsCalloutNote {
                note_id: 8,
                flags: 0,
                distance_m: 100.0,
            },
            DlsCalloutNote {
                note_id: 3,
                flags: 0,
                distance_m: 200.0,
            },
        ];
        let mut sched = PaceNoteScheduler::new(initial.clone(), catalog);
        assert!(!sched.is_modified_from_default());
        assert_eq!(sched.notes().len(), 2);
        assert_eq!(sched.default_notes().len(), 2);

        // Insert out-of-order note behind car (car at 120m) and one ahead (150m).
        let i_behind = sched.insert_note(
            DlsCalloutNote {
                note_id: 0,
                flags: pn_flags::DONT_CUT,
                distance_m: 50.0,
            },
            120.0,
        );
        assert_eq!(i_behind, 0);
        assert!(sched.is_modified_from_default());

        let i_ahead = sched.insert_note(
            DlsCalloutNote {
                note_id: 102,
                flags: pn_flags::NO_LINK | pn_flags::LONG,
                distance_m: 150.0,
            },
            120.0,
        );
        assert_eq!(i_ahead, 2);

        // Nudge note 2 (150m) past note 3 (200m) to 210m -> returned sorted index must be 3!
        let moved = sched
            .update_note(
                i_ahead,
                DlsCalloutNote {
                    note_id: 102,
                    flags: pn_flags::NO_LINK | pn_flags::LONG,
                    distance_m: 210.0,
                },
                120.0,
            )
            .expect("valid update");
        assert_eq!(moved, 3);
        assert!((sched.notes()[3].distance_m - 210.0).abs() < 1e-4);

        // Verify NO_LINK suppresses next_link AND next_gap_m AND link voice clips in preview.
        let i_close = sched.insert_note(
            DlsCalloutNote {
                note_id: 5,
                flags: 0,
                distance_m: 220.0,
            },
            120.0,
        );
        assert_eq!(i_close, 4);
        let prev_nolink = sched
            .preview_trigger_for_index(3, 120.0)
            .expect("preview NO_LINK note");
        assert_eq!(prev_nolink.hud_note.next_link, None);
        assert_eq!(prev_nolink.hud_note.next_gap_m, None);
        assert!(
            !prev_nolink
                .voice_clips
                .iter()
                .any(|p| p.file_name().is_some_and(|n| n == "into.ogg" || n == "and.ogg"))
        );

        // Cursor sync at 120m: driving at 120m must NOT phantom-fire behind-car notes (50m/100m),
        // and driving to 180m fires the ahead note (200m).
        let fired_at_120 = sched.update(120.0, 10.0, 0.016);
        assert!(
            fired_at_120.is_empty(),
            "behind-car notes must not phantom-fire after edit"
        );
        let fired_at_180 = sched.update(180.0, 20.0, 0.016);
        assert_eq!(fired_at_180.len(), 3); // 200m, 210m, 220m enter 88m lead window

        // Format editor note at unknown ID falls back gracefully without disk I/O.
        let i_unk = sched.insert_note(
            DlsCalloutNote {
                note_id: 999,
                flags: 0,
                distance_m: 300.0,
            },
            120.0,
        );
        let unk_hud = sched
            .format_editor_note_at(i_unk, 120.0)
            .expect("unknown custom note formatted for editor");
        assert_eq!(unk_hud.label, "CUSTOM #999");

        // Remove unknown note and reset to defaults.
        assert!(sched.remove_note(i_unk, 120.0).is_some());
        sched.reset_to_defaults(0.0);
        assert!(!sched.is_modified_from_default());
        assert_eq!(sched.notes(), &initial[..]);
    }

    #[test]
    fn pacenote_resync_for_practice_zero_burst_at_high_speed() {
        // At 100 m & 40 m/s with lead_s = 2.5, lead_m = 40 * 2.5 = 100 m (window 105..=200 m).
        // Notes at 120/145/175/195 m lie inside the lead window -> resync must emit 0 audio
        // triggers on the next tick while displaying the imminent 120 m note on HUD.
        let mut sched = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote { note_id: 2, flags: 0, distance_m: 120.0 },
                DlsCalloutNote { note_id: 3, flags: 0, distance_m: 145.0 },
                DlsCalloutNote { note_id: 4, flags: 0, distance_m: 175.0 },
                DlsCalloutNote { note_id: 5, flags: 0, distance_m: 195.0 },
                DlsCalloutNote { note_id: 6, flags: 0, distance_m: 310.0 },
            ],
            PaceNoteCatalog::load_from_game_root(std::path::Path::new("/nonexistent")),
        );
        sched.set_callout_lead_s(2.5);
        sched.resync_for_practice(100.0, 40.0);
        assert_eq!(
            sched.active_note().map(|n| n.note_distance_m),
            Some(120.0),
            "imminent note inside lead window must remain visible on HUD"
        );
        let first_tick = sched.update(100.6, 40.0, 0.016);
        assert!(
            first_tick.is_empty(),
            "resync_for_practice must prevent multi-note audio burst"
        );

        // Capture cursor, advance to trigger the 310 m note, then restore cursor and verify
        // 0 burst at 100.6 m and clean firing once reaching 212 m (212 + 100 >= 310).
        let snap = sched.capture_cursor();
        let fired_310 = sched.update(212.0, 40.0, 0.016);
        assert_eq!(fired_310.len(), 1);
        assert!((fired_310[0].hud_note.note_distance_m - 310.0).abs() < 1e-4);

        sched.restore_cursor(&snap, 100.6, 40.0);
        assert!(sched.update(101.0, 40.0, 0.016).is_empty());
        let re_fired = sched.update(212.0, 40.0, 0.016);
        assert_eq!(re_fired.len(), 1);
        assert!((re_fired[0].hud_note.note_distance_m - 310.0).abs() < 1e-4);

        // Mutating notes invalidates notes_fingerprint -> restore_cursor falls back cleanly.
        sched.insert_note(
            DlsCalloutNote { note_id: 7, flags: 0, distance_m: 155.0 },
            100.0,
        );
        sched.restore_cursor(&snap, 100.0, 40.0);
        assert!(sched.update(100.5, 40.0, 0.016).is_empty());
    }

    #[test]
    fn audit_m7_m8_fingerprint_detects_all_flag_edits_and_restore_preserves_fired_distances() {
        // Audit M7: Previously `(flags << 16) | distance.to_bits()` collided on distances whose
        // IEEE-754 upper 16 bits overlapped flag bits (`100.0 -> 0x42C8` masks CUT/TIGHTENS_BAD,
        // `256.0 -> 0x4380` masks NO_LINK, `512.0 -> 0x4400` masks LONG).
        let cases = [
            (100.0f32, super::pacenote_flags::CUT),
            (100.0, super::pacenote_flags::TIGHTENS_BAD),
            (256.0, super::pacenote_flags::NO_LINK),
            (512.0, super::pacenote_flags::LONG),
        ];
        for (dist, flg) in cases {
            let s0 = PaceNoteScheduler::new(
                vec![DlsCalloutNote { note_id: 4, flags: 0, distance_m: dist }],
                PaceNoteCatalog::load_from_game_root(std::path::Path::new("/nonexistent")),
            );
            let s1 = PaceNoteScheduler::new(
                vec![DlsCalloutNote { note_id: 4, flags: flg, distance_m: dist }],
                PaceNoteCatalog::load_from_game_root(std::path::Path::new("/nonexistent")),
            );
            assert_ne!(
                s0.notes_fingerprint(),
                s1.notes_fingerprint(),
                "toggling flag 0x{flg:x} at dist {dist} m must change notes_fingerprint"
            );
        }

        // Audit M8: Note at 200 m fires at 40 m/s (`lead_m = 40 * 2.5 = 100 m`, `fired_at = 100 m` ->
        // `rearm_below = 82 m`). Car then slows to 0 m/s at 150 m (snapshot captured) and reverses
        // to 130 m: restored cursor must preserve `fired_at = 100 m` and NOT spuriously re-arm!
        let mut sched = PaceNoteScheduler::new(
            vec![DlsCalloutNote { note_id: 4, flags: 0, distance_m: 200.0 }],
            PaceNoteCatalog::load_from_game_root(std::path::Path::new("/nonexistent")),
        );
        sched.set_callout_lead_s(2.5);
        let fired = sched.update(100.0, 40.0, 0.016);
        assert_eq!(fired.len(), 1);
        let _ = sched.update(150.0, 0.0, 0.016);
        let snap = sched.capture_cursor();

        // Original run reverses to 130 m -> stays fired (no re-arm).
        let _ = sched.update(130.0, 0.0, 0.016);
        assert!(sched.update(205.0, 0.0, 0.016).is_empty());

        // Restored snapshot at 150 m, 0 m/s -> reverses to 130 m -> must match original identically!
        sched.restore_cursor(&snap, 150.0, 0.0);
        let _ = sched.update(130.0, 0.0, 0.016);
        assert!(
            sched.update(205.0, 0.0, 0.016).is_empty(),
            "restored cursor must preserve exact fired_at_dist_m=100 m and not spuriously re-arm at 130 m"
        );
        // Reversing all the way past `100 - 18 = 82 m` (to 78 m) DOES re-arm cleanly.
        let _ = sched.update(78.0, 0.0, 0.016);
        assert_eq!(sched.update(205.0, 0.0, 0.016).len(), 1);
    }

    #[test]
    fn pacenote_scheduler_control_notes_adjust_lead_and_link_hints() {
        use rbr_formats::dls::DlsControlNote;

        let base_cat = PaceNoteCatalog::load_from_game_root(std::path::Path::new("/nonexistent"));
        let note1 = DlsCalloutNote {
            note_id: 4,
            flags: 0,
            distance_m: 300.0,
        };
        let note2 = DlsCalloutNote {
            note_id: 8,
            flags: 0,
            distance_m: 500.0,
        };

        // Baseline: at 40 m/s with 1.5 s lead -> 60 m lead (fires at 240 m, NOT at 195 m).
        let mut s_base = PaceNoteScheduler::new(vec![note1], base_cat.clone());
        s_base.set_callout_lead_s(1.5);
        assert!(s_base.update(195.0, 40.0, 0.016).is_empty());

        // D1-1: Sticky `CALLOUT_ADJUST` (`0x0fea`, a = 8.0 m/s^2) at 50 m adds `0.5 * 40^2 / 8.0 = 100 m`
        // onto `1.5 * 40 = 60 m` -> `160 m` total lead, so 300 m note fires early at 195 m!
        let mut s_adj = PaceNoteScheduler::new(vec![note1], base_cat.clone());
        s_adj.set_callout_lead_s(1.5);
        s_adj.set_control_notes(vec![DlsControlNote {
            note_id: 0x0fea,
            flags: super::pacenote_flags::STICKY,
            distance_m: 50.0,
            value: 8.0,
        }]);
        let fired = s_adj.update(195.0, 40.0, 0.016);
        assert_eq!(fired.len(), 1, "CALLOUT_ADJUST must add 0.5*v^2/a lead at high speed");

        // D1-1: Single-shot `CALLOUT_DISTANCE` (`0x0ff6`, +50 m, non-sticky) at 220 m expands lead
        // (`60 + 50 = 110 m`) for `note1` @ 300 m, then immediately resets to `0.0` so `note2` @ 500 m
        // does NOT fire early at 410 m (`410 + 60 = 470 < 500`).
        let mut s_dist = PaceNoteScheduler::new(vec![note1, note2], base_cat.clone());
        s_dist.set_callout_lead_s(1.5);
        s_dist.set_control_notes(vec![DlsControlNote {
            note_id: 0x0ff6,
            flags: 0,
            distance_m: 220.0,
            value: 50.0,
        }]);
        assert_eq!(s_dist.update(195.0, 40.0, 0.016).len(), 1, "single-shot +50 m fires note1");
        assert!(
            s_dist.update(410.0, 40.0, 0.016).is_empty(),
            "non-sticky CALLOUT_DISTANCE must clear after next spoken callout"
        );

        // D1-1: Negative `CALLOUT_TIME` (-0.5 s) delays trigger (`(1.5 - 0.5) * 40 = 40 m` lead).
        let mut s_neg = PaceNoteScheduler::new(vec![note1], base_cat.clone());
        s_neg.set_callout_lead_s(1.5);
        s_neg.set_control_notes(vec![DlsControlNote {
            note_id: 0x0ff5,
            flags: super::pacenote_flags::STICKY,
            distance_m: 50.0,
            value: -0.5,
        }]);
        assert!(s_neg.update(250.0, 40.0, 0.016).is_empty(), "negative CALLOUT_TIME delays call");
        assert_eq!(s_neg.update(265.0, 40.0, 0.016).len(), 1);

        // D1-1: `EMPTY_CALL` (`0x0feb`) clears pending `AND` link without emitting a note.
        let mut s_empty = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote { note_id: 4, flags: 0, distance_m: 100.0 },
                DlsCalloutNote { note_id: 8, flags: 0, distance_m: 118.0 }, // 18 m -> AND
            ],
            base_cat,
        );
        s_empty.set_control_notes(vec![DlsControlNote {
            note_id: 0x0feb,
            flags: 0,
            distance_m: 110.0,
            value: 0.0,
        }]);
        let f1 = s_empty.update(80.0, 6.0, 0.016); // trigger_dist = 104 -> fires note 4 (arms pending_and)
        assert_eq!(f1.len(), 1);
        assert!(s_empty.pending_and);
        let f2 = s_empty.update(88.0, 6.0, 0.016); // trigger_dist = 112 -> EMPTY_CALL clears pending_and
        assert!(f2.is_empty());
        assert!(!s_empty.pending_and, "EMPTY_CALL (0x0feb) must clear pending_and");

        // D1-3: Link hint comes from NEXT note (`next_link_hint`): `Suppress` clears link,
        // `Default` on `next_note_id == 27` (`Bridge`) emits `Onto`, `Default` on `5` emits `Into`.
        let default_cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent_rbr_root"));
        assert_eq!(
            super::compute_next_link(
                &default_cat,
                4,
                0,
                Some(5.0),
                Some(5),
                rbr_formats::pacenote::PaceNoteLinkHint::Suppress
            ),
            None
        );
        assert_eq!(
            super::compute_next_link(
                &default_cat,
                4,
                0,
                Some(5.0),
                Some(27),
                rbr_formats::pacenote::PaceNoteLinkHint::Default
            ),
            Some(PaceNoteLink::Onto)
        );
        assert_eq!(
            super::compute_next_link(
                &default_cat,
                27,
                0,
                Some(5.0),
                Some(5),
                rbr_formats::pacenote::PaceNoteLinkHint::Default
            ),
            Some(PaceNoteLink::Into)
        );

        // D1-R1: `KEEP LEFT (30)` / `KEEP MIDDLE (31)` (`link_hint == Suppress` in shipped
        // `Extended.ini`) MUST still emit outgoing `DISTANCE_CALL (13)` and short `INTO`/`ONTO`/`AND`
        // links toward the following non-suppressed corner (`PaceNote.dll!0x10033977 -> 0x100348b0 -> 0x100351a2`).
        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let keep_cat = PaceNoteCatalog::load_from_game_root(&game_root);
        let mut sched_keep = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote { distance_m: 100.0, note_id: 30, flags: 0 }, // KEEP LEFT
                DlsCalloutNote { distance_m: 105.0, note_id: 13, flags: 0 }, // explicit DISTANCE_CALL
                DlsCalloutNote { distance_m: 165.0, note_id: 2, flags: 0 },  // FIVE RIGHT (65 m -> 60/70 m)
                DlsCalloutNote { distance_m: 300.0, note_id: 31, flags: 0 }, // KEEP MIDDLE
                DlsCalloutNote { distance_m: 308.0, note_id: 2, flags: 0 },  // FIVE RIGHT (8 m -> INTO)
            ],
            keep_cat,
        );
        let ev_keep_dist = sched_keep.update(85.0, 20.0, 0.016);
        let keep_left = ev_keep_dist
            .iter()
            .find(|e| e.hud_note.note_id == 30)
            .expect("KEEP LEFT fired");
        assert!(
            keep_left.hud_note.next_gap_m.is_some(),
            "D1-R1: KEEP LEFT followed by explicit DISTANCE_CALL (13) must emit straight distance"
        );
        let ev_keep_into = sched_keep.update(285.0, 20.0, 0.016);
        let keep_mid = ev_keep_into
            .iter()
            .find(|e| e.hud_note.note_id == 31)
            .expect("KEEP MIDDLE fired");
        assert_eq!(
            keep_mid.hud_note.next_link,
            Some(PaceNoteLink::Into),
            "D1-R1: KEEP MIDDLE 8 m before FIVE RIGHT must emit INTO link"
        );
    }

    #[test]
    fn stage1b1_l7_callout_lead_accepts_retail_0_05s_minimum() {
        // Retail `RBR!0x0056d968` (`DAT_01660b74` slider): min = `0.05 s`, max = `8.0 s`, step = `0.5 s`.
        let cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        let mut sched = PaceNoteScheduler::new(Vec::new(), cat);
        sched.set_callout_lead_s(0.05);
        assert!(
            (sched.callout_lead_s() - 0.05).abs() < 1e-6,
            "L7: set_callout_lead_s(0.05) must accept retail 0.05 s minimum, got {}",
            sched.callout_lead_s()
        );
        sched.set_callout_lead_s(0.01);
        assert!(
            (sched.callout_lead_s() - 0.05).abs() < 1e-6,
            "L7: sub-minimum lead must clamp to 0.05 s, got {}",
            sched.callout_lead_s()
        );
    }

    #[test]
    fn bundle4_upcoming_3d_notes_skips_distance_call_and_caps_at_4() {
        let cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        let sched = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote { distance_m: 50.0, note_id: 0, flags: 0 },
                DlsCalloutNote { distance_m: 100.0, note_id: 1, flags: 0 },
                DlsCalloutNote { distance_m: 110.0, note_id: super::DISTANCE_CALL_NOTE_ID, flags: 0 },
                // Non-visual IDs (15, 22, 30, 0x0feb, extended 100) must NOT consume the 4-slot cap.
                DlsCalloutNote { distance_m: 120.0, note_id: 15, flags: 0 },
                DlsCalloutNote { distance_m: 125.0, note_id: 22, flags: 0 },
                DlsCalloutNote { distance_m: 130.0, note_id: 30, flags: 0 },
                DlsCalloutNote { distance_m: 132.0, note_id: super::EMPTY_CALL_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 135.0, note_id: 100, flags: 0 },
                DlsCalloutNote { distance_m: 140.0, note_id: 10, flags: 0 },
                DlsCalloutNote { distance_m: 142.0, note_id: 16, flags: 0 },
                DlsCalloutNote { distance_m: 200.0, note_id: 18, flags: 0 },
                DlsCalloutNote { distance_m: 260.0, note_id: 6, flags: 0 },
            ],
            cat,
        );
        let up = sched.upcoming_3d_notes(90.0, 4);
        assert_eq!(up.len(), 4);
        assert_eq!(
            up.iter().map(|n| n.note_id).collect::<Vec<_>>(),
            vec![1, 10, 16, 18]
        );
    }

    #[test]
    fn outer_r1_a4_pacenote_distance_bounds_intervening_markers_and_floor_link() {
        // A4-O1-5 (`PaceNote.dll!0x10042070`): `compute_next_link` routes through
        // `catalog.quantize_distance_m(dist)` (applying `floor()` before midpoint snapping and
        // honoring custom `< 30 m` `range_buckets`).
        let mut cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        assert_eq!(
            super::compute_next_link(
                &cat,
                4,
                0,
                Some(12.9),
                Some(5),
                rbr_formats::pacenote::PaceNoteLinkHint::Default
            ),
            Some(PaceNoteLink::Into),
            "A4-O1-5: floor(12.9)=12 -> snaps to 10 (Into), NOT 15 (And)"
        );
        // Custom range_buckets `[10, 30]` removes the 15 m bucket so:
        // - 14.0 m snaps to 10 (Into) — pre-fix hardcoded RETAIL_DISTANCE_BUCKETS snapped 14 -> 15 (And)!
        // - 20.0 m snaps to 30 (None) — pre-fix hardcoded RETAIL_DISTANCE_BUCKETS snapped 20 -> 15 (And)!
        cat.range_buckets = vec![10, 30];
        assert_eq!(
            super::compute_next_link(
                &cat,
                4,
                0,
                Some(14.0),
                Some(5),
                rbr_formats::pacenote::PaceNoteLinkHint::Default
            ),
            Some(PaceNoteLink::Into),
            "A4-O1-5 / A4-R1-1: custom range_buckets [10, 30] must snap 14.0 m to 10 (Into), NOT 15 (And)"
        );
        assert_eq!(
            super::compute_next_link(
                &cat,
                4,
                0,
                Some(20.0),
                Some(5),
                rbr_formats::pacenote::PaceNoteLinkHint::Default
            ),
            None,
            "A4-O1-5 / A4-R1-1: custom range_buckets [10, 30] must snap 20.0 m to 30 (None), NOT 15 (And)"
        );

        // A4-O1-4 (`PaceNote.dll!0x10033c49..0x10034210`, `0x10035184`):
        // 1. Intervening stage marker `21` before `DISTANCE_CALL (13)` must NOT break detection.
        // 2. Gaps > 1000.0 m must return None in both `explicit_distance_call_after` and
        //    `gap_to_following`; gaps in `(0.0, 1.0)` must be accepted.
        let cat_std = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        let sched = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote { distance_m: 100.0, note_id: 4, flags: 0 },
                DlsCalloutNote { distance_m: 105.0, note_id: 21, flags: 0 },
                DlsCalloutNote { distance_m: 110.0, note_id: super::DISTANCE_CALL_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 210.0, note_id: 5, flags: 0 },
                DlsCalloutNote { distance_m: 210.5, note_id: 6, flags: 0 },
                DlsCalloutNote { distance_m: 215.0, note_id: super::DISTANCE_CALL_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 1300.0, note_id: 7, flags: 0 },
            ],
            cat_std,
        );
        assert_eq!(
            sched.explicit_distance_call_after(0),
            Some((100.0, 5)),
            "A4-O1-4: explicit_distance_call_after must skip intervening marker 21 before DISTANCE_CALL"
        );
        assert_eq!(
            sched.gap_to_following(3),
            Some((0.5, 6)),
            "A4-O1-4: gap_to_following must allow sub-1m positive gaps (0.0, 1000.0]"
        );
        assert_eq!(
            sched.explicit_distance_call_after(4),
            None,
            "A4-O1-4: explicit_distance_call_after must reject gaps > 1000.0 m"
        );
        assert_eq!(
            sched.gap_to_following(4),
            None,
            "A4-O1-4: gap_to_following must reject gaps > 1000.0 m"
        );

        // A1-R2-1: standalone spoken link/modifier system IDs (`0x0ff2..=0x0ff4`,
        // `0x0ff8..=0x0ffd`) emit audio triggers without clobbering the active 2D HUD corner
        // card (e.g. `Bareyo/pacenotes.ini` `[P86]` `0x0ff3` `+0.10 m` after `LEFT 3`), while
        // `0x0fed` (`CAUTION_WATER`) still updates the 2D HUD as a Hazard.
        let cat_bareyo = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        let mut bareyo_sched = PaceNoteScheduler::new(
            vec![
                DlsCalloutNote { distance_m: 100.0, note_id: 0x0ff3, flags: 0 }, // INTO before corner
                DlsCalloutNote { distance_m: 200.0, note_id: 9, flags: 0 },      // LEFT 3
                DlsCalloutNote { distance_m: 200.1, note_id: 0x0ff3, flags: 0 }, // INTO (+0.1 m)
                DlsCalloutNote { distance_m: 260.0, note_id: 0x0fed, flags: 0 }, // CAUTION_WATER
            ],
            cat_bareyo,
        );
        // `peek_next` must skip leading `0x0ff3` (`INTO`) and preview `LEFT 3` (`note_id == 9`).
        assert_eq!(bareyo_sched.peek_next(0.0).map(|n| n.note_id), Some(9));
        // Firing `[P85] LEFT 3` + `[P86] INTO` in the same tick emits BOTH voice triggers while
        // keeping `LEFT 3` (`note_id == 9`) as `active()` on the 2D HUD!
        let trig = bareyo_sched.update(170.0, 20.0, 0.05);
        assert!(
            trig.iter().any(|t| t.hud_note.note_id == 9)
                && trig.iter().any(|t| t.hud_note.note_id == 0x0ff3),
            "A1-R2-1: both LEFT 3 and spoken INTO must emit voice triggers"
        );
        assert_eq!(
            bareyo_sched.active_note().map(|a| a.note_id),
            Some(9),
            "A1-R2-1: spoken INTO (+0.1 m) must NOT overwrite active HUD corner badge LEFT 3"
        );
        // `resync_for_practice` with window covering `[100.0 INTO, 200.0 LEFT 3, 200.1 INTO]`
        // (speed 25 m/s -> lead ~75..100 m) must skip leading `0x0ff3` (`INTO`) and pick `LEFT 3` (`9`),
        // leaving `260.0` (`0x0fed` `CAUTION_WATER`) unfired until we drive closer.
        bareyo_sched.resync_for_practice(90.0, 40.0);
        assert_eq!(bareyo_sched.active_note().map(|a| a.note_id), Some(9));
        // `0x0fed` (`CAUTION_WATER`) remains a real HUD Hazard card.
        let trig_water = bareyo_sched.update(240.0, 20.0, 0.05);
        assert!(trig_water.iter().any(|t| t.hud_note.note_id == 0x0fed));
        assert_eq!(
            bareyo_sched.active_note().map(|a| a.note_id),
            Some(0x0fed),
            "A1-R2-1: 0x0fed CAUTION_WATER must still display on the 2D HUD"
        );
    }

    #[test]
    fn parked_a4_1_implicit_link_scan_stops_at_empty_link_note() {
        // Retail `PaceNote.dll!0x10033da0` (`0x10033f34..0x100340df`):
        // - Implicit short-link scan (`0x10034c86`, `dl = 0`) terminates returning `None` on the
        //   first non-skipped defined note whose `link=` is empty (e.g., `0x0ff8` `TIGHTENS`,
        //   `30` `KEEP LEFT`), instead of skipping across it to a later corner.
        // - Spoken link IDs `{0x0ff2..=0x0ff4}` are in `jt2`'s skip set (`idx 0`), so implicit
        //   links DO skip across them.
        // - Explicit `DISTANCE_CALL (13)` (`0x10033c9c`, `dl = 1`) DOES skip empty-`link=` notes.
        let cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent_rbr_root"));
        let mut sched = PaceNoteScheduler::new(
            vec![
                // Case 1: `FOUR RIGHT (3)` -> `TIGHTENS (0x0ff8)` -> `FIVE LEFT (9)` (+8 m)
                DlsCalloutNote { distance_m: 100.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 102.0, note_id: 0x0ff8, flags: 0 },
                DlsCalloutNote { distance_m: 108.0, note_id: 9, flags: 0 },
                // Case 2: `FOUR RIGHT (3)` -> `KEEP LEFT (30)` -> `FIVE LEFT (9)` (+8 m)
                DlsCalloutNote { distance_m: 300.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 303.0, note_id: 30, flags: 0 },
                DlsCalloutNote { distance_m: 308.0, note_id: 9, flags: 0 },
                // Case 3: `FOUR RIGHT (3)` -> `INTO (0x0ff3, jt2 skip)` -> `FIVE LEFT (9)` (+8 m)
                DlsCalloutNote { distance_m: 500.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 500.5, note_id: 0x0ff3, flags: 0 },
                DlsCalloutNote { distance_m: 508.0, note_id: 9, flags: 0 },
                // Case 4: `FOUR RIGHT (3)` -> `DISTANCE_CALL (13)` -> `TIGHTENS (0x0ff8)` -> `FIVE LEFT (9)` (+60 m)
                DlsCalloutNote { distance_m: 700.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 705.0, note_id: 13, flags: 0 },
                DlsCalloutNote { distance_m: 707.0, note_id: 0x0ff8, flags: 0 },
                DlsCalloutNote { distance_m: 765.0, note_id: 9, flags: 0 },
            ],
            cat,
        );

        let f1 = sched.update(85.0, 15.0, 0.016);
        let n1 = f1.iter().find(|e| (e.hud_note.note_distance_m - 100.0).abs() < 0.1).unwrap();
        assert_eq!(
            n1.hud_note.next_link, None,
            "A4-1: intervening 0x0ff8 TIGHTENS (empty link=) must terminate implicit short-link scan"
        );

        let f2 = sched.update(285.0, 15.0, 0.016);
        let n2 = f2.iter().find(|e| (e.hud_note.note_distance_m - 300.0).abs() < 0.1).unwrap();
        assert_eq!(
            n2.hud_note.next_link, None,
            "A4-1: intervening KEEP LEFT (30, empty link=) must terminate implicit short-link scan"
        );

        let f3 = sched.update(485.0, 15.0, 0.016);
        let n3 = f3.iter().find(|e| (e.hud_note.note_distance_m - 500.0).abs() < 0.1).unwrap();
        assert_eq!(
            n3.hud_note.next_link,
            Some(PaceNoteLink::Into),
            "A4-1: 0x0ff3 INTO is in jt2 skip set, so implicit short-link scan skips it to FIVE LEFT"
        );

        let f4 = sched.update(685.0, 15.0, 0.016);
        let n4 = f4.iter().find(|e| (e.hud_note.note_distance_m - 700.0).abs() < 0.1).unwrap();
        assert_eq!(
            n4.hud_note.next_gap_m,
            Some(70),
            "A4-1: explicit DISTANCE_CALL (13) uses dl=1 and skips empty-link 0x0ff8 to measure 60 m (stock bucket 70)"
        );

        // A4-O2-4 + R1-A4-3 (`PaceNote.dll!0x10033f34`): register BOTH `0x0fea` (`CALLOUT_ADJUST`)
        // and `0x0feb` (`EMPTY_CALL`) with explicit `Suppress` `link_hint` in `cat2`, proving
        // `CALLOUT_ADJUST_NOTE_ID` is explicitly skipped even when `format_callout(0x0fea, 0)` is
        // `Some(...)`, while `EMPTY_CALL` suppresses `dl=0` implicit links and is skipped by
        // `DISTANCE_CALL (13)` (`dl=1`)!
        let mut cat2 = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        for (id, key) in [
            (super::CALLOUT_ADJUST_NOTE_ID, "CALLOUT_ADJUST"),
            (super::EMPTY_CALL_NOTE_ID, "EMPTY_CALL"),
        ] {
            cat2.insert_def(rbr_formats::pacenote::PaceNoteDef {
                id,
                key: key.to_string(),
                label: key.to_string(),
                short_code: key.to_string(),
                sound_file: None,
                sound_files: Vec::new(),
                link_hint: rbr_formats::pacenote::PaceNoteLinkHint::Suppress,
                severity: rbr_formats::pacenote::NoteSeverity::Info,
                direction: rbr_formats::pacenote::NoteDirection::None,
                category: rbr_formats::pacenote::PaceNoteCategory::Links,
                standard_fallback_id: None,
            });
        }
        assert!(
            cat2.format_callout(super::CALLOUT_ADJUST_NOTE_ID, 0).is_some(),
            "R1-A4-3: catalog must define CALLOUT_ADJUST (0x0fea) so skip test discriminates"
        );
        let mut sched2 = PaceNoteScheduler::new(
            vec![
                // Intervening `EMPTY_CALL (0x0feb)`: suppresses implicit short-link (`dl=0`),
                // while explicit `DISTANCE_CALL (13)` (`dl=1`) skips it to measure `60 m` -> bucket 70.
                DlsCalloutNote { distance_m: 100.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 105.0, note_id: super::EMPTY_CALL_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 112.0, note_id: 9, flags: 0 },
                DlsCalloutNote { distance_m: 200.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 205.0, note_id: 13, flags: 0 },
                DlsCalloutNote { distance_m: 207.0, note_id: super::EMPTY_CALL_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 265.0, note_id: 9, flags: 0 },
                // Intervening `CALLOUT_ADJUST (0x0fea)`: skipped by `dl=0` (`Into` links across it)
                // AND skipped by `dl=1` (`DISTANCE_CALL (13)` measures `60 m` -> bucket 70)!
                DlsCalloutNote { distance_m: 300.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 305.0, note_id: super::CALLOUT_ADJUST_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 312.0, note_id: 9, flags: 0 },
                DlsCalloutNote { distance_m: 400.0, note_id: 3, flags: 0 },
                DlsCalloutNote { distance_m: 405.0, note_id: 13, flags: 0 },
                DlsCalloutNote { distance_m: 407.0, note_id: super::CALLOUT_ADJUST_NOTE_ID, flags: 0 },
                DlsCalloutNote { distance_m: 465.0, note_id: 9, flags: 0 },
            ],
            cat2,
        );
        let e_empty = sched2.update(85.0, 15.0, 0.016);
        let note_empty = e_empty.iter().find(|e| (e.hud_note.note_distance_m - 100.0).abs() < 0.1).unwrap();
        assert_eq!(
            note_empty.hud_note.next_link, None,
            "A4-O2-4: intervening EMPTY_CALL (0x0feb) must suppress implicit short-link"
        );
        let e_empty_dc = sched2.update(185.0, 15.0, 0.016);
        let dc_empty = e_empty_dc.iter().find(|e| (e.hud_note.note_distance_m - 200.0).abs() < 0.1).unwrap();
        assert_eq!(
            dc_empty.hud_note.next_gap_m,
            Some(70),
            "R1-A4-3: DISTANCE_CALL (13) with dl=1 must skip EMPTY_CALL (0x0feb) to measure 60 m"
        );
        let e_adj = sched2.update(285.0, 15.0, 0.016);
        let note_adj = e_adj.iter().find(|e| (e.hud_note.note_distance_m - 300.0).abs() < 0.1).unwrap();
        assert_eq!(
            note_adj.hud_note.next_link,
            Some(PaceNoteLink::Into),
            "R1-A4-3: intervening CALLOUT_ADJUST (0x0fea) with Suppress def must still be skipped so Into links across it"
        );
        let e_adj_dc = sched2.update(385.0, 15.0, 0.016);
        let dc_adj = e_adj_dc.iter().find(|e| (e.hud_note.note_distance_m - 400.0).abs() < 0.1).unwrap();
        assert_eq!(
            dc_adj.hud_note.next_gap_m,
            Some(70),
            "R1-A4-3: DISTANCE_CALL (13) with dl=1 must skip CALLOUT_ADJUST (0x0fea) to measure 60 m"
        );
    }
}
