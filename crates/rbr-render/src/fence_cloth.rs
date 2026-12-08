//! Dynamic tearing `.fnc` rally tape, crowd netting, and barbed-wire cloth solver (`NStickSystem`).
//!
//! Independently reconstructed from `RichardBurnsRally_SSE.exe`:
//! - `NStickSystem::CFenceHandler` (`0x006009b0..0x00609960`): Jakobsen (2001) Verlet stick/cloth
//!   solver with one-way car OBB coupling (zero chassis impulse/drag, `CDummyObject` at `0x00600b17`).
//! - `0x006029b0` / `0x00602fe0`: `(cols × rows × layers)` tessellated spans + flexible/snappable posts.
//! - `0x006080e0` / `0x006083c0`: gravity `-9.82 m/s²`, Verlet damping `0.96`, wind forces (skipped on
//!   barbed wire `id ∈ {13, 14}`).
//! - `0x00608860`: tape tear threshold `> 0.20 m` (`[0x72f428]`, splitting ribbon into two fluttering
//!   halves by collapsing the torn column's quads to zero area in VRAM without index-buffer mutation);
//!   post ground-anchor snap threshold `> 0.50 m` (`[0x730888] = 0.25 = 0.50²`), freeing the post to
//!   tumble with `-0.8` ground-plane friction/bounce while dragging attached netting/wire.
//!
//! Provenance: rbr_sse_non4gb:0x006009b0, rbr_sse_non4gb:0x00602240, rbr_sse_non4gb:0x006029b0, rbr_sse_non4gb:0x00602fe0, rbr_sse_non4gb:0x00604610, rbr_sse_non4gb:0x00604960, rbr_sse_non4gb:0x00605100, rbr_sse_non4gb:0x00606270, rbr_sse_non4gb:0x00607c90, rbr_sse_non4gb:0x006080e0, rbr_sse_non4gb:0x006083c0, rbr_sse_non4gb:0x00608860, rbr_sse_non4gb:0x00609060, rbr_sse_non4gb:0x006091d0, rbr_sse_non4gb:0x00609720, rbr_sse_non4gb:0x00609960

use glam::{Mat3, Vec3};
use rbr_formats::fnc::{
    FENCE_POST_HEIGHT, FENCE_POST_ROD_HW, FENCE_SPAN_TOP_Y, RetailFenceStyle,
};

use crate::scene::GpuVertex;

/// Retail gravity (`[0x7d7cf8] = -9.82f`, `RBR!0x006080e0`).
const FENCE_GRAVITY_Y: f32 = -9.82;
/// Retail 60 Hz Verlet velocity damping (`[0x73a134] = 0.96f`, `RBR!0x006083c0`).
const FENCE_VERLET_DAMPING_60HZ: f32 = 0.96;
/// Retail tape stretch tear threshold (`[0x72f428] = 0.20f`, `RBR!0x00608dc9`).
const FENCE_TAPE_TEAR_STRETCH_M: f32 = 0.20;
/// Retail post ground-anchor snap threshold (`sqrt([0x730888]) = 0.50f`, `RBR!0x00608ec0`).
const FENCE_POST_SNAP_DISP_M: f32 = 0.50;
/// Retail chain activation radius (`[0x72bf10] = 100.0f`, `RBR!0x00602571`).
const FENCE_ACTIVE_RADIUS_M: f32 = 100.0;
/// Subtle ambient wind flutter radius for intact rally tape/netting near the car.
const FENCE_WIND_RADIUS_M: f32 = 48.0;
/// Fixed Verlet substep (`60 Hz`), capped at 4 substeps per frame for deterministic stability.
const FENCE_FIXED_DT: f32 = 1.0 / 60.0;
const FENCE_MAX_SUBSTEPS: usize = 4;

/// Static definition of one valid post inside a [`FenceClothChainDef`].
#[derive(Debug, Clone, Copy)]
pub struct FenceClothPostDef {
    /// Post ground-anchor position in LH Y-up render space.
    pub foot: Vec3,
    /// Decoded linear/sRGB vertex tint `[r, g, b, a]`.
    pub color: [f32; 4],
    /// Whether the span `[i -> i + 1]` is valid (`0.05 <= len <= 60.0 m`).
    pub valid_span_to_next: bool,
}

/// CPU metadata for one `.fnc` chain whose rest vertices live in `SceneData::vertices` and can be
/// streamed dynamically into `SceneGpu::vertex_buffer` via `queue.write_buffer`.
#[derive(Debug, Clone)]
pub struct FenceClothChainDef {
    pub span_style: RetailFenceStyle,
    pub post_style: RetailFenceStyle,
    pub is_barbed_wire: bool,
    pub posts: Vec<FenceClothPostDef>,
    pub span_draw_idx: Option<usize>,
    pub span_vertex_start: u32,
    pub span_vertex_count: u32,
    pub post_draw_idx: Option<usize>,
    pub post_vertex_start: u32,
    pub post_vertex_count: u32,
    pub rest_bounds_min: Vec3,
    pub rest_bounds_max: Vec3,
}

/// Car oriented bounding box collider in LH Y-up render space for one-way car → cloth coupling.
#[derive(Debug, Clone, Copy)]
pub struct FenceCarCollider {
    /// World-space box center in LH Y-up render coordinates.
    pub center_render: Vec3,
    /// Orthonormal rotation matrix (`local -> world`) in LH Y-up render space.
    pub rot_render: Mat3,
    /// Box half-extents `(half_width, half_height, half_length)` in meters.
    pub half_extents: Vec3,
    /// Linear car velocity in LH Y-up render space (`m/s`).
    pub vel_render: Vec3,
}

/// Summary returned by [`FenceClothSim::step`] for optional audio/telemetry cues.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FenceClothStepReport {
    pub torn_tape_count: u32,
    pub snapped_post_count: u32,
    pub active_chains: usize,
    pub dirty_chains: usize,
}

/// One GPU vertex-buffer upload span produced by [`FenceClothSim::step`] or [`FenceClothSim::reset`].
pub struct FenceVertexUpload {
    pub draw_idx: usize,
    pub vertex_start: u32,
    pub vertices: Vec<GpuVertex>,
    pub bounds_min: Vec3,
    pub bounds_max: Vec3,
}

#[derive(Debug, Clone)]
struct PostState {
    rest_foot: Vec3,
    rest_top: Vec3,
    foot: Vec3,
    old_foot: Vec3,
    top: Vec3,
    old_top: Vec3,
    snapped: bool,
}

#[derive(Debug, Clone)]
struct SpanLayerState {
    cols: usize,
    rows: usize,
    top_y_frac: f32,
    bot_y_frac: f32,
    /// Column-major `[c * rows + r]` current positions.
    pos: Vec<Vec3>,
    old_pos: Vec<Vec3>,
    rest_dx: f32,
    rest_dy: f32,
    rest_diag: f32,
    torn: bool,
    tear_col: usize,
    disturbed: bool,
}

#[derive(Debug, Clone)]
struct SpanState {
    post0: usize,
    post1: usize,
    layers: Vec<SpanLayerState>,
    aabb_min: Vec3,
    aabb_max: Vec3,
}

#[derive(Debug, Clone)]
struct ActiveChainState {
    posts: Vec<PostState>,
    spans: Vec<SpanState>,
    sleeping: bool,
    quiet_steps: u16,
    ever_disturbed: bool,
    dirty_gpu: bool,
}

/// Emits rest-pose tessellated span vertices/indices into `vertices`/`indices`, returning the
/// emitted `(vertex_count, index_count, bounds_min, bounds_max)`.
///
/// Matches retail `NStickSystem` `(cols-1)*(rows-1)*layers` quad topology (`RBR!0x00606270`) and
/// guarantees `v0 = (c, r+1)` (bottom), `v1 = (c, r)` (top) so `|v1.y - v0.y| == band_height / (rows - 1)`.
pub fn emit_rest_fence_spans(
    posts: &[FenceClothPostDef],
    style: RetailFenceStyle,
    vertices: &mut Vec<GpuVertex>,
    indices: &mut Vec<u32>,
) -> (u32, u32, Vec3, Vec3) {
    let cols = style.cols.max(2) as usize;
    let rows = style.rows.max(2) as usize;
    let layers = style.layers.max(1) as usize;
    let vstart_len = vertices.len();
    let istart_len = indices.len();
    let mut v_local = 0u32;
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);

    for (i, p0_def) in posts.iter().enumerate() {
        if !p0_def.valid_span_to_next || i + 1 >= posts.len() {
            continue;
        }
        let p0 = p0_def.foot;
        let p1 = posts[i + 1].foot;
        let span_len = p0.distance(p1).max(1e-4);
        let dir = (p1 - p0) / span_len;
        let normal = Vec3::Y.cross(dir).normalize_or(Vec3::X).to_array();
        let c0 = p0_def.color;
        let c1 = posts[i + 1].color;

        for layer in 0..layers {
            let top_y = FENCE_SPAN_TOP_Y - (layer as f32) * style.layer_step;
            let bot_y = top_y - style.band_height;
            for c in 0..(cols - 1) {
                let tc0 = c as f32 / (cols - 1) as f32;
                let tc1 = (c + 1) as f32 / (cols - 1) as f32;
                let u0 = style.u0 + (style.u1 - style.u0) * tc0;
                let u1 = style.u0 + (style.u1 - style.u0) * tc1;
                let col_l = lerp_rgba(c0, c1, tc0);
                let col_r = lerp_rgba(c0, c1, tc1);
                let base_l = p0.lerp(p1, tc0);
                let base_r = p0.lerp(p1, tc1);

                for r in 0..(rows - 1) {
                    let tr_top = r as f32 / (rows - 1) as f32;
                    let tr_bot = (r + 1) as f32 / (rows - 1) as f32;
                    let y_top = top_y + (bot_y - top_y) * tr_top;
                    let y_bot = top_y + (bot_y - top_y) * tr_bot;
                    let v_top = style.v0 + (style.v1 - style.v0) * tr_top;
                    let v_bot = style.v0 + (style.v1 - style.v0) * tr_bot;

                    // Vertex order `[BL, TL, TR, BR]` matches retail `CFenceRenderer` & `RR2-2`.
                    let pts = [
                        base_l + Vec3::Y * y_bot,
                        base_l + Vec3::Y * y_top,
                        base_r + Vec3::Y * y_top,
                        base_r + Vec3::Y * y_bot,
                    ];
                    let uvs = [[u0, v_bot], [u0, v_top], [u1, v_top], [u1, v_bot]];
                    let vcols = [col_l, col_l, col_r, col_r];
                    for k in 0..4 {
                        bmin = bmin.min(pts[k]);
                        bmax = bmax.max(pts[k]);
                        vertices.push(GpuVertex {
                            position: pts[k].to_array(),
                            normal,
                            color: vcols[k],
                            uv0: uvs[k],
                            uv1: uvs[k],
                            uv2: uvs[k],
                            uv3: uvs[k],
                            weights: [0.0, 0.0],
                        });
                    }
                    indices.extend_from_slice(&[
                        v_local,
                        v_local + 1,
                        v_local + 2,
                        v_local,
                        v_local + 2,
                        v_local + 3,
                    ]);
                    v_local += 4;
                }
            }
        }
    }

    (
        (vertices.len() - vstart_len) as u32,
        (indices.len() - istart_len) as u32,
        bmin,
        bmax,
    )
}

/// Emits rest-pose 4-sided post rod vertices/indices into `vertices`/`indices`, returning
/// `(vertex_count, index_count, bounds_min, bounds_max)`.
pub fn emit_rest_fence_posts(
    posts: &[FenceClothPostDef],
    post_style: RetailFenceStyle,
    vertices: &mut Vec<GpuVertex>,
    indices: &mut Vec<u32>,
) -> (u32, u32, Vec3, Vec3) {
    let vstart_len = vertices.len();
    let istart_len = indices.len();
    let mut v_local = 0u32;
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);

    for post in posts {
        let foot = post.foot;
        let top = foot + Vec3::Y * FENCE_POST_HEIGHT;
        push_post_quads(foot, top, post.color, post_style, vertices, &mut bmin, &mut bmax);
        for _ in 0..4 {
            indices.extend_from_slice(&[
                v_local,
                v_local + 1,
                v_local + 2,
                v_local,
                v_local + 2,
                v_local + 3,
            ]);
            v_local += 4;
        }
    }

    (
        (vertices.len() - vstart_len) as u32,
        (indices.len() - istart_len) as u32,
        bmin,
        bmax,
    )
}

fn push_post_quads(
    foot: Vec3,
    top: Vec3,
    col: [f32; 4],
    post_style: RetailFenceStyle,
    out: &mut Vec<GpuVertex>,
    bmin: &mut Vec3,
    bmax: &mut Vec3,
) {
    let up = (top - foot).normalize_or(Vec3::Y);
    let ref_axis = if up.x.abs() < 0.9 { Vec3::X } else { Vec3::Z };
    let side_a = up.cross(ref_axis).normalize_or(Vec3::Z);
    let side_b = side_a.cross(up).normalize_or(Vec3::X);

    let offsets = [
        (-side_b - side_a) * FENCE_POST_ROD_HW,
        (side_b - side_a) * FENCE_POST_ROD_HW,
        (side_b + side_a) * FENCE_POST_ROD_HW,
        (-side_b + side_a) * FENCE_POST_ROD_HW,
    ];
    let normals = [
        (-side_a).to_array(),
        side_b.to_array(),
        side_a.to_array(),
        (-side_b).to_array(),
    ];

    for side in 0..4 {
        let a = offsets[side];
        let b = offsets[(side + 1) % 4];
        let pts = [foot + a, top + a, top + b, foot + b];
        for p in pts {
            *bmin = bmin.min(p);
            *bmax = bmax.max(p);
        }
        let (pu0, pu1) = if side % 2 == 0 {
            (post_style.u0, post_style.u1)
        } else {
            (post_style.u1, post_style.u0)
        };
        let uvs = [
            [pu0, post_style.v1],
            [pu0, post_style.v0],
            [pu1, post_style.v0],
            [pu1, post_style.v1],
        ];
        for k in 0..4 {
            out.push(GpuVertex {
                position: pts[k].to_array(),
                normal: normals[side],
                color: col,
                uv0: uvs[k],
                uv1: uvs[k],
                uv2: uvs[k],
                uv3: uvs[k],
                weights: [0.0, 0.0],
            });
        }
    }
}

#[inline]
fn lerp_rgba(a: [f32; 4], b: [f32; 4], t: f32) -> [f32; 4] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
        a[3] + (b[3] - a[3]) * t,
    ]
}

/// Runtime Jakobsen Verlet cloth & tearing simulator owning all `.fnc` chains for a loaded stage.
#[derive(Debug, Clone)]
pub struct FenceClothSim {
    chains: Vec<FenceClothChainDef>,
    active: Vec<Option<ActiveChainState>>,
    sim_time_s: f32,
}

impl FenceClothSim {
    #[must_use]
    pub fn new(chains: Vec<FenceClothChainDef>) -> Self {
        let n = chains.len();
        Self {
            chains,
            active: vec![None; n],
            sim_time_s: 0.0,
        }
    }

    #[must_use]
    pub fn chain_count(&self) -> usize {
        self.chains.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.chains.is_empty()
    }

    /// Returns true if any span in chain `chain_idx` has torn.
    #[must_use]
    pub fn is_chain_torn(&self, chain_idx: usize) -> bool {
        self.active
            .get(chain_idx)
            .and_then(|o| o.as_ref())
            .is_some_and(|st| st.spans.iter().any(|sp| sp.layers.iter().any(|l| l.torn)))
    }

    /// Returns true if any post in chain `chain_idx` has snapped free from its ground anchor.
    #[must_use]
    pub fn is_chain_post_snapped(&self, chain_idx: usize) -> bool {
        self.active
            .get(chain_idx)
            .and_then(|o| o.as_ref())
            .is_some_and(|st| st.posts.iter().any(|p| p.snapped))
    }

    /// Returns true if chain `chain_idx` is currently sleeping (settled, zero CPU/GPU cost).
    #[must_use]
    pub fn is_chain_sleeping(&self, chain_idx: usize) -> bool {
        self.active
            .get(chain_idx)
            .and_then(|o| o.as_ref())
            .is_none_or(|st| st.sleeping)
    }

    /// Returns the maximum particle displacement from rest in chain `chain_idx`.
    #[must_use]
    pub fn max_chain_displacement(&self, chain_idx: usize) -> f32 {
        let Some(Some(st)) = self.active.get(chain_idx) else {
            return 0.0;
        };
        let def = &self.chains[chain_idx];
        let mut max_d = 0.0f32;
        for post in &st.posts {
            max_d = max_d.max(post.foot.distance(post.rest_foot));
            max_d = max_d.max(post.top.distance(post.rest_top));
        }
        for sp in &st.spans {
            let p0 = def.posts[sp.post0].foot;
            let p1 = def.posts[sp.post1].foot;
            for layer in &sp.layers {
                for c in 0..layer.cols {
                    let tc = c as f32 / (layer.cols - 1) as f32;
                    let base = p0.lerp(p1, tc);
                    for r in 0..layer.rows {
                        let tr = r as f32 / (layer.rows - 1) as f32;
                        let y_frac = layer.top_y_frac + (layer.bot_y_frac - layer.top_y_frac) * tr;
                        let rest = base + Vec3::Y * (y_frac * FENCE_POST_HEIGHT);
                        let cur = layer.pos[c * layer.rows + r];
                        max_d = max_d.max(cur.distance(rest));
                    }
                }
            }
        }
        max_d
    }

    /// Resets all disturbed/active chains back to exact rest-pose vertices and returns GPU uploads
    /// to restore VRAM cleanly (for full restart, quick rewind, or replay backward seek).
    pub fn reset(&mut self) -> Vec<FenceVertexUpload> {
        self.sim_time_s = 0.0;
        let mut uploads = Vec::new();
        for (idx, slot) in self.active.iter_mut().enumerate() {
            let Some(st) = slot.take() else {
                continue;
            };
            if !st.ever_disturbed && !st.dirty_gpu {
                continue;
            }
            let def = &self.chains[idx];
            if let Some(di) = def.span_draw_idx
                && def.span_vertex_count > 0
            {
                let mut verts = Vec::with_capacity(def.span_vertex_count as usize);
                let mut dummy_idx = Vec::new();
                let (_, _, bmin, bmax) =
                    emit_rest_fence_spans(&def.posts, def.span_style, &mut verts, &mut dummy_idx);
                if verts.len() == def.span_vertex_count as usize {
                    uploads.push(FenceVertexUpload {
                        draw_idx: di,
                        vertex_start: def.span_vertex_start,
                        vertices: verts,
                        bounds_min: bmin,
                        bounds_max: bmax,
                    });
                }
            }
            if let Some(di) = def.post_draw_idx
                && def.post_vertex_count > 0
            {
                let mut verts = Vec::with_capacity(def.post_vertex_count as usize);
                let mut dummy_idx = Vec::new();
                let (_, _, bmin, bmax) =
                    emit_rest_fence_posts(&def.posts, def.post_style, &mut verts, &mut dummy_idx);
                if verts.len() == def.post_vertex_count as usize {
                    uploads.push(FenceVertexUpload {
                        draw_idx: di,
                        vertex_start: def.post_vertex_start,
                        vertices: verts,
                        bounds_min: bmin,
                        bounds_max: bmax,
                    });
                }
            }
        }
        uploads
    }

    /// Advances all active/nearby `.fnc` cloth chains by `dt` seconds against optional `car` OBB
    /// and world-space `wind_render` vector, returning `(report, vertex_uploads)`.
    pub fn step(
        &mut self,
        dt: f32,
        car: Option<&FenceCarCollider>,
        wind_render: Vec3,
    ) -> (FenceClothStepReport, Vec<FenceVertexUpload>) {
        let mut report = FenceClothStepReport::default();
        let mut uploads = Vec::new();
        if self.chains.is_empty() || !dt.is_finite() || dt <= 0.0 {
            return (report, uploads);
        }

        let safe_dt = dt.clamp(0.0, 0.05);
        let safe_wind = if wind_render.is_finite() {
            wind_render.clamp(Vec3::splat(-25.0), Vec3::splat(25.0))
        } else {
            Vec3::ZERO
        };

        let substeps = ((safe_dt / FENCE_FIXED_DT).ceil() as usize).clamp(1, FENCE_MAX_SUBSTEPS);
        let step_dt = safe_dt / (substeps as f32);
        let damping = FENCE_VERLET_DAMPING_60HZ.powf(step_dt * 60.0);

        let car_aabb = car.and_then(|c| {
            if !c.center_render.is_finite()
                || !c.half_extents.is_finite()
                || !c.vel_render.is_finite()
            {
                return None;
            }
            let r = c.half_extents.length() + c.vel_render.length() * safe_dt + 0.35;
            Some((c.center_render - Vec3::splat(r), c.center_render + Vec3::splat(r)))
        });

        for idx in 0..self.chains.len() {
            let def = &self.chains[idx];
            if def.posts.len() < 2 {
                continue;
            }

            let car_near_chain = car_aabb.is_some_and(|(cmin, cmax)| {
                let pad = Vec3::splat(1.2);
                aabb_overlaps(cmin, cmax, def.rest_bounds_min - pad, def.rest_bounds_max + pad)
            });

            let car_dist = car
                .map(|c| {
                    let center = (def.rest_bounds_min + def.rest_bounds_max) * 0.5;
                    let half = (def.rest_bounds_max - def.rest_bounds_min) * 0.5;
                    let d = (c.center_render - center).abs() - half;
                    d.max(Vec3::ZERO).length()
                })
                .unwrap_or(f32::INFINITY);

            let wind_mag = safe_wind.length();
            let wants_wind_flutter = !def.is_barbed_wire
                && wind_mag > 0.25
                && car_dist <= FENCE_WIND_RADIUS_M;

            // Lazy pool allocation on first car overlap or close wind flutter.
            if self.active[idx].is_none() {
                if car_near_chain || wants_wind_flutter {
                    self.active[idx] = Some(ActiveChainState::from_def(def));
                } else {
                    continue;
                }
            }

            // Free untouched chains that have moved far away (> 100 m retail radius).
            if let Some(st) = &self.active[idx]
                && !st.ever_disturbed
                && car_dist > FENCE_ACTIVE_RADIUS_M
            {
                self.active[idx] = None;
                continue;
            }

            let st = self.active[idx].as_mut().expect("active chain present");
            if car_near_chain || wants_wind_flutter {
                st.sleeping = false;
                st.quiet_steps = 0;
            }
            if st.sleeping {
                continue;
            }

            report.active_chains += 1;
            let mut max_step_disp_sq = 0.0f32;
            let mut had_car_contact = false;

            for s in 0..substeps {
                let t_now = self.sim_time_s + (s as f32 + 1.0) * step_dt;
                let (step_torn, step_snapped, step_disp_sq, step_contact) = step_active_chain(
                    def,
                    st,
                    step_dt,
                    damping,
                    t_now,
                    car.filter(|_| car_near_chain),
                    safe_wind,
                );
                report.torn_tape_count += step_torn;
                report.snapped_post_count += step_snapped;
                max_step_disp_sq = max_step_disp_sq.max(step_disp_sq);
                had_car_contact |= step_contact;
            }

            // Retail `0x00609060`: compares squared displacement against `0.002 * dt` (not squared!).
            let sleep_thresh = 0.002 * step_dt;
            if !had_car_contact && !wants_wind_flutter && max_step_disp_sq <= sleep_thresh {
                st.quiet_steps = st.quiet_steps.saturating_add(1);
                if st.quiet_steps >= 15 {
                    st.sleeping = true;
                }
            } else {
                st.quiet_steps = 0;
            }

            st.dirty_gpu = true;
            report.dirty_chains += 1;

            if let Some(di) = def.span_draw_idx
                && def.span_vertex_count > 0
            {
                let (verts, bmin, bmax) = emit_live_span_vertices(def, st);
                if verts.len() == def.span_vertex_count as usize
                    && bmin.is_finite()
                    && bmax.is_finite()
                {
                    uploads.push(FenceVertexUpload {
                        draw_idx: di,
                        vertex_start: def.span_vertex_start,
                        vertices: verts,
                        bounds_min: bmin,
                        bounds_max: bmax,
                    });
                }
            }
            if let Some(di) = def.post_draw_idx
                && def.post_vertex_count > 0
            {
                let (verts, bmin, bmax) = emit_live_post_vertices(def, st);
                if verts.len() == def.post_vertex_count as usize
                    && bmin.is_finite()
                    && bmax.is_finite()
                {
                    uploads.push(FenceVertexUpload {
                        draw_idx: di,
                        vertex_start: def.post_vertex_start,
                        vertices: verts,
                        bounds_min: bmin,
                        bounds_max: bmax,
                    });
                }
            }
        }

        self.sim_time_s += safe_dt;
        (report, uploads)
    }
}

impl ActiveChainState {
    fn from_def(def: &FenceClothChainDef) -> Self {
        let posts: Vec<PostState> = def
            .posts
            .iter()
            .map(|p| {
                let top = p.foot + Vec3::Y * FENCE_POST_HEIGHT;
                PostState {
                    rest_foot: p.foot,
                    rest_top: top,
                    foot: p.foot,
                    old_foot: p.foot,
                    top,
                    old_top: top,
                    snapped: false,
                }
            })
            .collect();

        let cols = def.span_style.cols.max(2) as usize;
        let rows = def.span_style.rows.max(2) as usize;
        let layer_count = def.span_style.layers.max(1) as usize;

        let mut spans = Vec::new();
        for (i, p0_def) in def.posts.iter().enumerate() {
            if !p0_def.valid_span_to_next || i + 1 >= def.posts.len() {
                continue;
            }
            let p0 = p0_def.foot;
            let p1 = def.posts[i + 1].foot;
            let span_len = p0.distance(p1).max(0.05);
            let rest_dx = span_len / (cols - 1) as f32;
            let rest_dy = def.span_style.band_height / (rows - 1) as f32;
            let rest_diag = (rest_dx * rest_dx + rest_dy * rest_dy).sqrt();

            let mut layers = Vec::with_capacity(layer_count);
            for l in 0..layer_count {
                let top_y = FENCE_SPAN_TOP_Y - (l as f32) * def.span_style.layer_step;
                let bot_y = top_y - def.span_style.band_height;
                let top_y_frac = (top_y / FENCE_POST_HEIGHT).clamp(0.0, 1.0);
                let bot_y_frac = (bot_y / FENCE_POST_HEIGHT).clamp(0.0, 1.0);
                let mut pos = Vec::with_capacity(cols * rows);
                for c in 0..cols {
                    let tc = c as f32 / (cols - 1) as f32;
                    let base = p0.lerp(p1, tc);
                    for r in 0..rows {
                        let tr = r as f32 / (rows - 1) as f32;
                        let y = top_y + (bot_y - top_y) * tr;
                        pos.push(base + Vec3::Y * y);
                    }
                }
                let old_pos = pos.clone();
                layers.push(SpanLayerState {
                    cols,
                    rows,
                    top_y_frac,
                    bot_y_frac,
                    pos,
                    old_pos,
                    rest_dx,
                    rest_dy,
                    rest_diag,
                    torn: false,
                    tear_col: usize::MAX,
                    disturbed: false,
                });
            }

            let mut aabb_min = p0.min(p1);
            let mut aabb_max = p0.max(p1) + Vec3::Y * FENCE_POST_HEIGHT;
            aabb_min -= Vec3::splat(0.35);
            aabb_max += Vec3::splat(0.35);
            spans.push(SpanState {
                post0: i,
                post1: i + 1,
                layers,
                aabb_min,
                aabb_max,
            });
        }

        Self {
            posts,
            spans,
            sleeping: false,
            quiet_steps: 0,
            ever_disturbed: false,
            dirty_gpu: false,
        }
    }
}

fn step_active_chain(
    def: &FenceClothChainDef,
    st: &mut ActiveChainState,
    dt: f32,
    damping: f32,
    t_now: f32,
    car: Option<&FenceCarCollider>,
    wind: Vec3,
) -> (u32, u32, f32, bool) {
    let mut torn_count = 0u32;
    let mut snapped_count = 0u32;
    let mut max_disp_sq = 0.0f32;
    let mut had_contact = false;
    let dt2 = dt * dt;

    // 1. Update posts (intact flex/snap + snapped tumbling rigid rods).
    for post in &mut st.posts {
        if post.snapped {
            let vf = (post.foot - post.old_foot) * damping;
            let vt = (post.top - post.old_top) * damping;
            post.old_foot = post.foot;
            post.old_top = post.top;
            let grav = Vec3::new(0.0, FENCE_GRAVITY_Y * dt2, 0.0);
            post.foot += vf + grav;
            post.top += vt + grav;
        } else {
            // Intact post gently returns toward its ground anchor when undisturbed.
            let vf = (post.foot - post.old_foot) * 0.72;
            let vt = (post.top - post.old_top) * 0.72;
            post.old_foot = post.foot;
            post.old_top = post.top;
            post.foot += vf + (post.rest_foot - post.foot) * 0.25;
            post.top += vt + (post.rest_top - post.top) * 0.25;
        }

        // Car OBB collision against post rod sample points (foot, mid, top).
        if let Some(c) = car {
            if let Some(pushed) = push_point_out_of_obb(post.foot, c, dt) {
                post.foot = pushed;
                had_contact = true;
                st.ever_disturbed = true;
            }
            if let Some(pushed) = push_point_out_of_obb(post.top, c, dt) {
                post.top = pushed;
                had_contact = true;
                st.ever_disturbed = true;
            }
            let mid = (post.foot + post.top) * 0.5;
            if let Some(pushed) = push_point_out_of_obb(mid, c, dt) {
                let delta = pushed - mid;
                post.foot += delta * 0.5;
                post.top += delta * 0.5;
                had_contact = true;
                st.ever_disturbed = true;
            }
        }

        // Check retail post ground-anchor snap threshold (`|Δ| > 0.50 m`, `[0x730888] = 0.25`).
        if !post.snapped {
            let df = post.foot.distance(post.rest_foot);
            let dt_top = post.top.distance(post.rest_top);
            if df > FENCE_POST_SNAP_DISP_M || dt_top > FENCE_POST_SNAP_DISP_M {
                post.snapped = true;
                st.ever_disturbed = true;
                snapped_count += 1;
            }
        }

        // Rigid 1.1 m post rod constraint (2 iterations).
        for _ in 0..2 {
            let delta = post.top - post.foot;
            let len_sq = delta.length_squared();
            let target_sq = FENCE_POST_HEIGHT * FENCE_POST_HEIGHT;
            let corr = delta * (0.5 - target_sq / (len_sq + target_sq + 1e-6));
            if post.snapped {
                post.foot += corr;
                post.top -= corr;
            } else {
                // Keep foot softly tethered near rest_foot while intact.
                post.foot += corr * 0.25;
                post.top -= corr * 0.75;
            }
        }

        // Ground-plane bounce & -0.8 friction on snapped posts (`RBR!0x00609720`).
        let floor_y = post.rest_foot.y + FENCE_POST_ROD_HW;
        if post.foot.y < floor_y {
            post.foot.y = floor_y;
            let v = post.foot - post.old_foot;
            post.old_foot = post.foot - Vec3::new(v.x * 0.20, 0.0, v.z * 0.20);
        }
        if post.top.y < floor_y {
            post.top.y = floor_y;
            let v = post.top - post.old_top;
            post.old_top = post.top - Vec3::new(v.x * 0.20, 0.0, v.z * 0.20);
        }

        max_disp_sq = max_disp_sq
            .max((post.foot - post.old_foot).length_squared())
            .max((post.top - post.old_top).length_squared());
    }

    // 2. Update span cloth ribbons attached to adjacent posts.
    let car_obb_bounds = car.map(|c| {
        let r = c.half_extents.length() + c.vel_render.length() * dt + 0.35;
        (c.center_render - Vec3::splat(r), c.center_render + Vec3::splat(r))
    });

    for span in &mut st.spans {
        let p0_foot = st.posts[span.post0].foot;
        let p0_top = st.posts[span.post0].top;
        let p1_foot = st.posts[span.post1].foot;
        let p1_top = st.posts[span.post1].top;
        let p0_moved = st.posts[span.post0].snapped
            || p0_foot.distance_squared(st.posts[span.post0].rest_foot) > 1e-5
            || p0_top.distance_squared(st.posts[span.post0].rest_top) > 1e-5;
        let p1_moved = st.posts[span.post1].snapped
            || p1_foot.distance_squared(st.posts[span.post1].rest_foot) > 1e-5
            || p1_top.distance_squared(st.posts[span.post1].rest_top) > 1e-5;
        let ground_y0 = st.posts[span.post0].rest_foot.y;
        let ground_y1 = st.posts[span.post1].rest_foot.y;

        let span_car_overlap = car_obb_bounds
            .is_some_and(|(cmin, cmax)| aabb_overlaps(cmin, cmax, span.aabb_min, span.aabb_max));

        let mut new_aabb_min = p0_foot.min(p1_foot).min(p0_top).min(p1_top);
        let mut new_aabb_max = p0_foot.max(p1_foot).max(p0_top).max(p1_top);

        for layer in &mut span.layers {
            let cols = layer.cols;
            let rows = layer.rows;
            if p0_moved || p1_moved || span_car_overlap {
                layer.disturbed = true;
                st.ever_disturbed = true;
            }

            // Pin boundary columns `0` and `cols - 1` onto live post rods (`0x00609960`).
            for r in 0..rows {
                let tr = r as f32 / (rows - 1) as f32;
                let y_frac = layer.top_y_frac + (layer.bot_y_frac - layer.top_y_frac) * tr;
                let attach0 = p0_foot.lerp(p0_top, y_frac);
                let attach1 = p1_foot.lerp(p1_top, y_frac);
                layer.pos[r] = attach0;
                layer.old_pos[r] = attach0;
                let last_idx = (cols - 1) * rows + r;
                layer.pos[last_idx] = attach1;
                layer.old_pos[last_idx] = attach1;
            }

            // Barbed wire (`id ∈ {12, 13}`) skips ambient wind & gravity while undisturbed (`0x006080e0`).
            let apply_forces = if def.is_barbed_wire {
                layer.disturbed
            } else {
                layer.disturbed || wind.length_squared() > 0.06
            };

            if apply_forces {
                let grav_y = if def.is_barbed_wire && !p0_moved && !p1_moved && !layer.torn {
                    0.0
                } else if layer.torn || p0_moved || p1_moved {
                    FENCE_GRAVITY_Y
                } else {
                    // Subtle slack sag under gravity on intact cloth when disturbed/fluttering.
                    FENCE_GRAVITY_Y * 0.18
                };

                for c in 1..(cols - 1) {
                    let tc = c as f32 / (cols - 1) as f32;
                    let phase = t_now * 4.2 + tc * std::f32::consts::TAU + (span.post0 as f32) * 1.13;
                    let gust = if def.is_barbed_wire {
                        Vec3::ZERO
                    } else {
                        let wave = 0.55 + 0.45 * phase.sin();
                        wind * (0.45 * wave)
                    };
                    let accel = Vec3::new(gust.x, grav_y + gust.y * 0.25, gust.z);

                    for r in 0..rows {
                        let idx = c * rows + r;
                        let p = layer.pos[idx];
                        let old = layer.old_pos[idx];
                        let next = p + (p - old) * damping + accel * dt2;
                        layer.old_pos[idx] = p;
                        layer.pos[idx] = if next.is_finite() { next } else { p };
                    }
                }
            }

            // Car OBB projection against interior span particles (`0x006091d0`).
            if span_car_overlap
                && let Some(c_obb) = car
            {
                for c in 1..(cols - 1) {
                    for r in 0..rows {
                        let idx = c * rows + r;
                        if let Some(pushed) = push_point_out_of_obb(layer.pos[idx], c_obb, dt) {
                            layer.pos[idx] = pushed;
                            layer.disturbed = true;
                            st.ever_disturbed = true;
                            had_contact = true;
                        }
                    }
                }
            }

            // Jakobsen stick constraints (2 iterations) + retail tape tear test (`|d - L| > 0.20 m`).
            let rest_dx_sq = layer.rest_dx * layer.rest_dx;
            let rest_dy_sq = layer.rest_dy * layer.rest_dy;
            let rest_diag_sq = layer.rest_diag * layer.rest_diag;

            for iter in 0..2 {
                // Horizontal sticks (check tear on tearable intact tape in iteration 0).
                for c in 0..(cols - 1) {
                    if layer.torn && c == layer.tear_col {
                        continue;
                    }
                    let pin_l = c == 0;
                    let pin_r = c + 1 == cols - 1;
                    for r in 0..rows {
                        let i0 = c * rows + r;
                        let i1 = (c + 1) * rows + r;
                        let delta = layer.pos[i1] - layer.pos[i0];
                        let len_sq = delta.length_squared();
                        if iter == 0
                            && def.span_style.tearable
                            && !layer.torn
                            && layer.disturbed
                        {
                            let d = len_sq.sqrt();
                            if (d - layer.rest_dx).abs() > FENCE_TAPE_TEAR_STRETCH_M {
                                layer.torn = true;
                                layer.tear_col = c;
                                torn_count += 1;
                                break;
                            }
                        }
                        if layer.torn && c == layer.tear_col {
                            break;
                        }
                        solve_stick(&mut layer.pos, i0, i1, rest_dx_sq, pin_l, pin_r);
                    }
                }

                // Vertical sticks (keep ribbon band height intact).
                for c in 1..(cols - 1) {
                    for r in 0..(rows - 1) {
                        let i0 = c * rows + r;
                        let i1 = c * rows + r + 1;
                        solve_stick(&mut layer.pos, i0, i1, rest_dy_sq, false, false);
                    }
                }

                // Dual diagonal shear sticks (skip torn column).
                for c in 0..(cols - 1) {
                    if layer.torn && c == layer.tear_col {
                        continue;
                    }
                    let pin_l = c == 0;
                    let pin_r = c + 1 == cols - 1;
                    for r in 0..(rows - 1) {
                        let tl = c * rows + r;
                        let bl = c * rows + r + 1;
                        let tr = (c + 1) * rows + r;
                        let br = (c + 1) * rows + r + 1;
                        solve_stick(&mut layer.pos, tl, br, rest_diag_sq, pin_l, pin_r);
                        solve_stick(&mut layer.pos, bl, tr, rest_diag_sq, pin_l, pin_r);
                    }
                }

                // If non-tearable netting/wire is pulled hard by a car, propagate excess tension
                // back into intact boundary posts so cars snapping through netting pull down posts!
                if !def.span_style.tearable && layer.disturbed {
                    let stretch_l = (layer.pos[rows] - layer.pos[0]).length() - layer.rest_dx;
                    if stretch_l > 0.12 {
                        let pull = (layer.pos[rows] - layer.pos[0]).normalize_or(Vec3::ZERO)
                            * (stretch_l * 0.55);
                        st.posts[span.post0].top += pull;
                        st.posts[span.post0].foot += pull * 0.45;
                    }
                    let last_in = (cols - 2) * rows;
                    let last_pin = (cols - 1) * rows;
                    let stretch_r = (layer.pos[last_in] - layer.pos[last_pin]).length() - layer.rest_dx;
                    if stretch_r > 0.12 {
                        let pull = (layer.pos[last_in] - layer.pos[last_pin])
                            .normalize_or(Vec3::ZERO)
                            * (stretch_r * 0.55);
                        st.posts[span.post1].top += pull;
                        st.posts[span.post1].foot += pull * 0.45;
                    }
                }
            }

            // Re-enforce ground clearance & track live bounds / sleep energy.
            for c in 0..cols {
                let tc = c as f32 / (cols - 1) as f32;
                let floor_y = ground_y0 + (ground_y1 - ground_y0) * tc + 0.02;
                for r in 0..rows {
                    let idx = c * rows + r;
                    if c > 0 && c < cols - 1 && layer.pos[idx].y < floor_y {
                        layer.pos[idx].y = floor_y;
                        let v = layer.pos[idx] - layer.old_pos[idx];
                        layer.old_pos[idx] = layer.pos[idx] - Vec3::new(v.x * 0.20, 0.0, v.z * 0.20);
                    }
                    let p = layer.pos[idx];
                    if p.is_finite() {
                        new_aabb_min = new_aabb_min.min(p);
                        new_aabb_max = new_aabb_max.max(p);
                    }
                    max_disp_sq = max_disp_sq.max((p - layer.old_pos[idx]).length_squared());
                }
            }
        }

        span.aabb_min = new_aabb_min - Vec3::splat(0.35);
        span.aabb_max = new_aabb_max + Vec3::splat(0.35);
    }

    (torn_count, snapped_count, max_disp_sq, had_contact)
}

#[inline]
fn solve_stick(
    pos: &mut [Vec3],
    i0: usize,
    i1: usize,
    rest_sq: f32,
    pin0: bool,
    pin1: bool,
) {
    if pin0 && pin1 {
        return;
    }
    let delta = pos[i1] - pos[i0];
    let len_sq = delta.length_squared();
    // Safe Jakobsen sqrt-free relaxation (`RBR!0x006088a8`, guarded against 0/0).
    let factor = 0.5 - rest_sq / (len_sq + rest_sq + 1e-6);
    if !factor.is_finite() {
        return;
    }
    if pin0 {
        pos[i1] -= delta * (factor * 2.0);
    } else if pin1 {
        pos[i0] += delta * (factor * 2.0);
    } else {
        let corr = delta * factor;
        pos[i0] += corr;
        pos[i1] -= corr;
    }
}

/// Projects `world_pt` outside `car`'s oriented bounding box if penetrating, adding a small
/// car-velocity sweep impulse (`RBR!0x006091d0`).
#[inline]
fn push_point_out_of_obb(world_pt: Vec3, car: &FenceCarCollider, dt: f32) -> Option<Vec3> {
    let rel = world_pt - car.center_render;
    let local = car.rot_render.transpose() * rel;
    let pad = 0.05;
    let hx = car.half_extents.x + pad;
    let hy = car.half_extents.y + pad;
    let hz = car.half_extents.z + pad;
    if local.x.abs() > hx || local.y.abs() > hy || local.z.abs() > hz {
        return None;
    }

    let dx = hx - local.x.abs();
    let dy = hy - local.y.abs();
    let dz = hz - local.z.abs();
    let mut pushed_local = local;
    if dx <= dy && dx <= dz {
        pushed_local.x = if local.x >= 0.0 { hx } else { -hx };
    } else if dz <= dy {
        pushed_local.z = if local.z >= 0.0 { hz } else { -hz };
    } else {
        pushed_local.y = if local.y >= 0.0 { hy } else { -hy };
    }
    let world_out = car.center_render + car.rot_render * pushed_local + car.vel_render * (dt * 0.5);
    world_out.is_finite().then_some(world_out)
}

#[inline]
fn aabb_overlaps(a_min: Vec3, a_max: Vec3, b_min: Vec3, b_max: Vec3) -> bool {
    a_min.x <= b_max.x
        && a_max.x >= b_min.x
        && a_min.y <= b_max.y
        && a_max.y >= b_min.y
        && a_min.z <= b_max.z
        && a_max.z >= b_min.z
}

fn emit_live_span_vertices(
    def: &FenceClothChainDef,
    st: &ActiveChainState,
) -> (Vec<GpuVertex>, Vec3, Vec3) {
    let style = def.span_style;
    let mut out = Vec::with_capacity(def.span_vertex_count as usize);
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);

    for span in &st.spans {
        let c0 = def.posts[span.post0].color;
        let c1 = def.posts[span.post1].color;
        for layer in &span.layers {
            let cols = layer.cols;
            let rows = layer.rows;
            for c in 0..(cols - 1) {
                let tc0 = c as f32 / (cols - 1) as f32;
                let tc1 = (c + 1) as f32 / (cols - 1) as f32;
                let u0 = style.u0 + (style.u1 - style.u0) * tc0;
                let u1 = style.u0 + (style.u1 - style.u0) * tc1;
                let col_l = lerp_rgba(c0, c1, tc0);
                let col_r = lerp_rgba(c0, c1, tc1);
                let is_torn_gap = layer.torn && c == layer.tear_col;

                for r in 0..(rows - 1) {
                    let tr_top = r as f32 / (rows - 1) as f32;
                    let tr_bot = (r + 1) as f32 / (rows - 1) as f32;
                    let v_top = style.v0 + (style.v1 - style.v0) * tr_top;
                    let v_bot = style.v0 + (style.v1 - style.v0) * tr_bot;

                    let (pts, normal) = if is_torn_gap {
                        // Retail `0x0060665a`: skip torn column by collapsing its quad to zero area
                        // in-place (zero index-buffer mutation!).
                        let p = layer.pos[c * rows + r];
                        ([p, p, p, p], [0.0, 1.0, 0.0])
                    } else {
                        let p_tl = layer.pos[c * rows + r];
                        let p_bl = layer.pos[c * rows + r + 1];
                        let p_tr = layer.pos[(c + 1) * rows + r];
                        let p_br = layer.pos[(c + 1) * rows + r + 1];
                        let n = (p_tr - p_tl)
                            .cross(p_bl - p_tl)
                            .normalize_or(Vec3::Y)
                            .to_array();
                        ([p_bl, p_tl, p_tr, p_br], n)
                    };
                    let uvs = [[u0, v_bot], [u0, v_top], [u1, v_top], [u1, v_bot]];
                    let vcols = [col_l, col_l, col_r, col_r];
                    for k in 0..4 {
                        if !is_torn_gap && pts[k].is_finite() {
                            bmin = bmin.min(pts[k]);
                            bmax = bmax.max(pts[k]);
                        }
                        out.push(GpuVertex {
                            position: pts[k].to_array(),
                            normal,
                            color: vcols[k],
                            uv0: uvs[k],
                            uv1: uvs[k],
                            uv2: uvs[k],
                            uv3: uvs[k],
                            weights: [0.0, 0.0],
                        });
                    }
                }
            }
        }
    }

    (out, bmin, bmax)
}

fn emit_live_post_vertices(
    def: &FenceClothChainDef,
    st: &ActiveChainState,
) -> (Vec<GpuVertex>, Vec3, Vec3) {
    let mut out = Vec::with_capacity(def.post_vertex_count as usize);
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);

    for (post_def, post_st) in def.posts.iter().zip(st.posts.iter()) {
        push_post_quads(
            post_st.foot,
            post_st.top,
            post_def.color,
            def.post_style,
            &mut out,
            &mut bmin,
            &mut bmax,
        );
    }

    (out, bmin, bmax)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::fnc::RETAIL_FENCE_STYLES;

    fn build_single_span_sim(style_idx: usize, span_len: f32) -> FenceClothSim {
        let posts = vec![
            FenceClothPostDef {
                foot: Vec3::new(-span_len * 0.5, 0.0, 0.0),
                color: [1.0; 4],
                valid_span_to_next: true,
            },
            FenceClothPostDef {
                foot: Vec3::new(span_len * 0.5, 0.0, 0.0),
                color: [1.0; 4],
                valid_span_to_next: false,
            },
        ];
        let span_style = RETAIL_FENCE_STYLES[style_idx];
        let post_style = RETAIL_FENCE_STYLES[4];
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        let (sv, _, smin, smax) = emit_rest_fence_spans(&posts, span_style, &mut verts, &mut inds);
        let pv_start = verts.len() as u32;
        let (pv, _, pmin, pmax) = emit_rest_fence_posts(&posts, post_style, &mut verts, &mut inds);
        FenceClothSim::new(vec![FenceClothChainDef {
            span_style,
            post_style,
            is_barbed_wire: matches!(style_idx, 12 | 13),
            posts,
            span_draw_idx: Some(0),
            span_vertex_start: 0,
            span_vertex_count: sv,
            post_draw_idx: Some(1),
            post_vertex_start: pv_start,
            post_vertex_count: pv,
            rest_bounds_min: smin.min(pmin),
            rest_bounds_max: smax.max(pmax),
        }])
    }

    #[test]
    fn fnc_tape_tears_droops_and_resets_cleanly() {
        let mut sim = build_single_span_sim(0, 3.0);
        // Drive a car OBB straight through the center of the 3 m tape at 15 m/s in +Z.
        let mut torn_events = 0u32;
        for step in 0..35 {
            let z = -1.5 + (step as f32) * (15.0 / 60.0);
            let car = FenceCarCollider {
                center_render: Vec3::new(0.0, 0.7, z),
                rot_render: Mat3::IDENTITY,
                half_extents: Vec3::new(0.9, 0.65, 2.0),
                vel_render: Vec3::new(0.0, 0.0, 15.0),
            };
            let (rep, uploads) = sim.step(1.0 / 60.0, Some(&car), Vec3::new(1.5, 0.0, 0.5));
            torn_events += rep.torn_tape_count;
            for up in &uploads {
                assert!(up.vertices.iter().all(|v| Vec3::from(v.position).is_finite()));
            }
        }
        assert!(sim.is_chain_torn(0) && torn_events >= 1, "rally tape must tear under car impact");

        // Let the torn ribbon ends droop under gravity and eventually sleep with car far away.
        let far_car = FenceCarCollider {
            center_render: Vec3::new(0.0, 0.7, 250.0),
            rot_render: Mat3::IDENTITY,
            half_extents: Vec3::new(0.9, 0.65, 2.0),
            vel_render: Vec3::ZERO,
        };
        let mut last_span_verts = Vec::new();
        for _ in 0..360 {
            let (_, uploads) = sim.step(1.0 / 60.0, Some(&far_car), Vec3::ZERO);
            if let Some(sp) = uploads.iter().find(|u| u.draw_idx == 0) {
                last_span_verts = sp.vertices.clone();
            }
        }
        assert!(
            sim.max_chain_displacement(0) > 0.25,
            "torn tape tails must droop noticeably under gravity"
        );
        // Verify the torn column collapsed to a zero-area degenerate quad (`v0 == v1 == v2 == v3`).
        let has_zero_area_quad = last_span_verts
            .as_chunks::<4>()
            .0
            .iter()
            .any(|q| q[0].position == q[1].position && q[1].position == q[2].position);
        assert!(has_zero_area_quad, "torn tape column must collapse to degenerate quad");
        assert!(sim.is_chain_sleeping(0), "settled torn tape must enter sleep state");

        // Reset restores bit-identical rest vertices.
        let reset_uploads = sim.reset();
        assert!(!sim.is_chain_torn(0));
        let rest_span = reset_uploads.iter().find(|u| u.draw_idx == 0).expect("rest span upload");
        let mut expected = Vec::new();
        let mut dummy = Vec::new();
        emit_rest_fence_spans(
            &sim.chains[0].posts,
            sim.chains[0].span_style,
            &mut expected,
            &mut dummy,
        );
        assert_eq!(rest_span.vertices.len(), expected.len());
        for (a, b) in rest_span.vertices.iter().zip(expected.iter()) {
            assert_eq!(a.position, b.position);
        }
    }

    #[test]
    fn fnc_net_never_tears_and_snaps_post_while_barbed_wire_ignores_ambient_wind() {
        // 1. Crowd netting (`style = 2`, non-tearable): stretches over car and snaps post free.
        let mut net_sim = build_single_span_sim(2, 3.0);
        for step in 0..35 {
            let z = -1.5 + (step as f32) * (14.0 / 60.0);
            let car = FenceCarCollider {
                center_render: Vec3::new(-1.2, 0.7, z),
                rot_render: Mat3::IDENTITY,
                half_extents: Vec3::new(0.9, 0.65, 2.0),
                vel_render: Vec3::new(0.0, 0.0, 14.0),
            };
            net_sim.step(1.0 / 60.0, Some(&car), Vec3::ZERO);
        }
        assert!(!net_sim.is_chain_torn(0), "FENCE_NET must never tear");
        assert!(
            net_sim.is_chain_post_snapped(0),
            "driving through FENCE_NET post must snap ground anchor (>0.50 m)"
        );

        // 2. Barbed wire (`style = 12`): ignores ambient wind before car contact.
        let mut wire_sim = build_single_span_sim(12, 3.0);
        let nearby_car = FenceCarCollider {
            center_render: Vec3::new(0.0, 0.7, 15.0),
            rot_render: Mat3::IDENTITY,
            half_extents: Vec3::new(0.9, 0.65, 2.0),
            vel_render: Vec3::ZERO,
        };
        for _ in 0..60 {
            wire_sim.step(1.0 / 60.0, Some(&nearby_car), Vec3::new(0.0, 0.0, 12.0));
        }
        assert!(
            wire_sim.max_chain_displacement(0) < 1e-5,
            "barbed wire must ignore ambient wind prior to car impact"
        );

        // 3. Extreme / invalid dt and wind never produce NaN/Inf.
        for bad_dt in [0.0, -1.0, f32::NAN, f32::INFINITY, 10.0] {
            let (_, uploads) = net_sim.step(bad_dt, Some(&nearby_car), Vec3::splat(f32::NAN));
            for up in uploads {
                assert!(up.vertices.iter().all(|v| Vec3::from(v.position).is_finite()));
                assert!(up.vertices.iter().all(|v| Vec3::from(v.normal).is_finite()));
            }
        }
    }
}
