//! Phase 6 Track 1 Subsystem 2 verification tests:
//! 1. Shipped `Generic/PC_Generic_{640,800,1024,1280}.bnk` + `PC_*_01.dds` pacenote icon decoding
//!    and procedural SDF fallback when `game_root` is absent.
//! 2. 244-glyph `DejaVuSans.ttf` SDF font atlas baking, tabular digit parity, diacritics/symbol
//!    coverage, and proportional `truncate_to_width` invariant.
//! 3. 16-icon taxonomy mapping, horizontal UV mirror symmetry, modifier flag decoding, and
//!    `rbr-gameplay` `PaceNoteLink` (`INTO`/`ONTO`/`AND`) scheduling.
//! 4. Headless GPU visual regression renders (`1280×720` and `2560×1440` HiDPI) verifying distinct
//!    pacenote icon silhouettes, Left/Right mirror symmetry, contrast-safe icon wells, and smooth
//!    anti-aliased SDF typography edges.

use std::path::PathBuf;

use rbr_formats::pacenote::flags as pn_flags;
use rbr_render::{
    Camera, FONT_ATLAS_SIZE, HudDashMode, HudIconAtlas, HudNoteDirection, HudNoteSeverity,
    HudPacenoteDisplay, HudPacenoteIcon, HudPacenoteLink, HudPacenoteModifiers, HudState,
    HudWarnings, ICON_ATLAS_SIZE, MenuCarItem, MenuFocusPane, MenuOverlayState, MenuStageItem,
    MenuTab, Renderer, RendererConfig, SceneData, hud_font_atlas, save_png,
};

fn game_root_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn renders_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders")
}

fn count_cell_opaque_pixels(atlas: &HudIconAtlas, icon: HudPacenoteIcon) -> (usize, usize) {
    let idx = icon.cell_index();
    let col = idx % 4;
    let row = idx / 4;
    let cell = ICON_ATLAS_SIZE / 4;
    let x0 = col * cell;
    let y0 = row * cell;
    let mut opaque = 0usize;
    let mut non_black = 0usize;
    for dy in 0..cell {
        for dx in 0..cell {
            let o = (((y0 + dy) * atlas.width + (x0 + dx)) * 4) as usize;
            let [r, g, b, a] = [
                atlas.rgba[o],
                atlas.rgba[o + 1],
                atlas.rgba[o + 2],
                atlas.rgba[o + 3],
            ];
            if a > 32 {
                opaque += 1;
                if r > 20 || g > 20 || b > 20 {
                    non_black += 1;
                }
            }
        }
    }
    (opaque, non_black)
}

#[test]
fn p6_shipped_bnk_dds_pacenote_icons_and_procedural_fallback() {
    // 1. Procedural fallback (`game_root == None`) must populate all 16 cells with crisp alpha icons
    //    and preserve a clean transparent outer gutter so bilinear filtering never bleeds neighbors.
    let proc_atlas = HudIconAtlas::load(None);
    assert_eq!(proc_atlas.width, ICON_ATLAS_SIZE);
    assert_eq!(proc_atlas.height, ICON_ATLAS_SIZE);
    assert_eq!(proc_atlas.shipped_icons_loaded, 0);
    assert_eq!(
        proc_atlas.rgba.len(),
        (ICON_ATLAS_SIZE * ICON_ATLAS_SIZE * 4) as usize
    );

    for icon in HudPacenoteIcon::ALL {
        let (opaque, non_black) = count_cell_opaque_pixels(&proc_atlas, icon);
        assert!(
            opaque >= 400,
            "procedural icon {icon:?} has too few opaque pixels ({opaque})"
        );
        if icon != HudPacenoteIcon::Bridge {
            assert!(
                non_black >= 200,
                "procedural icon {icon:?} has too few colored pixels ({non_black})"
            );
        }
    }
    let _ = save_png(
        renders_dir().join("p6_t1_icon_atlas_procedural.png"),
        proc_atlas.width,
        proc_atlas.height,
        &proc_atlas.rgba,
    );

    // 2. Authentic shipped RSF/RBR banks (`PC_Generic_{640,800,1024,1280}.bnk` + `PC_*_01.dds`).
    let root = game_root_dir();
    let generic_dir = root.join("Generic");
    if !generic_dir.join("PC_Generic_1280.bnk").is_file() {
        return;
    }

    let shipped = HudIconAtlas::load(Some(&root));
    assert!(
        shipped.shipped_icons_loaded >= 15,
        "expected >= 15 shipped pacenote icons from Generic/PC_Generic_1280.bnk, got {}",
        shipped.shipped_icons_loaded
    );
    assert_ne!(
        shipped.rgba, proc_atlas.rgba,
        "shipped icon atlas must differ from procedural fallback"
    );

    for bnk in [
        "PC_Generic_640.bnk",
        "PC_Generic_800.bnk",
        "PC_Generic_1024.bnk",
        "PC_Generic_1280.bnk",
    ] {
        let a = HudIconAtlas::load_from_bnk(&generic_dir, bnk);
        assert!(
            a.shipped_icons_loaded >= 15,
            "{bnk} must decode at least 15 sprites (1278..=1292), got {}",
            a.shipped_icons_loaded
        );
        for icon in HudPacenoteIcon::ALL {
            let (opaque, _) = count_cell_opaque_pixels(&a, icon);
            assert!(
                opaque >= 300,
                "{bnk} icon {icon:?} decoded empty (opaque={opaque})"
            );
        }
    }

    let _ = save_png(
        renders_dir().join("p6_t1_icon_atlas_shipped.png"),
        shipped.width,
        shipped.height,
        &shipped.rgba,
    );
}

#[test]
fn p6_sdf_font_atlas_244_glyphs_tabular_digits_and_proportional_truncation() {
    let atlas = hud_font_atlas();
    assert_eq!(atlas.width, FONT_ATLAS_SIZE);
    assert_eq!(atlas.height, FONT_ATLAS_SIZE);
    assert_eq!(atlas.pixels.len(), (FONT_ATLAS_SIZE * FONT_ATLAS_SIZE) as usize);
    assert_eq!(
        atlas.glyph_count(),
        347,
        "expected exactly 347 baked SDF glyphs (95 ASCII + 96 Latin-1 + 42 CEE/Latin-Ext + 18 symbols + 96 Cyrillic)"
    );

    // Smooth SDF gradient check: must contain exterior (0), interior (>128), and smooth ramp texels.
    let mut zero_px = 0usize;
    let mut inside_px = 0usize;
    let mut ramp_px = 0usize;
    for &b in &atlas.pixels {
        if b == 0 {
            zero_px += 1;
        } else {
            if b > 128 {
                inside_px += 1;
            }
            if b < 255 {
                ramp_px += 1;
            }
        }
    }
    // Save top 512x256 crop of SDF atlas to out/renders for visual verification.
    let mut atlas_rgba = vec![0u8; (512 * 256 * 4) as usize];
    for y in 0..256u32 {
        for x in 0..512u32 {
            let v = atlas.pixels[(y * atlas.width + x) as usize];
            let o = ((y * 512 + x) * 4) as usize;
            atlas_rgba[o] = v;
            atlas_rgba[o + 1] = v;
            atlas_rgba[o + 2] = v;
            atlas_rgba[o + 3] = 255;
        }
    }
    let _ = save_png(renders_dir().join("p6_t1_sdf_font_atlas_crop.png"), 512, 256, &atlas_rgba);
    assert!(
        zero_px > 100_000 && inside_px > 40_000 && ramp_px > 50_000,
        "unexpected SDF histogram: zero={zero_px}, inside={inside_px}, ramp={ramp_px}"
    );

    // Regression guard: hollow center of `'O'` must remain deep exterior (`< 40`), never
    // polluted by scanline float residue (`~1e-7` -> `121`) or EDT INF overflow streaks.
    let o_glyph = atlas.get_exact('O').expect("glyph 'O'");
    let cx = (((o_glyph.uv0[0] + o_glyph.uv1[0]) * 0.5) * atlas.width as f32) as u32;
    let cy = (((o_glyph.uv0[1] + o_glyph.uv1[1]) * 0.5) * atlas.height as f32) as u32;
    let o_center = atlas.pixels[(cy * atlas.width + cx) as usize];
    assert!(
        o_center < 40,
        "hollow center of SDF glyph 'O' must be deep exterior (<40), got {o_center}"
    );

    // Exact tabular-monospaced numerals `'0'..='9'` (no horizontal clock/speed jitter).
    let d0_adv = atlas.get_exact('0').expect("digit 0").advance_em;
    for d in '1'..='9' {
        let adv = atlas.get_exact(d).expect("digit").advance_em;
        assert!(
            (adv - d0_adv).abs() < 1e-4,
            "digit '{d}' advance {adv} differed from '0' ({d0_adv})"
        );
    }

    // True proportional typography: `'W'` / `'M'` must be significantly wider than `'i'` / `'l'`.
    let w_adv = atlas.get_exact('W').expect("W").advance_em;
    let i_adv = atlas.get_exact('i').expect("i").advance_em;
    assert!(
        w_adv > i_adv * 2.5,
        "expected proportional DejaVuSans advances (W={w_adv}, i={i_adv})"
    );

    // Diacritics, Cyrillic (full U+0400..=U+045F), extra European punctuation, and arrows must all
    // be baked distinctly (never falling back to '?').
    let qmark = atlas.get_exact('?').expect("?");
    for ch in "ŠČŘŁÁÉÍÓÚÜÖÄÑÇßŐŰĚŮĎŤŇĄĘŚŹŻŃŒœŸ„‚€№|—–…°±×÷←↑→↓АБВГДЕЁЖЗИЙКЛМНОПРСТУФХЦЧШЩЪЫЬЭЮЯабвгдеёжзийклмнопрстуфхцчшщъыьэюя".chars() {
        let g = atlas
            .get_exact(ch)
            .unwrap_or_else(|| panic!("missing baked SDF glyph for '{ch}' (U+{:04X})", ch as u32));
        assert!(g.has_quad, "glyph '{ch}' must have a visible quad");
        assert_ne!(
            g.uv0, qmark.uv0,
            "glyph '{ch}' must not fall back onto '?'"
        );
        assert!(g.uv0[0].is_finite() && g.uv1[1].is_finite() && g.advance_em > 0.0);
    }
    for cp in 0x0400u32..=0x045Fu32 {
        let ch = char::from_u32(cp).unwrap();
        let g = atlas
            .get_exact(ch)
            .unwrap_or_else(|| panic!("missing Cyrillic glyph U+{cp:04X}"));
        assert!(g.has_quad && g.uv0 != qmark.uv0 && g.advance_em > 0.0);
    }

    // Verify 100% glyph coverage across all 8 normalized shipped `bstrings.*` tables in `strings.rbz`.
    let root = game_root_dir();
    if root.join("strings.rbz").is_file() {
        for &code in &rbr_formats::locale::LocaleCode::ALL {
            let tbl = rbr_formats::locale::LocaleStringTable::load_from_game_root(&root, code.ext())
                .unwrap_or_else(|e| panic!("load bstrings.{}: {e}", code.ext()));
            for (key, val) in tbl.iter() {
                for ch in val.chars().chain(val.to_uppercase().chars()) {
                    if ch.is_whitespace() || ch.is_control() || ch == '?' {
                        continue;
                    }
                    let g = atlas.resolve(ch);
                    assert_ne!(
                        g.uv0, qmark.uv0,
                        "unbaked glyph '{ch}' (U+{:04X}) in bstrings.{} key={key}",
                        ch as u32,
                        code.ext()
                    );
                }
            }
        }
    }

    // Proportional truncation invariant across diverse Unicode strings (Czech, Polish, German, Cyrillic).
    let samples = [
        "ŠKODA FABIA RS RALLY2 — BARUM RALLY ZLÍN",
        "RAJD POLSKI ŁÓDŹ / ČESKÝ KRUMLOV (24°C)",
        "SCHNELLRALLYE — FAHRZEUGABSTIMMUNG & ÜBERSTEUERN",
        "БЫСТРОЕ РАЛЛИ — ШКОЛА РАЛЛИ И ПОВТОРЫ (№1 €99)",
        "WWWWWWWWWWWWWWWWWWWWWWWW",
        "iiiiiiiiiiiiiiiiiiiiiiii",
        "THREE LEFT TIGHTENS BAD DON'T CUT OVER CREST",
    ];
    for text in samples {
        for scale in [0.75f32, 1.0, 1.45, 2.25] {
            for max_w in [22.0f32, 48.0, 96.0, 180.0, 320.0] {
                let trunc = atlas.truncate_to_width(text, scale, max_w);
                let measured = atlas.measure_width(&trunc, scale);
                assert!(
                    measured <= max_w + 1e-3,
                    "truncated '{trunc}' (w={measured}) exceeded max_w={max_w} at scale={scale}"
                );
                if atlas.measure_width(text, scale) <= max_w + 1e-4 {
                    assert_eq!(trunc, text);
                }
            }
        }
    }
}

#[test]
fn p6_pacenote_icon_taxonomy_uv_mirror_links_and_modifiers() {
    // 1. Core + extended RBR/RSF note_id -> HudPacenoteIcon mapping.
    let cases = [
        (0u32, HudPacenoteIcon::Hairpin),
        (11, HudPacenoteIcon::Hairpin),
        (1, HudPacenoteIcon::Square90),
        (10, HudPacenoteIcon::Square90),
        (102, HudPacenoteIcon::Hairpin),
        (112, HudPacenoteIcon::Hairpin),
        (2, HudPacenoteIcon::Corner3Tight),
        (9, HudPacenoteIcon::Corner3Tight),
        (3, HudPacenoteIcon::Corner4Medium),
        (8, HudPacenoteIcon::Corner4Medium),
        (4, HudPacenoteIcon::Corner5Fast),
        (7, HudPacenoteIcon::Corner5Fast),
        (5, HudPacenoteIcon::Corner6Easy),
        (6, HudPacenoteIcon::Corner6Easy),
        (12, HudPacenoteIcon::Twisty),
        (378, HudPacenoteIcon::Twisty),
        (14, HudPacenoteIcon::Narrows),
        (15, HudPacenoteIcon::Wideout),
        (16, HudPacenoteIcon::Crest),
        (340, HudPacenoteIcon::Crest),
        (17, HudPacenoteIcon::WaterSplash),
        (388, HudPacenoteIcon::WaterSplash),
        (18, HudPacenoteIcon::Caution),
        (303, HudPacenoteIcon::Caution),
        (304, HudPacenoteIcon::Caution),
        (22, HudPacenoteIcon::Finish),
        (25, HudPacenoteIcon::Flat),
        (26, HudPacenoteIcon::Flat),
        (27, HudPacenoteIcon::Bridge),
        (200, HudPacenoteIcon::Bridge),
        (28, HudPacenoteIcon::Straight),
    ];
    for (id, expected) in cases {
        let got = HudPacenoteIcon::infer(
            Some(id),
            "",
            "",
            HudNoteSeverity::Info,
            HudNoteDirection::None,
        );
        assert_eq!(got, expected, "note_id={id} mapped to wrong icon");
    }

    // 2. Left vs Right UV mirror symmetry (`u0 > u1` when flipped, exact swapped bounds).
    for icon in HudPacenoteIcon::ALL {
        let (n0, n1) = icon.cell_uvs(false);
        let (f0, f1) = icon.cell_uvs(true);
        assert!(n0[0] < n1[0] && n0[1] < n1[1]);
        assert!(f0[0] > f1[0]);
        assert!((f0[0] - n1[0]).abs() < 1e-6);
        assert!((f1[0] - n0[0]).abs() < 1e-6);
        assert!((f0[1] - n0[1]).abs() < 1e-6);
        assert!((f1[1] - n1[1]).abs() < 1e-6);
    }

    // 3. Modifier flag decoding (precedence: tightens_bad > tightens, narrows > widens, dont_cut > cut).
    let mods = HudPacenoteModifiers::from_dls_flags(
        pn_flags::LONG
            | pn_flags::TIGHTENS
            | pn_flags::TIGHTENS_BAD
            | pn_flags::DONT_CUT
            | pn_flags::CUT
            | pn_flags::MAYBE,
    );
    assert!(mods.any());
    assert!(
        mods.long
            && mods.tightens_bad
            && !mods.tightens
            && mods.dont_cut
            && !mods.cut
            && mods.maybe
    );

    // 4. Link label text mapping.
    assert_eq!(HudPacenoteLink::Into.label(), "INTO");
    assert_eq!(HudPacenoteLink::Onto.label(), "ONTO");
    assert_eq!(HudPacenoteLink::And.label(), "AND");
}

fn base_hud(pacenote: Option<HudPacenoteDisplay>) -> HudState {
    HudState {
        stage_name: "BARUM RALLY ZLÍN".to_string(),
        surface_name: "TARMAC".to_string(),
        race_time_text: "01:42.87".to_string(),
        penalty_text: None,
        progress_01: 0.42,
        distance_remaining_m: 3420.0,
        distance_driven_m: 2480.0,
        speed_kmh: 138.0,
        speed_mps: None,
        engine_rpm: 6750.0,
        redline_rpm: 7800.0,
        shift_upshift_rpm: None,
        is_top_gear: false,
        turbo_boost_01: 0.78,
        turbo_pressure_pa: None,
        engine_temp_c: 94.0,
        gear_label: "4".to_string(),
        auto_shift: false,
        throttle: 0.85,
        brake: 0.0,
        handbrake: 0.0,
        steer: -0.22,
        ffb_output: 0.48,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: "COCKPIT".to_string(),
        input_label: "WHEEL".to_string(),
        audio_label: "FMOD".to_string(),
        dash_mode: HudDashMode::Digidash,
        warnings: HudWarnings {
            coolant: rbr_render::HudLampState::Warn,
            ..HudWarnings::default()
        },
        digidash_layout: None,
        minidash_layout: None,
        mechanical_alert: None,
        pause_menu: None,
        stage_results: None,
        pacenote,
        banner: None,
        replay_theater: None,
        pacenote_editor: None,
        hud_config: rbr_render::HudCustomization::default(),
        countdown_overlay: None,
    }
}

fn crop_avg_rgb(rgba: &[u8], w: u32, x0: u32, y0: u32, x1: u32, y1: u32) -> [f64; 3] {
    let mut sum = [0.0f64; 3];
    let mut n = 0usize;
    for y in y0..y1 {
        for x in x0..x1 {
            let o = ((y * w + x) * 4) as usize;
            sum[0] += f64::from(rgba[o]);
            sum[1] += f64::from(rgba[o + 1]);
            sum[2] += f64::from(rgba[o + 2]);
            n += 1;
        }
    }
    let inv = 1.0 / n.max(1) as f64;
    [sum[0] * inv, sum[1] * inv, sum[2] * inv]
}

fn crop_abs_diff(a: &[u8], b: &[u8], w: u32, x0: u32, y0: u32, x1: u32, y1: u32) -> f64 {
    let mut diff = 0.0f64;
    let mut n = 0usize;
    for y in y0..y1 {
        for x in x0..x1 {
            let o = ((y * w + x) * 4) as usize;
            for c in 0..3 {
                diff += (f64::from(a[o + c]) - f64::from(b[o + c])).abs();
            }
            n += 3;
        }
    }
    diff / n.max(1) as f64
}

#[test]
fn p6_hud_sdf_typography_and_pacenote_icons_gpu() {
    let mut scene = SceneData::new();
    let root = game_root_dir();
    if root.join("Generic").is_dir() {
        scene.game_root = Some(root);
    }
    let mut renderer = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 1,
            ..RendererConfig::default()
        },
    )
    .expect("create headless renderer");

    let cam = Camera::look_at(
        glam::Vec3::new(0.0, 2.0, 5.0),
        glam::Vec3::new(0.0, 1.5, 0.0),
        75.0,
    );
    let out_dir = renders_dir();

    // (a) Hairpin Left + DON'T CUT / TIGHTENS BAD / LONG + INTO link at 1280×720.
    let hp_left = HudPacenoteDisplay {
        note_id: Some(0),
        short_code: "1L".to_string(),
        label: "HAIRPIN LEFT LONG TIGHTENS BAD DON'T CUT".to_string(),
        distance_ahead_m: 65.0,
        next_gap_m: None,
        severity: HudNoteSeverity::HairpinOrTight,
        direction: HudNoteDirection::Left,
        icon: Some(HudPacenoteIcon::Hairpin),
        modifiers: HudPacenoteModifiers {
            long: true,
            tightens_bad: true,
            dont_cut: true,
            ..HudPacenoteModifiers::default()
        },
        next_link: Some(HudPacenoteLink::Into),
    };
    renderer.set_hud(Some(base_hud(Some(hp_left.clone()))));
    let img_hp_left = renderer.render_to_rgba8(1280, 720, &cam).expect("render hp left");
    let _ = save_png(
        out_dir.join("p6_t1_hud_hairpin_left_1280.png"),
        1280,
        720,
        &img_hp_left,
    );

    // (b) Hairpin Right (same card, mirrored icon).
    let mut hp_right = hp_left;
    hp_right.note_id = Some(11);
    hp_right.short_code = "1R".to_string();
    hp_right.label = "HAIRPIN RIGHT LONG TIGHTENS BAD DON'T CUT".to_string();
    hp_right.direction = HudNoteDirection::Right;
    renderer.set_hud(Some(base_hud(Some(hp_right))));
    let img_hp_right = renderer.render_to_rgba8(1280, 720, &cam).expect("render hp right");
    let _ = save_png(
        out_dir.join("p6_t1_hud_hairpin_right_1280.png"),
        1280,
        720,
        &img_hp_right,
    );

    // (c) Medium Right + LONG + NEXT 120M.
    let med_right = HudPacenoteDisplay {
        note_id: Some(8),
        short_code: "4R".to_string(),
        label: "FOUR RIGHT LONG".to_string(),
        distance_ahead_m: 110.0,
        next_gap_m: Some(120),
        severity: HudNoteSeverity::Medium,
        direction: HudNoteDirection::Right,
        icon: Some(HudPacenoteIcon::Corner4Medium),
        modifiers: HudPacenoteModifiers {
            long: true,
            ..HudPacenoteModifiers::default()
        },
        next_link: None,
    };
    renderer.set_hud(Some(base_hud(Some(med_right))));
    let img_med_right = renderer.render_to_rgba8(1280, 720, &cam).expect("render med right");
    let _ = save_png(
        out_dir.join("p6_t1_hud_medium_right_1280.png"),
        1280,
        720,
        &img_med_right,
    );

    // (d) Water Splash (pale sky-ice icon well backing).
    let water = HudPacenoteDisplay {
        note_id: Some(17),
        short_code: "WTR".to_string(),
        label: "WATER SPLASH".to_string(),
        distance_ahead_m: 45.0,
        next_gap_m: Some(60),
        severity: HudNoteSeverity::Info,
        direction: HudNoteDirection::None,
        icon: Some(HudPacenoteIcon::WaterSplash),
        modifiers: HudPacenoteModifiers::default(),
        next_link: None,
    };
    renderer.set_hud(Some(base_hud(Some(water))));
    let img_water = renderer.render_to_rgba8(1280, 720, &cam).expect("render water");
    let _ = save_png(
        out_dir.join("p6_t1_hud_water_splash_1280.png"),
        1280,
        720,
        &img_water,
    );

    // Icon well bounds at 1280×720 (`s = 1.0`): card `x = 436, y = 16`, well `x = 443..509, y = 23..85`.
    // Compare interior icon region `450..502, 28..72` (above the bottom-right short_code micro-pill).
    let diff_lr = crop_abs_diff(&img_hp_left, &img_hp_right, 1280, 450, 28, 502, 72);
    assert!(
        diff_lr > 8.0,
        "Hairpin Left vs Hairpin Right must produce clearly mirrored icon pixels (diff={diff_lr:.2})"
    );
    let diff_hp_med = crop_abs_diff(&img_hp_right, &img_med_right, 1280, 450, 28, 502, 72);
    assert!(
        diff_hp_med > 8.0,
        "Hairpin Right vs Medium Right must render distinct icon silhouettes/colors (diff={diff_hp_med:.2})"
    );
    let avg_hp_well = crop_avg_rgb(&img_hp_left, 1280, 446, 26, 506, 82);
    let avg_water_well = crop_avg_rgb(&img_water, 1280, 446, 26, 506, 82);
    assert!(
        avg_water_well[2] > avg_hp_well[2] + 60.0,
        "WaterSplash well must use pale sky-ice backing vs dark slate corner well (water={avg_water_well:?}, hp={avg_hp_well:?})"
    );

    // Anti-aliased SDF edge check: inspect the right text region of the pacenote card
    // (`520..820, 22..44`) and confirm smooth intermediate luminance pixels exist between dark
    // card background (~18) and white SDF text (~245), not purely 1-bit hard staircase.
    let mut aa_pixels = 0usize;
    let mut bright_pixels = 0usize;
    for y in 22u32..44 {
        for x in 520u32..820 {
            let o = ((y * 1280 + x) * 4) as usize;
            let luma = (u32::from(img_hp_left[o])
                + u32::from(img_hp_left[o + 1])
                + u32::from(img_hp_left[o + 2]))
                / 3;
            if luma > 210 {
                bright_pixels += 1;
            } else if (45..=195).contains(&luma) {
                aa_pixels += 1;
            }
        }
    }
    assert!(
        bright_pixels >= 120 && aa_pixels >= 60,
        "SDF text must produce bright interiors ({bright_pixels}) AND smooth anti-aliased edge pixels ({aa_pixels})"
    );

    // (e) HiDPI 2560×1440 render with Bridge (amber sign well) + NARROWS + ONTO.
    let bridge = HudPacenoteDisplay {
        note_id: Some(27),
        short_code: "BRG".to_string(),
        label: "BRIDGE NARROWS".to_string(),
        distance_ahead_m: 38.0,
        next_gap_m: None,
        severity: HudNoteSeverity::Hazard,
        direction: HudNoteDirection::None,
        icon: Some(HudPacenoteIcon::Bridge),
        modifiers: HudPacenoteModifiers {
            narrows: true,
            ..HudPacenoteModifiers::default()
        },
        next_link: Some(HudPacenoteLink::Onto),
    };
    let cam_1440 = Camera::look_at(
        glam::Vec3::new(0.0, 2.0, 5.0),
        glam::Vec3::new(0.0, 1.5, 0.0),
        75.0,
    );
    renderer.set_hud(Some(base_hud(Some(bridge))));
    let img_bridge_1440 = renderer
        .render_to_rgba8(2560, 1440, &cam_1440)
        .expect("render 2560x1440 bridge");
    let _ = save_png(
        out_dir.join("p6_t1_hud_bridge_2560.png"),
        2560,
        1440,
        &img_bridge_1440,
    );
    // At 2560×1440 (`s = 2.0`), card `x = 872, y = 32`, well `x = 886..1018, y = 46..170`.
    let avg_bridge_well = crop_avg_rgb(&img_bridge_1440, 2560, 892, 52, 1012, 164);
    assert!(
        avg_bridge_well[0] > 140.0 && avg_bridge_well[1] > 110.0 && avg_bridge_well[0] > avg_bridge_well[2] + 60.0,
        "Bridge icon well must have warm amber backing (avg={avg_bridge_well:?})"
    );

    // (f) Launcher Menu with Czech/Polish/Hungarian diacritics & symbols at 1280×720.
    renderer.set_hud(None);
    renderer.set_menu(Some(MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: vec![
            MenuStageItem {
                name: "BARUM RALLY ZLÍN — PINDULA".to_string(),
                surface: "TARMAC".to_string(),
                length_text: "9.4 KM".to_string(),
                is_btb: true,
                pb_text: Some("04:51.22".to_string()),
            },
            MenuStageItem {
                name: "RAJD POLSKI ŁÓDŹ — ŠUMPERK".to_string(),
                surface: "GRAVEL".to_string(),
                length_text: "7.8 KM".to_string(),
                is_btb: false,
                pb_text: None,
            },
            MenuStageItem {
                name: "ČESKÝ KRUMLOV — ŐSZI 24°C".to_string(),
                surface: "WET".to_string(),
                length_text: "6.2 KM".to_string(),
                is_btb: true,
                pb_text: None,
            },
        ],
        cars: vec![
            MenuCarItem {
                name: "ŠKODA FABIA RS RALLY2".to_string(),
                tag: "RALLY2".to_string(),
            },
            MenuCarItem {
                name: "CITROËN C3 RALLY2 — NGP 7.5".to_string(),
                tag: "RALLY2".to_string(),
            },
        ],
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Stages,
        condition_label: "DRY 24°C".to_string(),
        countdown_enabled: true,
        ghost_enabled: true,
        has_pb_replay: true,
        status_message: Some("LOADED: ŠKODA FABIA RS | BARUM ZLÍN — READY".to_string()),
        hovered_tab: None,
        hovered_row: Some((MenuFocusPane::Stages, 1)),
        panel: None,
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: false,
        retail_frontend: None,
    }));
    let img_menu = renderer.render_to_rgba8(1280, 720, &cam).expect("render menu");
    let _ = save_png(
        out_dir.join("p6_t1_hud_launcher_menu_diacritics_1280.png"),
        1280,
        720,
        &img_menu,
    );
}

#[test]
fn tier2b_pc_generic_digidash_minidash_timer_and_reload_scene_render_cleanly() {
    let root = game_root_dir();
    if !root.join("Generic/PC_Generic_1280.bnk").is_file() {
        return;
    }

    let cam = Camera::look_at(
        glam::Vec3::new(0.0, 2.0, 5.0),
        glam::Vec3::new(0.0, 1.5, 0.0),
        75.0,
    );

    // 1. Start without `game_root` -> vector/SDF fallback (`has_generic_hud_atlas() == false`).
    let scene_no_root = SceneData::new();
    let mut renderer = Renderer::new_headless_with_config(
        &scene_no_root,
        RendererConfig {
            msaa_samples: 1,
            ..RendererConfig::default()
        },
    )
    .expect("create headless renderer without game_root");
    assert!(
        !renderer.has_generic_hud_atlas(),
        "renderer without game_root must use vector/SDF HUD fallback"
    );

    let mut hud_hi = base_hud(None);
    hud_hi.shift_upshift_rpm = Some(7000.0);
    hud_hi.engine_rpm = 6850.0; // triggers Red+Yellow NGP shift LEDs!
    hud_hi.turbo_pressure_pa = Some(195_000.0);
    renderer.set_hud(Some(hud_hi.clone()));
    let img_fallback = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render fallback digidash");

    // 2. Hot-reload with `out/rbr_game` -> loads shipped `PC_Generic_1280.bnk` atlas live.
    let mut scene_with_root = SceneData::new();
    scene_with_root.game_root = Some(root);
    renderer.reload_scene(&scene_with_root);
    assert!(
        renderer.has_generic_hud_atlas(),
        "reload_scene with shipped game_root must populate GenericHudAtlas"
    );

    renderer.set_hud(Some(hud_hi.clone()));
    let img_digi_hi = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render shipped PC_Generic digidash high RPM");
    let _ = save_png(
        renders_dir().join("p6_tier2b_digidash_1280.png"),
        1280,
        720,
        &img_digi_hi,
    );

    // Low RPM / Gear 1 Digidash must differ visibly inside the Digidash crop (`920..1262, 448..702`).
    let mut hud_lo = hud_hi.clone();
    hud_lo.engine_rpm = 2400.0;
    hud_lo.speed_kmh = 34.0;
    hud_lo.gear_label = "1".to_string();
    hud_lo.turbo_pressure_pa = Some(102_000.0);
    renderer.set_hud(Some(hud_lo));
    let img_digi_lo = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render shipped PC_Generic digidash low RPM");

    // Shipped Minidash (`Gear 5`, high RPM with both shift LEDs red).
    let mut hud_mini = hud_hi;
    hud_mini.dash_mode = HudDashMode::Minidash;
    hud_mini.gear_label = "5".to_string();
    hud_mini.engine_rpm = 7020.0;
    hud_mini.speed_kmh = 164.0;
    renderer.set_hud(Some(hud_mini));
    let img_mini = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render shipped PC_Generic minidash");
    let _ = save_png(
        renders_dir().join("p6_tier2b_minidash_1280.png"),
        1280,
        720,
        &img_mini,
    );

    // Discriminating visual assertions across crops:
    let diff_fallback_vs_shipped_dash =
        crop_abs_diff(&img_fallback, &img_digi_hi, 1280, 920, 448, 1262, 702);
    assert!(
        diff_fallback_vs_shipped_dash > 10.0,
        "shipped PC_Generic Digidash must differ clearly from vector fallback (diff={diff_fallback_vs_shipped_dash:.2})"
    );
    let diff_fallback_vs_shipped_timer =
        crop_abs_diff(&img_fallback, &img_digi_hi, 1280, 18, 16, 304, 108);
    assert!(
        diff_fallback_vs_shipped_timer > 3.0,
        "shipped PC_Generic Stage Timer (stopwatch + Font 3) must differ from SDF fallback (diff={diff_fallback_vs_shipped_timer:.2})"
    );
    let diff_hi_vs_lo = crop_abs_diff(&img_digi_hi, &img_digi_lo, 1280, 920, 448, 1262, 702);
    assert!(
        diff_hi_vs_lo > 5.0,
        "high-RPM Gear 4 vs low-RPM Gear 1 Digidash must differ clearly (diff={diff_hi_vs_lo:.2})"
    );
    let diff_digi_vs_mini = crop_abs_diff(&img_digi_hi, &img_mini, 1280, 920, 448, 1262, 702);
    assert!(
        diff_digi_vs_mini > 10.0,
        "Digidash vs Minidash must render clearly distinct layouts (diff={diff_digi_vs_mini:.2})"
    );

    // 3. Reloading back to an empty menu scene (`game_root: None`) intentionally preserves the
    //    warm cached `GenericHudAtlas` (matching `renderer.rs` game-root atlas retention).
    renderer.reload_scene(&scene_no_root);
    assert!(
        renderer.has_generic_hud_atlas(),
        "reload_scene with game_root=None must preserve warm cached GenericHudAtlas"
    );
}

#[test]
fn tier3_hh3d_quantized_dirt_stepping_and_ngp_center_menu_4_3_retail_skin_gpu() {
    let root = game_root_dir();
    let mut scene = SceneData::new();
    if root.join("Generic").is_dir() {
        scene.game_root = Some(root.clone());
    }
    let mut renderer = Renderer::new_headless_with_config(
        &scene,
        RendererConfig {
            msaa_samples: 1,
            ..RendererConfig::default()
        },
    )
    .expect("create headless renderer");

    // 1. Verify exact `HedgeHog3D.dll` quantized dirt rebake stepping (`0x10043a70` 0.01 body vs
    //    `0x10046820` 0.015 tire, cap `0.9`, clean wash reset to `0.0`).
    renderer.set_car_wear(0.0, [0.5, 0.4, 0.3], [0.0; 4]);
    assert_eq!(renderer.baked_car_dirt_levels(), (0.0, 0.0));
    renderer.set_car_wear(0.008, [0.5, 0.4, 0.3], [0.0; 4]);
    assert_eq!(
        renderer.baked_car_dirt_levels(),
        (0.0, 0.0),
        "sub-threshold mud (0.008 < 0.01 / 0.015) must hold baked dirt at 0.0"
    );
    renderer.set_car_wear(0.012, [0.5, 0.4, 0.3], [0.0; 4]);
    let (b1, t1) = renderer.baked_car_dirt_levels();
    assert!((b1 - 0.01).abs() < 1e-5, "body mud must rebake at 0.01: {b1}");
    assert_eq!(t1, 0.0, "tire mud (0.012 < 0.015) must still hold 0.0");
    renderer.set_car_wear(0.016, [0.5, 0.4, 0.3], [0.0; 4]);
    let (b2, t2) = renderer.baked_car_dirt_levels();
    assert!((b2 - 0.01).abs() < 1e-5, "body mud holds 0.01 until 0.02: {b2}");
    assert!((t2 - 0.015).abs() < 1e-5, "tire mud must rebake at 0.015: {t2}");
    renderer.set_car_wear(0.95, [0.5, 0.4, 0.3], [0.0; 4]);
    assert_eq!(renderer.baked_car_dirt_levels(), (0.9, 0.9));
    renderer.set_car_wear(0.0, [0.5, 0.4, 0.3], [0.0; 4]);
    assert_eq!(renderer.baked_car_dirt_levels(), (0.0, 0.0));

    // 2. Render full-width vs `[NGP] centerMenu = 1` centered 4:3 retail-skinned menu at 1280×720
    //    and confirm both distinct 4:3 framing AND exact mouse hit-testing parity!
    let make_menu = |center_menu_4_3: bool| MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: vec![MenuStageItem {
            name: "HARWOOD FOREST".to_string(),
            surface: "GRAVEL".to_string(),
            length_text: "6.0 KM".to_string(),
            is_btb: false,
            pb_text: Some("03:45.12".to_string()),
        }],
        cars: vec![MenuCarItem {
            name: "SUBARU IMPREZA WRC 2003".to_string(),
            tag: "WRC".to_string(),
        }],
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Stages,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: false,
        has_pb_replay: false,
        status_message: None,
        hovered_tab: None,
        hovered_row: None,
        panel: None,
        stage_minimap: None,
        has_3d_backdrop: true,
        center_menu_4_3,
        retail_frontend: None,
    };

    let wide_menu = make_menu(false);
    let centered_menu = make_menu(true);
    // At 1280×720, centered 4:3 frame occupies `x = 160..1120` (panel `x = 186..1094`);
    // clicking `x = 80` hits the left margin in centered mode (`MenuHit::None`) vs inside left pane in wide mode!
    assert_eq!(
        rbr_render::menu_hit_test((1280, 720), (80.0, 165.0), &wide_menu),
        rbr_render::MenuHit::StageRow(0),
        "widescreen menu must hit stage row 0 at x=80"
    );
    assert_eq!(
        rbr_render::menu_hit_test((1280, 720), (80.0, 165.0), &centered_menu),
        rbr_render::MenuHit::None,
        "centered 4:3 menu must leave left 160 px wing open for 3D backdrop"
    );
    assert_eq!(
        rbr_render::menu_hit_test((1280, 720), (240.0, 165.0), &centered_menu),
        rbr_render::MenuHit::StageRow(0),
        "centered 4:3 menu must hit stage row 0 cleanly at x=240"
    );

    let cam = Camera::look_at(
        glam::Vec3::new(0.0, 2.0, 5.0),
        glam::Vec3::new(0.0, 1.5, 0.0),
        75.0,
    );
    renderer.set_hud(None);
    renderer.set_menu(Some(wide_menu));
    let img_wide = renderer.render_to_rgba8(1280, 720, &cam).expect("render wide menu");
    renderer.set_menu(Some(centered_menu));
    let img_centered = renderer
        .render_to_rgba8(1280, 720, &cam)
        .expect("render centered 4:3 menu");
    let _ = save_png(
        renders_dir().join("p6_tier3_menu_centered_4_3_1280.png"),
        1280,
        720,
        &img_centered,
    );
    let wing_diff = crop_abs_diff(&img_wide, &img_centered, 1280, 40, 80, 140, 620);
    assert!(
        wing_diff > 5.0,
        "centered 4:3 menu must visibly expose the left wing vs full-width menu (diff={wing_diff:.2})"
    );
}

#[test]
fn tier4a_retail_frontend_pause_and_results_headless_gpu_renders() {
    use rbr_formats::generic_bnk::{RetailMenuColors, menu_sprites};
    use rbr_render::{
        MenuDetailLine, MenuTone, PauseMenuOverlay, PostStageResultsOverlay, RetailFrontendView,
        RetailMenuItem, RetailMenuItemKind, RetailPageLayoutKind, RetailPauseOptionsPanel,
        RetailRightPanel,
    };

    let root = game_root_dir();
    if !root.join("Generic/PC_Generic_1280.bnk").is_file() {
        return;
    }
    let mut scene = SceneData::new();
    scene.game_root = Some(root.clone());
    let mut renderer = Renderer::new_headless_with_config(&scene, RendererConfig::default())
        .expect("headless Metal/Vulkan renderer");
    let cam = Camera::look_at(
        glam::Vec3::new(0.0, 2.0, 5.0),
        glam::Vec3::new(0.0, 1.5, 0.0),
        75.0,
    );

    // 1. Authentic `FE[0]` Main Menu (centered 4:3 vs full widescreen) with RBR logo + 9 crimson-cursor items.
    let make_fe_main = |centered: bool| MenuOverlayState {
        active_tab: MenuTab::SingleStage,
        stages: Vec::new(),
        cars: Vec::new(),
        selected_stage: 0,
        selected_car: 0,
        focus: MenuFocusPane::Stages,
        condition_label: "DRY".to_string(),
        countdown_enabled: true,
        ghost_enabled: true,
        has_pb_replay: false,
        status_message: None,
        hovered_tab: None,
        hovered_row: None,
        panel: None,
        stage_minimap: None,
        has_3d_backdrop: false,
        center_menu_4_3: centered,
        retail_frontend: Some(RetailFrontendView {
            layout_kind: RetailPageLayoutKind::MainMenu,
            backdrop_preset: 0,
            backdrop_wipe_01: 1.0,
            heading: "MAIN MENU".to_string(),
            subheading: Some("PROFILE: MULLIGATAWNY".to_string()),
            breadcrumb: String::new(),
            page_icon: None,
            items: [
                "RALLY SCHOOL",
                "QUICK RALLY",
                "RALLY SEASON",
                "MULTIPLAYER",
                "RICHARD BURNS CHALLENGE",
                "DRIVER PROFILE",
                "OPTIONS",
                "CREDITS",
                "EXIT",
            ]
            .into_iter()
            .map(RetailMenuItem::button)
            .collect(),
            selected_idx: 1,
            hovered_idx: None,
            cursor_slot_anim: 1.0,
            scroll_offset: 0,
            max_visible_rows: 9,
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            hovered_sub_tab: None,
            right_panel: None,
            modal: None,
            osk: None,
            footer_prompts: vec![
                (Some(menu_sprites::KEYCAP_ARROWS), "NAVIGATE".to_string()),
                (Some(menu_sprites::KEYCAP_SELECT), "SELECT".to_string()),
            ],
            status_message: None,
            palette: RetailMenuColors::retail_default(),
            has_3d_backdrop: false,
            center_menu_4_3: centered,
        }),
    };

    renderer.set_hud(None);
    renderer.set_menu(Some(make_fe_main(true)));
    let img_main_43 = renderer.render_to_rgba8(1280, 720, &cam).expect("render retail MainMenu 4:3");
    let _ = save_png(renders_dir().join("tier4a_main_menu_4_3_1280.png"), 1280, 720, &img_main_43);

    renderer.set_menu(Some(make_fe_main(false)));
    let img_main_wide = renderer.render_to_rgba8(1280, 720, &cam).expect("render retail MainMenu wide");
    assert!(
        crop_abs_diff(&img_main_43, &img_main_wide, 1280, 30, 80, 120, 620) > 3.0,
        "4:3 centerMenu=1 retail MainMenu must visually differ from centerMenu=0 in left wing"
    );

    // Verify crimson selection bar pixels exist in the centered Main Menu (`R > 120, G < 70, B < 70`).
    let crimson_px = img_main_43
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|p| p[0] > 120 && p[1] < 70 && p[2] < 70)
        .count();
    assert!(
        crimson_px > 400,
        "retail MainMenu must draw visible crimson CSelectionCursorUI bar (crimson_px={crimson_px})"
    );

    // 2. `FE[4]` Quick Rally Stage Select with shipped classic stage screenshot (`0x52c` Diamond Creek)
    let mut stage_menu = make_fe_main(true);
    let shot_id = menu_sprites::stage_screenshot_sprite_for_track_id(41).expect("track 41 shot");
    stage_menu.retail_frontend = Some(RetailFrontendView {
        layout_kind: RetailPageLayoutKind::StageSelect,
        backdrop_preset: 2,
        backdrop_wipe_01: 1.0,
        heading: "SELECT STAGE".to_string(),
        subheading: Some("PROFILE: MULLIGATAWNY".to_string()),
        breadcrumb: "MAIN MENU > QUICK RALLY > USA".to_string(),
        page_icon: Some(menu_sprites::ICON_MAP3D),
        items: vec![
            RetailMenuItem::button("DIAMOND CREEK"),
            RetailMenuItem::button("DIAMOND CREEK II"),
            RetailMenuItem::button("FRAZIER WELLS"),
            RetailMenuItem::button("PROSPECT RIDGE"),
        ],
        selected_idx: 0,
        hovered_idx: None,
        cursor_slot_anim: 0.0,
        scroll_offset: 0,
        max_visible_rows: 13,
        sub_tabs: vec!["ENGLAND".into(), "JAPAN".into(), "USA".into(), "RSF/BTB".into()],
        active_sub_tab: 2,
        hovered_sub_tab: None,
        right_panel: Some(RetailRightPanel::StagePreview {
            title: "DIAMOND CREEK".to_string(),
            icon_sprite: Some(menu_sprites::ICON_MAP3D),
            screenshot_sprite: Some(shot_id),
            map_preview: None,
            stats: vec![
                MenuDetailLine { left: "SURFACE".into(), right: "GRAVEL".into(), tone: MenuTone::Accent },
                MenuDetailLine { left: "LENGTH".into(), right: "7.10 KM".into(), tone: MenuTone::Normal },
            ],
            description: None,
        }),
        modal: None,
        osk: None,
        footer_prompts: vec![
            (Some(menu_sprites::KEYCAP_ARROWS), "NAVIGATE".into()),
            (Some(menu_sprites::KEYCAP_SELECT), "SELECT".into()),
            (Some(menu_sprites::KEYCAP_BACK), "BACK".into()),
        ],
        status_message: None,
        palette: RetailMenuColors::retail_default(),
        has_3d_backdrop: false,
        center_menu_4_3: true,
    });
    renderer.set_menu(Some(stage_menu));
    let img_stage = renderer.render_to_rgba8(1280, 720, &cam).expect("render retail StageSelect");
    let _ = save_png(renders_dir().join("tier4a_stage_select_shot_1280.png"), 1280, 720, &img_stage);
    // Verify non-uniform shipped stage screenshot rendered in the right preview region (`x=680..1040, y=140..320`).
    let stage_diff = crop_abs_diff(&img_main_43, &img_stage, 1280, 680, 140, 1040, 320);
    assert!(
        stage_diff > 10.0,
        "retail StageSelect must render shipped stage screenshot in right preview card (diff={stage_diff:.2})"
    );

    // 3. Retail `CGameMenuDaemon` Pause + Pause Options (`GM[7]` Audio) & Retail Post-Stage Results!
    renderer.set_menu(None);
    renderer.set_hud(Some(HudState {
        pause_menu: Some(PauseMenuOverlay {
            stage_name: "DIAMOND CREEK".to_string(),
            subtitle: "IMPREZA WRC  |  TIME 01:42.50  |  DMG 12%".to_string(),
            items: vec!["RESUME STAGE".into(), "CALL FOR HELP (+10S)".into(), "OPTIONS".into()],
            selected: 2,
            hovered: None,
            center_menu_4_3: true,
            retail_style: true,
            options_panel: Some(RetailPauseOptionsPanel {
                title: "AUDIO MIXER".to_string(),
                icon_sprite: Some(menu_sprites::ICON_MUSIC),
                items: vec![
                    RetailMenuItem {
                        label: "ENGINE VOLUME".to_string(),
                        value_text: "80%".to_string(),
                        kind: RetailMenuItemKind::Slider { fill_01: 0.8 },
                        icon_sprite: None,
                        checked: None,
                        badge: None,
                        help_text: None,
                    },
                    RetailMenuItem {
                        label: "CO-DRIVER VOLUME".to_string(),
                        value_text: "100%".to_string(),
                        kind: RetailMenuItemKind::Slider { fill_01: 1.0 },
                        icon_sprite: None,
                        checked: None,
                        badge: None,
                        help_text: None,
                    },
                ],
                selected_idx: 0,
                hovered_idx: None,
                scroll_offset: 0,
            }),
        }),
        ..base_hud(None)
    }));
    let img_pause = renderer.render_to_rgba8(1280, 720, &cam).expect("render retail Pause Options");
    let _ = save_png(renders_dir().join("tier4a_pause_options_1280.png"), 1280, 720, &img_pause);
    let pause_crimson = img_pause
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|p| p[0] > 120 && p[1] < 70 && p[2] < 70)
        .count();
    assert!(pause_crimson > 300, "retail Pause Options must draw crimson cursor & header bar");

    renderer.set_hud(Some(HudState {
        stage_results: Some(PostStageResultsOverlay {
            title: "RICHARD BURNS CHALLENGE // WIN!".to_string(),
            stage_name: "HARWOOD FOREST".to_string(),
            mode_badges: vec![("RBC".into(), MenuTone::Good)],
            raw_time: "03:45.12".to_string(),
            penalties: "0.0S".to_string(),
            total_time: "03:45.12".to_string(),
            split1: "01:12.40".to_string(),
            split2: "02:28.90".to_string(),
            max_speed: "172 KM/H".to_string(),
            standings_title: "RICHARD BURNS BENCHMARK".to_string(),
            standings_rows: vec![
                ("MULLIGATAWNY".into(), "03:45.12".into(), MenuTone::Good),
                ("RICHARD BURNS FINISH".into(), "03:48.50".into(), MenuTone::Heading),
            ],
            bulletins: vec!["RICHARD BURNS CHALLENGE WON! (-3.38S VS RB 03:48.50)".into()],
            footer_hint: "[ENTER] CONTINUE TO MENU   [R] RESTART STAGE   [ESC] PAUSE".to_string(),
            center_menu_4_3: true,
            retail_style: true,
        }),
        ..base_hud(None)
    }));
    let img_res = renderer.render_to_rgba8(1280, 720, &cam).expect("render retail Results");
    let _ = save_png(renders_dir().join("tier4a_stage_results_1280.png"), 1280, 720, &img_res);
    let res_crimson = img_res
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|p| p[0] > 120 && p[1] < 70 && p[2] < 70)
        .count();
    assert!(res_crimson > 400, "retail Post-Stage Results must draw crimson total highlight & divider");
}
