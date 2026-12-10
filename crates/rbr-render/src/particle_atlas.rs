//! Authentic `Textures/particles.dat` (`CHELALIC` `DatArchive`) and `Textures/WS_Broken.dds`
//! sprite atlas decoder (`RBR!0x00465760`, `RBR!0x00451770`).
//!
//! Decodes RBR's shipped DXT1/DXT3/DXT5 particle, skidmark, raindrop, wiper-trail, and cracked
//! windshield textures into GPU-ready uniform `2DArray` layers, with clean procedural fallbacks
//! whenever `game_root` is unavailable (e.g. synthetic unit tests).
//!
//! Provenance: rbr_sse_non4gb:0x00451770, rbr_sse_non4gb:0x00465760, rbr_sse_non4gb:0x005f0320, rbr_sse_non4gb:0x005f0de0

use std::fs;
use std::path::Path;

use rbr_formats::dat::DatArchive;
use rbr_formats::dds::DdsImage;

/// Uniform texel resolution for 3D particle, skidmark & water-splash sheet array layers (`128×128 × 14`).
pub const PARTICLE_LAYER_SIZE: u32 = 128;
/// Number of layers in the 3D particle/skidmark/water-splash/car-FX `texture_2d_array`.
pub const PARTICLE_LAYER_COUNT: u32 = 14;

pub const PARTICLE_LAYER_DUST: u32 = 0;
pub const PARTICLE_LAYER_SMOKE: u32 = 1;
pub const PARTICLE_LAYER_SNOW_PLUME: u32 = 2;
pub const PARTICLE_LAYER_WATER_SPLASH: u32 = 3;
pub const PARTICLE_LAYER_SNOWFLAKE: u32 = 4;
pub const PARTICLE_LAYER_SKIDMARK: u32 = 5;
/// Retail `particles.dat -> splashcolor.dds` opaque water-crossing foam color sheet (`RBR!0x005f0de0`).
pub const PARTICLE_LAYER_SPLASH_COLOR: u32 = 6;
/// Retail `Textures/splashalpha.tga` feathered L8->alpha water-crossing curtain mask (`RBR!0x005f0320`).
pub const PARTICLE_LAYER_SPLASH_ALPHA: u32 = 7;
/// Retail `particles.dat -> g_fog.dds` soft exhaust / radiator steam / soot / debris smoke (`RBR!0x005dea10`).
pub const PARTICLE_LAYER_EXHAUST_FOG: u32 = 8;
/// Retail `particles.dat -> g_pop.dds` ALS/overrun exhaust backfire flame (`RBR!0x005deb73`).
pub const PARTICLE_LAYER_BACKFIRE_POP: u32 = 9;
/// Retail `particles.dat -> g_fire_64.dds` engine bay fire (`RBR!0x004ef680`, `0x005e2e2d`).
pub const PARTICLE_LAYER_FIRE: u32 = 10;
/// Retail `particles.dat -> g_debris_{a,b,c}.dds` crash debris shards (`RBR!0x005df5f0`).
pub const PARTICLE_LAYER_DEBRIS_A: u32 = 11;
pub const PARTICLE_LAYER_DEBRIS_B: u32 = 12;
pub const PARTICLE_LAYER_DEBRIS_C: u32 = 13;

/// Uniform texel resolution for 2D windscreen droplet/wiper/crack/snow/lens array layers (`256×256 × 20`).
pub const WINDSCREEN_LAYER_SIZE: u32 = 256;
/// Number of layers in the 2D windscreen `texture_2d_array` (`0` new GPU pipelines;
/// all 20 `WS_*.dds` sprites verified in `Textures/particles.dat` per `RBR!0x00451770`).
pub const WINDSCREEN_LAYER_COUNT: u32 = 20;

pub const WS_LAYER_RAIN_ADD: u32 = 0;
pub const WS_LAYER_RAIN_SUB: u32 = 1;
pub const WS_LAYER_RAIN_STREAK: u32 = 2;
pub const WS_LAYER_WIPER_TRAIL: u32 = 3;
pub const WS_LAYER_BROKEN: u32 = 4;
pub const WS_LAYER_SNOW_ADD: u32 = 5;
pub const WS_LAYER_RAIN2_ADD: u32 = 6;
pub const WS_LAYER_RAIN2_SUB: u32 = 7;
pub const WS_LAYER_RAIN3_ADD: u32 = 8;
pub const WS_LAYER_RAIN3_SUB: u32 = 9;
pub const WS_LAYER_RAIN_STREAK_SUB: u32 = 10;
pub const WS_LAYER_RAIN_END_ADD: u32 = 11;
pub const WS_LAYER_RAIN_END_SUB: u32 = 12;
pub const WS_LAYER_WIPER_EDGE_ADD: u32 = 13;
pub const WS_LAYER_WIPER_EDGE_SUB: u32 = 14;
pub const WS_LAYER_BUG_SPLASH: u32 = 15;
pub const WS_LAYER_SNOW_SUB: u32 = 16;
pub const WS_LAYER_CAM_ADD: u32 = 17;
pub const WS_LAYER_CAM_SUB: u32 = 18;
pub const WS_LAYER_RAIN_BG: u32 = 19;

/// Decoded CPU-side sprite stacks loaded from `Textures/particles.dat` + `Textures/WS_Broken.dds`.
pub struct ShippedSpriteAtlases {
    /// `PARTICLE_LAYER_COUNT` RGBA8 layers of size `PARTICLE_LAYER_SIZE × PARTICLE_LAYER_SIZE`.
    pub particle_layers: Vec<Vec<u8>>,
    /// `WINDSCREEN_LAYER_COUNT` RGBA8 layers of size `WINDSCREEN_LAYER_SIZE × WINDSCREEN_LAYER_SIZE`.
    pub windscreen_layers: Vec<Vec<u8>>,
    /// Number of shipped `.dds` entries successfully decoded from `Textures/particles.dat` or disk.
    pub shipped_textures_loaded: usize,
}

impl ShippedSpriteAtlases {
    /// Loads and decodes RBR's authentic `Textures/particles.dat` (`RBR!0x00465760`) and
    /// `Textures/WS_Broken.dds` (`RBR!0x00451770`) sprites, falling back cleanly to procedural
    /// sprites when running without shipped game assets.
    ///
    /// Provenance: rbr_sse_non4gb:0x00465760, rbr_sse_non4gb:0x00451770
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        Self::load_for_region(game_root, "pirelli")
    }

    /// Loads regional particle sprites matching `Misc/particletextures.ini` (`RBR!0x005ef450`,
    /// 61 `.dds` stems across `ar_`, `au_`, `br1_`, `fr_`/`mb_`, `ho_`, `us_`) plus all 19
    /// `WS_*.dds` 2D windscreen / camera-lens sprites while keeping fixed `D2Array` dimensions
    /// (`14` particle layers + `19` windscreen layers -> zero GPU pipeline rebuilds).
    ///
    /// Provenance: rbr_sse_non4gb:0x005ef450, rbr_sse_non4gb:0x00465760, rbr_sse_non4gb:0x00451770
    #[must_use]
    pub fn load_for_region(game_root: Option<&Path>, region: &str) -> Self {
        let dat_bytes = game_root
            .and_then(|r| rbr_formats::vfs::resolve_path_ci(r, "Textures/particles.dat"))
            .and_then(|p| fs::read(p).ok());
        let archive = dat_bytes
            .as_deref()
            .and_then(|b| DatArchive::parse(b).ok());

        // Optional `Misc/particletextures.ini` table validation (`0x005ef450`).
        let ptex_table = game_root
            .and_then(|r| {
                let loose = rbr_formats::vfs::resolve_path_ci(r, "Misc/particletextures.ini")
                    .and_then(|p| fs::read(p).ok());
                loose.or_else(|| {
                    let misc_rbz = rbr_formats::vfs::resolve_path_ci(r, "misc.rbz")?;
                    rbr_formats::vfs::read_rbz_entry(&misc_rbz, "Misc/particletextures.ini").ok()
                })
            })
            .map(|b| rbr_formats::ini::parse_particle_textures_ini(&b));
        let has_in_table = |name: &str| -> bool {
            ptex_table
                .as_ref()
                .is_none_or(|t| t.dds_names.is_empty() || t.dds_names.iter().any(|n| n.eq_ignore_ascii_case(name)))
        };

        let mut loaded = 0usize;

        let load_from_dat = |names: &[&str], target_size: u32, luma_alpha_if_opaque: bool| -> Option<Vec<u8>> {
            let dat = dat_bytes.as_deref()?;
            let arch = archive.as_ref()?;
            for &name in names {
                if let Some(entry) = arch.find_file(name)
                    && let Some(bytes) = arch.entry_bytes(dat, entry)
                    && let Ok(dds) = DdsImage::parse(bytes)
                    && let Ok(rgba) = dds.decode_rgba8(0)
                {
                    let mut out =
                        resample_rgba8(&rgba, dds.width, dds.height, target_size, target_size);
                    if luma_alpha_if_opaque {
                        ensure_alpha_from_luma_if_opaque(&mut out);
                    }
                    return Some(out);
                }
            }
            None
        };

        type SpriteLayerSpec = (&'static [&'static str], fn(u32) -> Vec<u8>);

        let reg_low = region.to_ascii_lowercase();
        let (dust_names, smoke_names, splash_names): (&'static [&'static str], &'static [&'static str], &'static [&'static str]) =
            if reg_low.contains("arctic") || reg_low.contains("snow") || reg_low.contains("finland") {
                (
                    &["ar_smoke_a.dds", "ar_tirespray_a.dds", "br1_smoke_a.dds"],
                    &["ar_smoke_b.dds", "mb_tiresmoke_a.dds"],
                    &["ar_tirespray_a.dds", "g_rainsplash.dds"],
                )
            } else if reg_low.contains("canberra") || reg_low.contains("australia") || reg_low.contains("au_") {
                (
                    &["au_smoke_a.dds", "au_tirespray_a.dds", "br1_smoke_a.dds"],
                    &["au_smoke_b.dds", "mb_tiresmoke_a.dds"],
                    &["au_splash.dds", "g_rainsplash.dds"],
                )
            } else if reg_low.contains("hokkaido") || reg_low.contains("japan") || reg_low.contains("ho_") {
                (
                    &["ho_smoke_a.dds", "ho_tirespray_a.dds", "br1_smoke_a.dds"],
                    &["ho_smoke_b.dds", "mb_tiresmoke_a.dds"],
                    &["ho_splash.dds", "g_rainsplash.dds"],
                )
            } else if reg_low.contains("montblanc") || reg_low.contains("france") || reg_low.contains("cote") {
                (
                    &["mb_tirespray_a.dds", "mb_smoke_a.dds", "br1_smoke_a.dds"],
                    &["mb_tiresmoke_a.dds", "mb_smoke_b.dds"],
                    &["mb_splash.dds", "g_rainsplash.dds", "br_splash.dds"],
                )
            } else if reg_low.contains("ramada") || reg_low.contains("usa") || reg_low.contains("us_") {
                (
                    &["us1_smoke_a.dds", "us2_smoke_a.dds", "br1_smoke_a.dds"],
                    &["us1_smoke_b.dds", "mb_tiresmoke_a.dds"],
                    &["us_splash.dds", "g_rainsplash.dds"],
                )
            } else {
                (
                    &["br1_smoke_a.dds", "au_smoke_a.dds", "ho_smoke_a.dds"],
                    &["mb_tiresmoke_a.dds", "br1_smoke_b.dds"],
                    &["br_splash.dds", "g_rainsplash.dds", "au_splash.dds"],
                )
            };

        // ---- 1. 3D Particle, Skidmark & Water-Splash Sheet Atlas (`128×128 × 14`) ----
        let particle_specs: [SpriteLayerSpec; 6] = [
            (dust_names, gen_fallback_puff),
            (smoke_names, gen_fallback_puff),
            (&["ar_smoke_a.dds", "ar_tirespray_a.dds"], gen_fallback_puff),
            (splash_names, gen_fallback_splash),
            (&["g_snow01.dds", "g_snow03.dds"], gen_fallback_snowflake),
            (&["skidmarks.dds"], gen_fallback_skidmark),
        ];

        let mut particle_layers = Vec::with_capacity(PARTICLE_LAYER_COUNT as usize);
        for (idx, (names, fallback)) in particle_specs.into_iter().enumerate() {
            let ordered: Vec<&str> = if idx < 5 {
                let mut preferred: Vec<&str> =
                    names.iter().copied().filter(|n| has_in_table(n)).collect();
                for &n in names {
                    if !preferred.contains(&n) {
                        preferred.push(n);
                    }
                }
                preferred
            } else {
                names.to_vec()
            };
            if let Some(rgba) = load_from_dat(&ordered, PARTICLE_LAYER_SIZE, true) {
                loaded += 1;
                particle_layers.push(rgba);
            } else {
                particle_layers.push(fallback(PARTICLE_LAYER_SIZE));
            }
        }

        // Layer 6: `particles.dat -> splashcolor.dds` (opaque RGB foam color, do NOT alter alpha).
        if let Some(rgba) = load_from_dat(&["splashcolor.dds"], PARTICLE_LAYER_SIZE, false) {
            loaded += 1;
            particle_layers.push(rgba);
        } else {
            particle_layers.push(gen_fallback_splash_color(PARTICLE_LAYER_SIZE));
        }

        // Layer 7: `Textures/splashalpha.tga` (`256×256` L8 -> `[255, 255, 255, luma]`, `RBR!0x005f0320`).
        let splash_alpha_tga = game_root
            .and_then(|r| rbr_formats::vfs::resolve_path_ci(r, "Textures/splashalpha.tga"))
            .and_then(|p| fs::read(p).ok())
            .and_then(|b| decode_tga_rgba8(&b))
            .map(|(w, h, rgba)| resample_rgba8(&rgba, w, h, PARTICLE_LAYER_SIZE, PARTICLE_LAYER_SIZE));
        if let Some(rgba) = splash_alpha_tga {
            loaded += 1;
            particle_layers.push(rgba);
        } else {
            particle_layers.push(gen_fallback_splash_alpha(PARTICLE_LAYER_SIZE));
        }

        // Layers 8..13: Car-mounted exhaust, backfire pop, engine fire, and crash debris sprites
        // (`RBR!0x005dea10`, `0x005e2eef`, `0x004ef680`, `0x005df5f0`).
        let car_fx_specs: [SpriteLayerSpec; 6] = [
            (&["g_fog.dds"], gen_fallback_puff),
            (&["g_pop.dds"], gen_fallback_flame),
            (&["g_fire_64.dds"], gen_fallback_flame),
            (&["g_debris_a.dds"], gen_fallback_debris),
            (&["g_debris_b.dds"], gen_fallback_debris),
            (&["g_debris_c.dds"], gen_fallback_debris),
        ];
        for (idx, (names, fallback)) in car_fx_specs.into_iter().enumerate() {
            if let Some(mut rgba) = load_from_dat(names, PARTICLE_LAYER_SIZE, true) {
                // `g_fog.dds` ships with low DXT5 peak alpha (~34/255); normalize peak up to ~210
                // so per-emitter `base_alpha` cleanly controls exhaust/steam/soot opacity.
                if idx == 0 {
                    let max_a = rgba
                        .as_chunks::<4>()
                        .0
                        .iter()
                        .map(|px| px[3])
                        .max()
                        .unwrap_or(0);
                    if max_a > 0 && max_a < 96 {
                        let scale = 210.0 / f32::from(max_a);
                        for px in rgba.as_chunks_mut::<4>().0 {
                            px[3] = (f32::from(px[3]) * scale).round().clamp(0.0, 255.0) as u8;
                        }
                    }
                }
                loaded += 1;
                particle_layers.push(rgba);
            } else {
                particle_layers.push(fallback(PARTICLE_LAYER_SIZE));
            }
        }

        // ---- 2. 2D Windscreen Raindrop, Wiper-Trail, Crack & Snow Atlas (`256×256 × 6`) ----
        let mut windscreen_layers = Vec::with_capacity(WINDSCREEN_LAYER_COUNT as usize);
        let ws_specs: [SpriteLayerSpec; 4] = [
            (&["WS_Rain_Add.dds", "WS_Rain2_Add.dds", "WS_Rain3_Add.dds"], gen_fallback_rain_add),
            (&["WS_Rain_Sub.dds", "WS_Rain2_Sub.dds", "WS_Rain3_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Rain_Adddropline.dds", "WS_Rain_addenddrop.dds"], gen_fallback_rain_streak),
            (&["WS_Wiper_Trail.dds"], gen_fallback_wiper_trail),
        ];
        for (names, fallback) in ws_specs {
            if let Some(rgba) = load_from_dat(names, WINDSCREEN_LAYER_SIZE, true) {
                loaded += 1;
                windscreen_layers.push(rgba);
            } else {
                windscreen_layers.push(fallback(WINDSCREEN_LAYER_SIZE));
            }
        }

        // Layer 4: `Textures/WS_Broken.dds` (try loose file first, then `particles.dat`, then procedural).
        let broken_loose = game_root
            .and_then(|r| rbr_formats::vfs::resolve_path_ci(r, "Textures/WS_Broken.dds"))
            .and_then(|p| fs::read(p).ok())
            .and_then(|b| DdsImage::parse(&b).ok())
            .and_then(|dds| {
                dds.decode_rgba8(0).ok().map(|rgba| {
                    let mut out = resample_rgba8(
                        &rgba,
                        dds.width,
                        dds.height,
                        WINDSCREEN_LAYER_SIZE,
                        WINDSCREEN_LAYER_SIZE,
                    );
                    ensure_alpha_from_luma_if_opaque(&mut out);
                    out
                })
            });
        if let Some(rgba) = broken_loose.or_else(|| {
            load_from_dat(&["WS_Broken.dds"], WINDSCREEN_LAYER_SIZE, true)
        }) {
            loaded += 1;
            windscreen_layers.push(rgba);
        } else {
            windscreen_layers.push(gen_fallback_broken_glass(WINDSCREEN_LAYER_SIZE));
        }

        // Layer 5: `WS_Snow_add.dds` (`RBR!0x00451770` `[ECX+0x4c]`) dedicated windscreen snow crystal.
        if let Some(rgba) = load_from_dat(
            &["WS_Snow_add.dds", "g_snow01.dds", "g_snow03.dds"],
            WINDSCREEN_LAYER_SIZE,
            true,
        ) {
            loaded += 1;
            windscreen_layers.push(rgba);
        } else {
            windscreen_layers.push(gen_fallback_snowflake(WINDSCREEN_LAYER_SIZE));
        }

        // Layers 6..=19: Full 12-channel retail `NParticleSystem2D` 20-texture sprite bank (`RBR!0x00451770`,
        // `0x00452020`, `0x005f7d40`): Rain2/3, RainTrailMid/End, WiperEdge, BugSplash, SnowSub, CamLens, RainBackground.
        let extra_ws_specs: [SpriteLayerSpec; 14] = [
            (&["WS_Rain2_Add.dds", "WS_Rain_Add.dds"], gen_fallback_rain_add),
            (&["WS_Rain2_Sub.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Rain3_Add.dds", "WS_Rain_Add.dds"], gen_fallback_rain_add),
            (&["WS_Rain3_Sub.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Rain_Subdropline.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Rain_addenddrop.dds", "WS_Rain_Add.dds"], gen_fallback_rain_add),
            (&["WS_Rain_Subenddrop.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Wiper_Edge_Add.dds", "WS_Rain_Add.dds"], gen_fallback_rain_add),
            (&["WS_Wiper_Edge_Sub.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Bug_Splash.dds", "WS_Rain_Add.dds"], gen_fallback_splash),
            (&["WS_snow_sub.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_rain_blur.dds", "WS_Rain3_Add.dds", "WS_Rain_Add.dds"], gen_fallback_rain_add),
            (&["WS_rain_blur_sub.dds", "WS_Rain3_Sub.dds", "WS_Rain_Sub.dds"], gen_fallback_rain_sub),
            (&["WS_Rain_Background.dds", "WS_Rain_Add.dds"], gen_fallback_rain_add),
        ];
        for (names, fallback) in extra_ws_specs {
            if let Some(rgba) = load_from_dat(names, WINDSCREEN_LAYER_SIZE, true) {
                loaded += 1;
                windscreen_layers.push(rgba);
            } else {
                windscreen_layers.push(fallback(WINDSCREEN_LAYER_SIZE));
            }
        }

        Self {
            particle_layers,
            windscreen_layers,
            shipped_textures_loaded: loaded,
        }
    }

    /// Writes RGBA8 layer bytes into an existing `D2Array` texture of matching `(size, layers.len())`.
    pub fn write_rgba8_array_layers(
        queue: &wgpu::Queue,
        tex: &wgpu::Texture,
        size: u32,
        layers: &[Vec<u8>],
    ) {
        for (i, data) in layers.iter().enumerate() {
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d {
                        x: 0,
                        y: 0,
                        z: i as u32,
                    },
                    aspect: wgpu::TextureAspect::All,
                },
                data,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(size * 4),
                    rows_per_image: Some(size),
                },
                wgpu::Extent3d {
                    width: size,
                    height: size,
                    depth_or_array_layers: 1,
                },
            );
        }
    }

    /// Uploads a slice of uniform RGBA8 layers into a `wgpu::Texture` (`D2Array`) + view.
    #[must_use]
    pub fn upload_rgba8_array(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        label: &str,
        size: u32,
        layers: &[Vec<u8>],
    ) -> (wgpu::Texture, wgpu::TextureView) {
        let layer_count = layers.len().max(1) as u32;
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d {
                width: size,
                height: size,
                depth_or_array_layers: layer_count,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        Self::write_rgba8_array_layers(queue, &tex, size, layers);
        let view = tex.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            ..Default::default()
        });
        (tex, view)
    }
}

/// If a decoded DDS sprite is opaque (`DXT1`/opaque `DXT3` black-background additive sprite with
/// all alpha `>= 245`), derives clean normalized transparency from peak channel luminance so no
/// dark boxes appear and dim additive sprites (e.g. `g_rainsplash.dds`) stay crisp and visible.
fn ensure_alpha_from_luma_if_opaque(rgba: &mut [u8]) {
    let min_a = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .map(|px| px[3])
        .min()
        .unwrap_or(0);
    if min_a < 245 {
        return;
    }
    let max_peak = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .map(|px| px[0].max(px[1]).max(px[2]))
        .max()
        .unwrap_or(1)
        .max(1);
    let gain = (235.0 / f32::from(max_peak)).clamp(1.0, 5.0);
    for px in rgba.as_chunks_mut::<4>().0 {
        let peak = px[0].max(px[1]).max(px[2]);
        let a = (f32::from(peak) * gain).round().clamp(0.0, 245.0) as u8;
        px[0] = (f32::from(px[0]) * gain).round().clamp(0.0, 255.0) as u8;
        px[1] = (f32::from(px[1]) * gain).round().clamp(0.0, 255.0) as u8;
        px[2] = (f32::from(px[2]) * gain).round().clamp(0.0, 255.0) as u8;
        px[3] = a;
    }
}

/// Decodes an uncompressed or RLE Truevision TGA (`type 2/10` 24/32-bpp BGR/BGRA or `type 3/11`
/// 8-bpp grayscale mapped to `[255, 255, 255, luma]` per `RBR!0x005f0400`) into top-down RGBA8.
#[must_use]
pub(crate) fn decode_tga_rgba8(bytes: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    if bytes.len() < 18 {
        return None;
    }
    let id_len = usize::from(bytes[0]);
    let color_map_type = bytes[1];
    let img_type = bytes[2];
    if color_map_type != 0 || !matches!(img_type, 2 | 3 | 10 | 11) {
        return None;
    }
    let width = usize::from(u16::from_le_bytes([bytes[12], bytes[13]]));
    let height = usize::from(u16::from_le_bytes([bytes[14], bytes[15]]));
    let bpp = bytes[16];
    let descriptor = bytes[17];
    if width == 0 || height == 0 || width > 4096 || height > 4096 {
        return None;
    }
    let bytes_per_px: usize = match (img_type, bpp) {
        (2 | 10, 24) => 3,
        (2 | 10, 32) => 4,
        (3 | 11, 8) => 1,
        _ => return None,
    };
    let origin_top = (descriptor & 0x20) != 0;
    let is_rle = matches!(img_type, 10 | 11);
    let data = bytes.get(18 + id_len..)?;
    let pixel_count = width.checked_mul(height)?;
    let mut raw_rgba = vec![0u8; pixel_count.checked_mul(4)?];

    let decode_px = |src: &[u8]| -> [u8; 4] {
        match bytes_per_px {
            1 => [255, 255, 255, src[0]],
            3 => [src[2], src[1], src[0], 255],
            4 => [src[2], src[1], src[0], src[3]],
            _ => [0, 0, 0, 255],
        }
    };

    if !is_rle {
        let needed = pixel_count.checked_mul(bytes_per_px)?;
        if data.len() < needed {
            return None;
        }
        for i in 0..pixel_count {
            let px = decode_px(&data[i * bytes_per_px..(i + 1) * bytes_per_px]);
            raw_rgba[i * 4..i * 4 + 4].copy_from_slice(&px);
        }
    } else {
        let mut src_off = 0usize;
        let mut dst_px = 0usize;
        while dst_px < pixel_count {
            let hdr = *data.get(src_off)?;
            src_off += 1;
            let count = usize::from(hdr & 0x7f) + 1;
            if dst_px + count > pixel_count {
                return None;
            }
            if (hdr & 0x80) != 0 {
                let slice = data.get(src_off..src_off + bytes_per_px)?;
                src_off += bytes_per_px;
                let px = decode_px(slice);
                for _ in 0..count {
                    raw_rgba[dst_px * 4..dst_px * 4 + 4].copy_from_slice(&px);
                    dst_px += 1;
                }
            } else {
                for _ in 0..count {
                    let slice = data.get(src_off..src_off + bytes_per_px)?;
                    src_off += bytes_per_px;
                    let px = decode_px(slice);
                    raw_rgba[dst_px * 4..dst_px * 4 + 4].copy_from_slice(&px);
                    dst_px += 1;
                }
            }
        }
    }

    if !origin_top {
        let row_bytes = width * 4;
        for y in 0..(height / 2) {
            let top = y * row_bytes;
            let bot = (height - 1 - y) * row_bytes;
            for x in 0..row_bytes {
                raw_rgba.swap(top + x, bot + x);
            }
        }
    }

    Some((width as u32, height as u32, raw_rgba))
}

pub(crate) fn resample_rgba8(src: &[u8], sw: u32, sh: u32, dw: u32, dh: u32) -> Vec<u8> {
    if sw == dw && sh == dh && src.len() == (dw * dh * 4) as usize {
        return src.to_vec();
    }
    let sw = sw.max(1);
    let sh = sh.max(1);
    let mut out = vec![0u8; (dw * dh * 4) as usize];
    for y in 0..dh {
        let fy = ((y as f32 + 0.5) * (sh as f32 / dh as f32) - 0.5).clamp(0.0, (sh - 1) as f32);
        let y0 = fy.floor() as u32;
        let y1 = (y0 + 1).min(sh - 1);
        let ty = fy - y0 as f32;
        for x in 0..dw {
            let fx = ((x as f32 + 0.5) * (sw as f32 / dw as f32) - 0.5).clamp(0.0, (sw - 1) as f32);
            let x0 = fx.floor() as u32;
            let x1 = (x0 + 1).min(sw - 1);
            let tx = fx - x0 as f32;
            let i00 = ((y0 * sw + x0) * 4) as usize;
            let i10 = ((y0 * sw + x1) * 4) as usize;
            let i01 = ((y1 * sw + x0) * 4) as usize;
            let i11 = ((y1 * sw + x1) * 4) as usize;
            let dst = ((y * dw + x) * 4) as usize;
            for c in 0..4 {
                let c00 = f32::from(src[i00 + c]);
                let c10 = f32::from(src[i10 + c]);
                let c01 = f32::from(src[i01 + c]);
                let c11 = f32::from(src[i11 + c]);
                let top = c00 + (c10 - c00) * tx;
                let bot = c01 + (c11 - c01) * tx;
                let v = top + (bot - top) * ty;
                out[dst + c] = v.round().clamp(0.0, 255.0) as u8;
            }
        }
    }
    out
}

fn gen_fallback_puff(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let r = (u * u + v * v).sqrt();
            let a = (1.0 - r).clamp(0.0, 1.0);
            let alpha = (a * a * 235.0) as u8;
            let lum = (210.0 + (1.0 - v * 0.5) * 40.0).clamp(0.0, 255.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[lum, lum, lum, alpha]);
        }
    }
    out
}

fn gen_fallback_flame(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let r = (u * u + v * v).sqrt();
            let a = (1.0 - r).clamp(0.0, 1.0);
            let r_ch = (255.0 * a.powf(0.45)).clamp(0.0, 255.0) as u8;
            let g_ch = (220.0 * a.powf(1.1)).clamp(0.0, 255.0) as u8;
            let b_ch = (120.0 * a.powf(2.2)).clamp(0.0, 255.0) as u8;
            let alpha = (a * a * 245.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[r_ch, g_ch, b_ch, alpha]);
        }
    }
    out
}

fn gen_fallback_debris(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let ang = v.atan2(u);
            let poly = 0.62 + 0.22 * (ang * 3.0 + 0.6).cos() + 0.12 * (ang * 5.0).sin();
            let r = (u * u + v * v).sqrt();
            let alpha = if r < poly { 235u8 } else { 0u8 };
            let shade = (140.0 + (1.0 - v) * 45.0).clamp(60.0, 210.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[shade, shade, shade, alpha]);
        }
    }
    out
}

fn gen_fallback_splash(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let r = (u * u + v * v).sqrt();
            let ang = v.atan2(u);
            let rays = 0.78 + 0.22 * (ang * 7.0).sin().abs();
            let a = (1.0 - r / rays).clamp(0.0, 1.0);
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[235, 242, 250, (a * a * 220.0) as u8]);
        }
    }
    out
}

fn gen_fallback_snowflake(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let r = (u * u + v * v).sqrt();
            let ang = v.atan2(u);
            let star = 0.80 + 0.20 * (ang * 6.0).cos();
            let a = (1.0 - r / star).clamp(0.0, 1.0);
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[250, 252, 255, (a * a * 245.0) as u8]);
        }
    }
    out
}

fn gen_fallback_skidmark(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            // Match RBR's 8-column vertical tyre-tread strip layout in `skidmarks.dds` (256x64).
            let u_all = (x as f32 + 0.5) / size as f32;
            let u = (u_all * 8.0).fract();
            let edge = (1.0 - (u * 2.0 - 1.0).abs()).clamp(0.0, 1.0);
            let soft = ((edge - 0.08) / 0.20).clamp(0.0, 1.0);
            let rib = 0.80 + 0.20 * ((u - 0.5) * std::f32::consts::TAU * 3.0).cos();
            let a = (soft * rib * 235.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[225, 225, 225, a]);
        }
    }
    out
}

fn gen_fallback_splash_color(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            let froth = 0.80 + 0.14 * (u * std::f32::consts::TAU * 5.0 + v * 14.0).sin()
                + 0.06 * (u * std::f32::consts::TAU * 11.0 - v * 23.0).cos();
            let r = (froth * 218.0).clamp(0.0, 255.0) as u8;
            let g = (froth * 228.0).clamp(0.0, 255.0) as u8;
            let b = (froth * 236.0).clamp(0.0, 255.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[r, g, b, 255]);
        }
    }
    out
}

fn gen_fallback_splash_alpha(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            let jag = 0.08 * (u * std::f32::consts::TAU * 6.0).sin()
                + 0.05 * (u * std::f32::consts::TAU * 13.0 + 1.2).cos();
            let top_fade = ((v - (0.14 + jag)) / 0.24).clamp(0.0, 1.0);
            let bot_fade = ((0.96 - v) / 0.22).clamp(0.0, 1.0);
            let a = (top_fade * bot_fade * 230.0).clamp(0.0, 255.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[255, 255, 255, a]);
        }
    }
    out
}

fn gen_fallback_rain_add(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let r = (u * u + v * v).sqrt();
            let rim = (1.0 - ((r - 0.72).abs() / 0.26).clamp(0.0, 1.0)).powf(1.5);
            let spec = (1.0 - ((u + 0.30).hypot(v + 0.32) / 0.42).clamp(0.0, 1.0)).powf(2.0);
            let body = if r < 0.92 { 0.14 * (1.0 - r) } else { 0.0 };
            let a = ((rim * 0.55 + spec * 0.95 + body).clamp(0.0, 1.0) * 240.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[238, 246, 255, a]);
        }
    }
    out
}

fn gen_fallback_rain_sub(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let r = (u * u + v * v).sqrt();
            let lower_rim =
                (1.0 - ((r - 0.78).abs() / 0.22).clamp(0.0, 1.0)) * (v * 0.65 + 0.5).clamp(0.0, 1.0);
            let a = (lower_rim.clamp(0.0, 1.0) * 165.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[32, 38, 46, a]);
        }
    }
    out
}

fn gen_fallback_rain_streak(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32;
            let width = (1.0 - (u.abs() / 0.32).clamp(0.0, 1.0)).powf(1.6);
            let tail = (1.0 - v).powf(0.75) * (v / 0.12).clamp(0.0, 1.0);
            let a = ((width * tail).clamp(0.0, 1.0) * 225.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[230, 240, 250, a]);
        }
    }
    out
}

fn gen_fallback_wiper_trail(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let edge = (1.0 - u.abs()).clamp(0.0, 1.0) * (1.0 - v.abs()).clamp(0.0, 1.0);
            let bands = 0.65 + 0.35 * (v * 24.0).sin().abs();
            let a = (edge * bands * 115.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[218, 228, 238, a]);
        }
    }
    out
}

fn gen_fallback_broken_glass(size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    let cx = 0.58f32;
    let cy = 0.44f32;
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            let dx = u - cx;
            let dy = v - cy;
            let r = dx.hypot(dy);
            let ang = dy.atan2(dx);
            let spokes = ((ang * 14.0 + (r * 11.0).sin() * 0.45).sin().abs() < 0.065) as u8;
            let rings = (((r * 16.0).sin().abs() < 0.055) && r > 0.05 && r < 0.58) as u8;
            let core = (1.0 - (r / 0.09).clamp(0.0, 1.0)) * 0.85;
            let line = if spokes != 0 || rings != 0 {
                (1.0 - (r / 0.68).clamp(0.0, 1.0)) * 0.92
            } else {
                0.0
            };
            let a = (line.max(core).clamp(0.0, 1.0) * 235.0) as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[240, 245, 250, a]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn fallback_sprite_atlases_have_valid_dimensions_and_alpha() {
        let atlases = ShippedSpriteAtlases::load(None);
        assert_eq!(atlases.shipped_textures_loaded, 0);
        assert_eq!(atlases.particle_layers.len(), PARTICLE_LAYER_COUNT as usize);
        assert_eq!(
            atlases.windscreen_layers.len(),
            WINDSCREEN_LAYER_COUNT as usize
        );
        for (i, layer) in atlases.particle_layers.iter().enumerate() {
            assert_eq!(layer.len(), (PARTICLE_LAYER_SIZE * PARTICLE_LAYER_SIZE * 4) as usize);
            assert!(layer.as_chunks::<4>().0.iter().any(|px| px[3] > 64));
            if i != PARTICLE_LAYER_SPLASH_COLOR as usize {
                assert!(layer.as_chunks::<4>().0.iter().any(|px| px[3] < 32));
            }
        }
        for layer in &atlases.windscreen_layers {
            assert_eq!(
                layer.len(),
                (WINDSCREEN_LAYER_SIZE * WINDSCREEN_LAYER_SIZE * 4) as usize
            );
            assert!(layer.as_chunks::<4>().0.iter().any(|px| px[3] > 64));
        }
    }

    #[test]
    fn decodes_all_eleven_shipped_particles_dat_and_ws_broken_sprites() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Textures/particles.dat").is_file() {
            return;
        }
        let atlases = ShippedSpriteAtlases::load(Some(&root));
        assert_eq!(
            atlases.shipped_textures_loaded, 34,
            "expected all 14 particle/skidmark/splash/car-fx + 20 WS_*.dds windscreen/lens/background layers to decode"
        );
        assert_ne!(
            atlases.windscreen_layers[WS_LAYER_SNOW_ADD as usize],
            atlases.windscreen_layers[WS_LAYER_WIPER_TRAIL as usize],
            "WS_Snow_add.dds must load into its own dedicated WS_LAYER_SNOW_ADD slot"
        );
        assert_ne!(
            atlases.windscreen_layers[WS_LAYER_BUG_SPLASH as usize],
            atlases.windscreen_layers[WS_LAYER_CAM_ADD as usize],
            "WS_Bug_Splash.dds and WS_rain_blur.dds must decode into distinct slots"
        );
        assert_ne!(
            atlases.windscreen_layers[WS_LAYER_RAIN_BG as usize],
            atlases.windscreen_layers[WS_LAYER_RAIN_ADD as usize],
            "WS_Rain_Background.dds must decode into dedicated 20th layer WS_LAYER_RAIN_BG"
        );
        let arctic = ShippedSpriteAtlases::load_for_region(Some(&root), "arctic");
        let australia = ShippedSpriteAtlases::load_for_region(Some(&root), "australia");
        let usa = ShippedSpriteAtlases::load_for_region(Some(&root), "usa");
        let france = ShippedSpriteAtlases::load_for_region(Some(&root), "montblanc");
        assert_eq!(arctic.shipped_textures_loaded, 34);
        assert_eq!(australia.shipped_textures_loaded, 34);
        assert_eq!(usa.shipped_textures_loaded, 34);
        assert_eq!(france.shipped_textures_loaded, 34);
        assert_ne!(
            arctic.particle_layers[PARTICLE_LAYER_DUST as usize],
            australia.particle_layers[PARTICLE_LAYER_DUST as usize],
            "Misc/particletextures.ini regional selection must load distinct arctic vs australia dust sprites"
        );
        for (i, layer) in atlases.particle_layers.iter().enumerate() {
            assert_eq!(layer.len(), (PARTICLE_LAYER_SIZE * PARTICLE_LAYER_SIZE * 4) as usize);
            let max_a = layer
                .as_chunks::<4>()
                .0
                .iter()
                .map(|px| px[3])
                .max()
                .unwrap_or(0);
            let min_a = layer
                .as_chunks::<4>()
                .0
                .iter()
                .map(|px| px[3])
                .min()
                .unwrap_or(255);
            if i == PARTICLE_LAYER_SPLASH_COLOR as usize {
                assert!(
                    max_a > 64,
                    "splashcolor.dds layer should decode non-empty opaque foam color"
                );
            } else {
                assert!(
                    max_a > 64 && min_a < 180,
                    "particle layer {i} should have translucent alpha variation (min={min_a}, max={max_a})"
                );
            }
        }
        for (i, layer) in atlases.windscreen_layers.iter().enumerate() {
            assert_eq!(
                layer.len(),
                (WINDSCREEN_LAYER_SIZE * WINDSCREEN_LAYER_SIZE * 4) as usize
            );
            let max_a = layer
                .as_chunks::<4>()
                .0
                .iter()
                .map(|px| px[3])
                .max()
                .unwrap_or(0);
            assert!(max_a > 64, "windscreen layer {i} has empty alpha (max={max_a})");
        }
    }
}
