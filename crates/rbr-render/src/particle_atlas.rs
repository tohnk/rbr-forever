//! Authentic `Textures/particles.dat` (`CHELALIC` `DatArchive`) and `Textures/WS_Broken.dds`
//! sprite atlas decoder (`RBR!0x00465760`, `RBR!0x00451770`).
//!
//! Decodes RBR's shipped DXT1/DXT3/DXT5 particle, skidmark, raindrop, wiper-trail, and cracked
//! windshield textures into GPU-ready uniform `2DArray` layers, with clean procedural fallbacks
//! whenever `game_root` is unavailable (e.g. synthetic unit tests).

use std::fs;
use std::path::Path;

use rbr_formats::dat::DatArchive;
use rbr_formats::dds::DdsImage;

/// Uniform texel resolution for 3D particle & skidmark array layers (`128×128 × 6`).
pub const PARTICLE_LAYER_SIZE: u32 = 128;
/// Number of layers in the 3D particle/skidmark `texture_2d_array`.
pub const PARTICLE_LAYER_COUNT: u32 = 6;

pub const PARTICLE_LAYER_DUST: u32 = 0;
pub const PARTICLE_LAYER_SMOKE: u32 = 1;
pub const PARTICLE_LAYER_SNOW_PLUME: u32 = 2;
pub const PARTICLE_LAYER_WATER_SPLASH: u32 = 3;
pub const PARTICLE_LAYER_SNOWFLAKE: u32 = 4;
pub const PARTICLE_LAYER_SKIDMARK: u32 = 5;

/// Uniform texel resolution for 2D windscreen droplet/wiper/crack/snow array layers (`256×256 × 6`).
pub const WINDSCREEN_LAYER_SIZE: u32 = 256;
/// Number of layers in the 2D windscreen `texture_2d_array`.
pub const WINDSCREEN_LAYER_COUNT: u32 = 6;

pub const WS_LAYER_RAIN_ADD: u32 = 0;
pub const WS_LAYER_RAIN_SUB: u32 = 1;
pub const WS_LAYER_RAIN_STREAK: u32 = 2;
pub const WS_LAYER_WIPER_TRAIL: u32 = 3;
pub const WS_LAYER_BROKEN: u32 = 4;
pub const WS_LAYER_SNOW_ADD: u32 = 5;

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
        let dat_bytes = game_root
            .map(|r| r.join("Textures/particles.dat"))
            .and_then(|p| fs::read(p).ok());
        let archive = dat_bytes
            .as_deref()
            .and_then(|b| DatArchive::parse(b).ok());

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

        // ---- 1. 3D Particle & Skidmark Atlas (`128×128 × 6`) ----
        let particle_specs: [SpriteLayerSpec; PARTICLE_LAYER_COUNT as usize] = [
            (&["br1_smoke_a.dds", "au_smoke_a.dds", "ho_smoke_a.dds"], gen_fallback_puff),
            (&["mb_tiresmoke_a.dds", "br1_smoke_b.dds"], gen_fallback_puff),
            (&["ar_smoke_a.dds", "ar_tirespray_a.dds"], gen_fallback_puff),
            (&["g_rainsplash.dds", "br_splash.dds", "au_splash.dds"], gen_fallback_splash),
            (&["g_snow01.dds", "g_snow03.dds"], gen_fallback_snowflake),
            (&["skidmarks.dds"], gen_fallback_skidmark),
        ];

        let mut particle_layers = Vec::with_capacity(PARTICLE_LAYER_COUNT as usize);
        for (names, fallback) in particle_specs {
            if let Some(rgba) = load_from_dat(names, PARTICLE_LAYER_SIZE, true) {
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
            .map(|r| r.join("Textures/WS_Broken.dds"))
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

fn resample_rgba8(src: &[u8], sw: u32, sh: u32, dw: u32, dh: u32) -> Vec<u8> {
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
        for layer in &atlases.particle_layers {
            assert_eq!(layer.len(), (PARTICLE_LAYER_SIZE * PARTICLE_LAYER_SIZE * 4) as usize);
            assert!(layer.as_chunks::<4>().0.iter().any(|px| px[3] > 64));
            assert!(layer.as_chunks::<4>().0.iter().any(|px| px[3] < 32));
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
            atlases.shipped_textures_loaded, 12,
            "expected all 6 particle/skidmark + 4 WS_* + WS_Broken.dds + WS_Snow_add.dds layers to decode"
        );
        assert_ne!(
            atlases.windscreen_layers[WS_LAYER_SNOW_ADD as usize],
            atlases.windscreen_layers[WS_LAYER_WIPER_TRAIL as usize],
            "WS_Snow_add.dds must load into its own dedicated WS_LAYER_SNOW_ADD slot"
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
            assert!(
                max_a > 64 && min_a < 180,
                "particle layer {i} should have translucent alpha variation (min={min_a}, max={max_a})"
            );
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
