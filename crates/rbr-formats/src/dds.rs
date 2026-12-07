//! DirectDraw Surface (`.dds`) texture parser and BC1/BC2/BC3 CPU decompressor.
//!
//! Handles real-world quirks observed in vanilla RBR 1.02 and RSF custom car/stage `.dds` files:
//! - Checks `DDPF_FOURCC` (`0x04`) **before** inspecting `dwRGBBitCount`, because several shipped
//!   RSF car `.dds` files carry garbage `dwRGBBitCount` values (`256`, `512`) alongside `DXT3`/`DXT5`.
//! - Handles missing `DDSD_MIPMAPCOUNT` / zero `dwMipMapCount` (treated as 1 mip level) and
//!   truncated trailing mipmaps gracefully while strictly validating mip level 0.
//! - Supports `DXT1` (BC1), `DXT3` (BC2), `DXT5` (BC3), uncompressed 32-bit `RGBA8`/`BGRA8`
//!   (and `RGBX8`/`BGRX8`), 24-bit `RGB8`/`BGR8`, and `DX10` extended headers.

use crate::reader::Reader;
use crate::{FormatError, Result};

/// Exact 4-byte DDS file magic `"DDS "`.
pub const DDS_MAGIC: &[u8; 4] = b"DDS ";

const DDPF_ALPHAPIXELS: u32 = 0x0000_0001;
const DDPF_ALPHA: u32 = 0x0000_0002;
const DDPF_FOURCC: u32 = 0x0000_0004;
const DDPF_RGB: u32 = 0x0000_0040;
const DDPF_LUMINANCE: u32 = 0x0002_0000;
const DDSD_MIPMAPCOUNT: u32 = 0x0002_0000;

/// Decoded DDS pixel storage format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DdsFormat {
    /// `DXT1` / `BC1` (8 bytes per 4×4 block, 1-bit punch-through alpha).
    Bc1,
    /// `DXT3` / `BC2` (16 bytes per 4×4 block, explicit 4-bit alpha).
    Bc2,
    /// `DXT5` / `BC3` (16 bytes per 4×4 block, interpolated 8-bit alpha).
    Bc3,
    /// Uncompressed 32-bit `R8G8B8A8` (if `has_alpha == false`, alpha channel is opaque `0xFF`).
    Rgba8 { has_alpha: bool },
    /// Uncompressed 32-bit `B8G8R8A8` (if `has_alpha == false`, alpha channel is opaque `0xFF`).
    Bgra8 { has_alpha: bool },
    /// Uncompressed 24-bit `R8G8B8`.
    Rgb8,
    /// Uncompressed 24-bit `B8G8R8`.
    Bgr8,
    /// Uncompressed 8-bit alpha-only (`DDPF_ALPHA`, used for car mud masks).
    A8,
    /// Uncompressed 8-bit luminance-only (`DDPF_LUMINANCE`).
    L8,
}

impl DdsFormat {
    /// Returns `true` if this format uses 4×4 BCn block compression.
    #[must_use]
    pub const fn is_block_compressed(self) -> bool {
        matches!(self, Self::Bc1 | Self::Bc2 | Self::Bc3)
    }

    /// Computes exact byte size for one 2D mip image of dimensions `width × height`.
    #[must_use]
    pub const fn mip_byte_size(self, width: u32, height: u32) -> usize {
        let w = width as usize;
        let h = height as usize;
        match self {
            Self::Bc1 => w.div_ceil(4) * h.div_ceil(4) * 8,
            Self::Bc2 | Self::Bc3 => w.div_ceil(4) * h.div_ceil(4) * 16,
            Self::Rgba8 { .. } | Self::Bgra8 { .. } => w * h * 4,
            Self::Rgb8 | Self::Bgr8 => w * h * 3,
            Self::A8 | Self::L8 => w * h,
        }
    }

    /// Returns bytes per block row (for BCn) or per pixel row (for uncompressed) as required by `wgpu`.
    #[must_use]
    pub const fn bytes_per_row(self, width: u32) -> u32 {
        match self {
            Self::Bc1 => width.div_ceil(4) * 8,
            Self::Bc2 | Self::Bc3 => width.div_ceil(4) * 16,
            Self::Rgba8 { .. } | Self::Bgra8 { .. } => width * 4,
            Self::Rgb8 | Self::Bgr8 => width * 3,
            Self::A8 | Self::L8 => width,
        }
    }
}

/// One 2D mipmap level inside a [`DdsImage`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DdsMipLevel {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

/// Complete parsed `.dds` 2D texture.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DdsImage {
    pub width: u32,
    pub height: u32,
    pub format: DdsFormat,
    pub mips: Vec<DdsMipLevel>,
}

impl DdsImage {
    /// Parses a `.dds` byte buffer, validating the header and extracting all complete mip levels.
    ///
    /// Provenance: hedgehog3d_dll:0x100487a0, hedgehog3d_dll:0x10048db0, rbr_rx_dll:0x1001cee0, rbr_sse_non4gb:0x00465930
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<4>()?;
        if &magic != DDS_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "DDS ",
                actual: format!("{magic:02x?}"),
            });
        }

        let header_size = r.read_u32()?;
        if header_size != 124 {
            return Err(FormatError::InvalidData {
                context: "dds",
                detail: format!("expected 124-byte DDS_HEADER, got {header_size}"),
            });
        }
        let flags = r.read_u32()?;
        let height = r.read_u32()?;
        let width = r.read_u32()?;
        let _pitch_or_linear_size = r.read_u32()?;
        let _depth = r.read_u32()?;
        let raw_mip_count = r.read_u32()?;
        r.skip(44)?; // dwReserved1[11]

        // DDS_PIXELFORMAT (32 bytes at file offset 76)
        let pf_size = r.read_u32()?;
        if pf_size != 32 {
            return Err(FormatError::InvalidData {
                context: "dds.pixelformat",
                detail: format!("expected 32-byte DDS_PIXELFORMAT, got {pf_size}"),
            });
        }
        let pf_flags = r.read_u32()?;
        let fourcc = r.read_array::<4>()?;
        let rgb_bit_count = r.read_u32()?;
        let r_mask = r.read_u32()?;
        let g_mask = r.read_u32()?;
        let b_mask = r.read_u32()?;
        let a_mask = r.read_u32()?;

        let _caps = r.read_u32()?;
        let _caps2 = r.read_u32()?;
        let _caps3 = r.read_u32()?;
        let _caps4 = r.read_u32()?;
        let _reserved2 = r.read_u32()?;

        if width == 0 || height == 0 || width > 16_384 || height > 16_384 {
            return Err(FormatError::InvalidData {
                context: "dds",
                detail: format!("implausible DDS dimensions {width}x{height}"),
            });
        }

        // Check DDPF_FOURCC before rgb_bit_count because some RSF car DDS files store
        // non-zero garbage (256, 512) in dwRGBBitCount alongside DXT3/DXT5.
        let format = if (pf_flags & DDPF_FOURCC) != 0 {
            match &fourcc {
                b"DXT1" => DdsFormat::Bc1,
                b"DXT3" => DdsFormat::Bc2,
                b"DXT5" => DdsFormat::Bc3,
                b"DX10" => {
                    let dxgi_format = r.read_u32()?;
                    let _resource_dim = r.read_u32()?;
                    let _misc_flag = r.read_u32()?;
                    let _array_size = r.read_u32()?;
                    let _misc_flags2 = r.read_u32()?;
                    match dxgi_format {
                        71 | 72 => DdsFormat::Bc1,
                        74 | 75 => DdsFormat::Bc2,
                        77 | 78 => DdsFormat::Bc3,
                        28 | 29 => DdsFormat::Rgba8 { has_alpha: true },
                        87 | 91 => DdsFormat::Bgra8 { has_alpha: true },
                        88 | 93 => DdsFormat::Bgra8 { has_alpha: false },
                        other => {
                            return Err(FormatError::InvalidData {
                                context: "dds.dx10",
                                detail: format!("unsupported DXGI format {other}"),
                            });
                        }
                    }
                }
                _ => {
                    return Err(FormatError::InvalidData {
                        context: "dds.fourcc",
                        detail: format!("unsupported FourCC {fourcc:02x?}"),
                    });
                }
            }
        } else if (pf_flags & DDPF_RGB) != 0 {
            let has_alpha = (pf_flags & DDPF_ALPHAPIXELS) != 0 && a_mask != 0;
            match rgb_bit_count {
                32 => {
                    if r_mask == 0x0000_00FF && g_mask == 0x0000_FF00 && b_mask == 0x00FF_0000 {
                        DdsFormat::Rgba8 { has_alpha }
                    } else if r_mask == 0x00FF_0000
                        && g_mask == 0x0000_FF00
                        && b_mask == 0x0000_00FF
                    {
                        DdsFormat::Bgra8 { has_alpha }
                    } else {
                        // Fallback for non-standard 32-bit channel masks: default to BGRA (D3D9 X8R8G8B8).
                        DdsFormat::Bgra8 { has_alpha }
                    }
                }
                24 => {
                    if r_mask == 0x0000_00FF {
                        DdsFormat::Rgb8
                    } else {
                        DdsFormat::Bgr8
                    }
                }
                other => {
                    return Err(FormatError::InvalidData {
                        context: "dds.rgb",
                        detail: format!("unsupported uncompressed RGB bit count {other}"),
                    });
                }
            }
        } else if (pf_flags & DDPF_ALPHA) != 0 && rgb_bit_count == 8 {
            DdsFormat::A8
        } else if (pf_flags & DDPF_LUMINANCE) != 0 && rgb_bit_count == 8 {
            DdsFormat::L8
        } else {
            return Err(FormatError::InvalidData {
                context: "dds.pixelformat",
                detail: format!(
                    "unsupported pixelformat flags={pf_flags:#x} fourcc={fourcc:02x?} bpp={rgb_bit_count}"
                ),
            });
        };

        // Retail RBR stage `.dds` textures (3,360/3,471 in `Maps/*_textures.rbz`) store
        // `dwMipMapCount = 4` and full mip chains without setting `DDSD_MIPMAPCOUNT` in `dwFlags`.
        // Honor `raw_mip_count` directly (clamped to `[1, 16]` and bounded by remaining payload).
        let _ = flags & DDSD_MIPMAPCOUNT;
        let declared_mips = raw_mip_count.clamp(1, 16) as usize;

        let mut mips = Vec::with_capacity(declared_mips);
        let mut mw = width;
        let mut mh = height;

        for level in 0..declared_mips {
            let need = format.mip_byte_size(mw, mh);
            if need > r.remaining() {
                if level == 0 {
                    return Err(FormatError::UnexpectedEof {
                        offset: r.pos(),
                        needed: need,
                        available: r.remaining(),
                    });
                }
                break;
            }
            let slice = r.read_bytes(need)?;
            mips.push(DdsMipLevel {
                width: mw,
                height: mh,
                data: slice.to_vec(),
            });
            if mw == 1 && mh == 1 {
                break;
            }
            mw = (mw / 2).max(1);
            mh = (mh / 2).max(1);
        }

        Ok(Self {
            width,
            height,
            format,
            mips,
        })
    }

    /// Decompresses / converts a single mip level into tightly-packed `RGBA8` bytes (`width * height * 4`).
    pub fn decode_rgba8(&self, mip_level: usize) -> Result<Vec<u8>> {
        let mip = self.mips.get(mip_level).ok_or_else(|| FormatError::InvalidData {
            context: "dds.decode_rgba8",
            detail: format!("mip level {mip_level} out of range (len={})", self.mips.len()),
        })?;
        let w = mip.width as usize;
        let h = mip.height as usize;
        let mut out = vec![0u8; w * h * 4];
        match self.format {
            DdsFormat::Rgba8 { has_alpha } => {
                out.copy_from_slice(&mip.data);
                if !has_alpha {
                    for px in out.as_chunks_mut::<4>().0 {
                        px[3] = 255;
                    }
                }
            }
            DdsFormat::Bgra8 { has_alpha } => {
                for (src, dst) in mip
                    .data
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .zip(out.as_chunks_mut::<4>().0)
                {
                    dst[0] = src[2];
                    dst[1] = src[1];
                    dst[2] = src[0];
                    dst[3] = if has_alpha { src[3] } else { 255 };
                }
            }
            DdsFormat::Rgb8 => {
                for (src, dst) in mip
                    .data
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .zip(out.as_chunks_mut::<4>().0)
                {
                    dst[0] = src[0];
                    dst[1] = src[1];
                    dst[2] = src[2];
                    dst[3] = 255;
                }
            }
            DdsFormat::Bgr8 => {
                for (src, dst) in mip
                    .data
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .zip(out.as_chunks_mut::<4>().0)
                {
                    dst[0] = src[2];
                    dst[1] = src[1];
                    dst[2] = src[0];
                    dst[3] = 255;
                }
            }
            DdsFormat::A8 => {
                for (&a, dst) in mip.data.iter().zip(out.as_chunks_mut::<4>().0) {
                    dst[0] = 255;
                    dst[1] = 255;
                    dst[2] = 255;
                    dst[3] = a;
                }
            }
            DdsFormat::L8 => {
                for (&l, dst) in mip.data.iter().zip(out.as_chunks_mut::<4>().0) {
                    dst[0] = l;
                    dst[1] = l;
                    dst[2] = l;
                    dst[3] = 255;
                }
            }
            DdsFormat::Bc1 => decode_bc1(&mip.data, w, h, &mut out),
            DdsFormat::Bc2 => decode_bc2(&mip.data, w, h, &mut out),
            DdsFormat::Bc3 => decode_bc3(&mip.data, w, h, &mut out),
        }
        Ok(out)
    }
}

fn rgb565_to_rgb8(c: u16) -> [u8; 3] {
    let r = ((c >> 11) & 0x1F) as u8;
    let g = ((c >> 5) & 0x3F) as u8;
    let b = (c & 0x1F) as u8;
    [
        (r << 3) | (r >> 2),
        (g << 2) | (g >> 4),
        (b << 3) | (b >> 2),
    ]
}

fn decode_bc_color_block(block: &[u8], allow_punchthrough: bool) -> [[u8; 4]; 16] {
    let c0 = u16::from_le_bytes([block[0], block[1]]);
    let c1 = u16::from_le_bytes([block[2], block[3]]);
    let rgb0 = rgb565_to_rgb8(c0);
    let rgb1 = rgb565_to_rgb8(c1);

    let mut palette = [[0u8; 4]; 4];
    palette[0] = [rgb0[0], rgb0[1], rgb0[2], 255];
    palette[1] = [rgb1[0], rgb1[1], rgb1[2], 255];

    if !allow_punchthrough || c0 > c1 {
        for ch in 0..3 {
            palette[2][ch] = ((2 * u16::from(rgb0[ch]) + u16::from(rgb1[ch]) + 1) / 3) as u8;
            palette[3][ch] = ((u16::from(rgb0[ch]) + 2 * u16::from(rgb1[ch]) + 1) / 3) as u8;
        }
        palette[2][3] = 255;
        palette[3][3] = 255;
    } else {
        for ch in 0..3 {
            palette[2][ch] = ((u16::from(rgb0[ch]) + u16::from(rgb1[ch])) / 2) as u8;
        }
        palette[2][3] = 255;
        palette[3] = [0, 0, 0, 0];
    }

    let indices = u32::from_le_bytes([block[4], block[5], block[6], block[7]]);
    let mut pixels = [[0u8; 4]; 16];
    for (i, px) in pixels.iter_mut().enumerate() {
        let code = ((indices >> (i * 2)) & 0x3) as usize;
        *px = palette[code];
    }
    pixels
}

fn write_block(out: &mut [u8], w: usize, h: usize, bx: usize, by: usize, pixels: &[[u8; 4]; 16]) {
    for py in 0..4 {
        let y = by * 4 + py;
        if y >= h {
            continue;
        }
        for px in 0..4 {
            let x = bx * 4 + px;
            if x >= w {
                continue;
            }
            let off = (y * w + x) * 4;
            out[off..off + 4].copy_from_slice(&pixels[py * 4 + px]);
        }
    }
}

fn decode_bc1(src: &[u8], w: usize, h: usize, out: &mut [u8]) {
    let bw = w.div_ceil(4);
    let bh = h.div_ceil(4);
    for by in 0..bh {
        for bx in 0..bw {
            let off = (by * bw + bx) * 8;
            let pixels = decode_bc_color_block(&src[off..off + 8], true);
            write_block(out, w, h, bx, by, &pixels);
        }
    }
}

fn decode_bc2(src: &[u8], w: usize, h: usize, out: &mut [u8]) {
    let bw = w.div_ceil(4);
    let bh = h.div_ceil(4);
    for by in 0..bh {
        for bx in 0..bw {
            let off = (by * bw + bx) * 16;
            let alpha_bits = u64::from_le_bytes(src[off..off + 8].try_into().unwrap());
            let mut pixels = decode_bc_color_block(&src[off + 8..off + 16], false);
            for (i, px) in pixels.iter_mut().enumerate() {
                let a4 = ((alpha_bits >> (i * 4)) & 0xF) as u8;
                px[3] = (a4 << 4) | a4;
            }
            write_block(out, w, h, bx, by, &pixels);
        }
    }
}

fn decode_bc3(src: &[u8], w: usize, h: usize, out: &mut [u8]) {
    let bw = w.div_ceil(4);
    let bh = h.div_ceil(4);
    for by in 0..bh {
        for bx in 0..bw {
            let off = (by * bw + bx) * 16;
            let a0 = src[off];
            let a1 = src[off + 1];
            let mut alpha = [0u8; 8];
            alpha[0] = a0;
            alpha[1] = a1;
            if a0 > a1 {
                for i in 1..=6 {
                    alpha[i + 1] =
                        (((7 - i) as u16 * u16::from(a0) + i as u16 * u16::from(a1) + 3) / 7) as u8;
                }
            } else {
                for i in 1..=4 {
                    alpha[i + 1] =
                        (((5 - i) as u16 * u16::from(a0) + i as u16 * u16::from(a1) + 2) / 5) as u8;
                }
                alpha[6] = 0;
                alpha[7] = 255;
            }
            let mut abits = 0u64;
            for i in 0..6 {
                abits |= u64::from(src[off + 2 + i]) << (i * 8);
            }
            let mut pixels = decode_bc_color_block(&src[off + 8..off + 16], false);
            for (i, px) in pixels.iter_mut().enumerate() {
                let idx = ((abits >> (i * 3)) & 0x7) as usize;
                px[3] = alpha[idx];
            }
            write_block(out, w, h, bx, by, &pixels);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_dds_header(
        w: u32,
        h: u32,
        mip_count: u32,
        pf_flags: u32,
        fourcc: [u8; 4],
        bpp: u32,
        masks: [u32; 4],
    ) -> Vec<u8> {
        let mut buf = Vec::with_capacity(128);
        buf.extend_from_slice(DDS_MAGIC);
        buf.extend_from_slice(&124u32.to_le_bytes());
        let flags = 0x1007u32 | if mip_count > 1 { DDSD_MIPMAPCOUNT } else { 0 };
        buf.extend_from_slice(&flags.to_le_bytes());
        buf.extend_from_slice(&h.to_le_bytes());
        buf.extend_from_slice(&w.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes()); // pitch
        buf.extend_from_slice(&0u32.to_le_bytes()); // depth
        buf.extend_from_slice(&mip_count.to_le_bytes());
        buf.resize(buf.len() + 44, 0); // reserved1
        buf.extend_from_slice(&32u32.to_le_bytes()); // pf size
        buf.extend_from_slice(&pf_flags.to_le_bytes());
        buf.extend_from_slice(&fourcc);
        buf.extend_from_slice(&bpp.to_le_bytes());
        for m in masks {
            buf.extend_from_slice(&m.to_le_bytes());
        }
        buf.resize(buf.len() + 20, 0); // caps..reserved2
        assert_eq!(buf.len(), 128);
        buf
    }

    #[test]
    fn parses_dxt3_with_garbage_bpp_and_decodes_rgba8() {
        // Reproduces the real RSF car DDS quirk: DDPF_FOURCC + DXT3 + bogus dwRGBBitCount=256.
        let mut dds = make_dds_header(4, 4, 1, DDPF_FOURCC, *b"DXT3", 256, [0; 4]);
        // 8 bytes explicit alpha (all 0xF) + 8 bytes BC1 color (solid red 0xF800)
        dds.extend_from_slice(&[0xFF; 8]);
        dds.extend_from_slice(&0xF800u16.to_le_bytes());
        dds.extend_from_slice(&0x0000u16.to_le_bytes());
        dds.extend_from_slice(&0u32.to_le_bytes());

        let img = DdsImage::parse(&dds).unwrap();
        assert_eq!(img.format, DdsFormat::Bc2);
        assert_eq!(img.mips.len(), 1);
        let rgba = img.decode_rgba8(0).unwrap();
        assert_eq!(rgba.len(), 64);
        assert_eq!(&rgba[0..4], &[255, 0, 0, 255]);
    }

    #[test]
    fn parses_uncompressed_bgra8_and_rejects_bad_magic() {
        assert!(matches!(
            DdsImage::parse(b"NOT_DDS!"),
            Err(FormatError::InvalidMagic { .. })
        ));

        let mut dds = make_dds_header(
            2,
            1,
            1,
            DDPF_RGB | DDPF_ALPHAPIXELS,
            [0; 4],
            32,
            [0x00FF_0000, 0x0000_FF00, 0x0000_00FF, 0xFF00_0000],
        );
        // BGRA pixels: (B=10, G=20, R=30, A=40), (B=50, G=60, R=70, A=80)
        dds.extend_from_slice(&[10, 20, 30, 40, 50, 60, 70, 80]);

        let img = DdsImage::parse(&dds).unwrap();
        assert_eq!(img.format, DdsFormat::Bgra8 { has_alpha: true });
        let rgba = img.decode_rgba8(0).unwrap();
        assert_eq!(rgba, vec![30, 20, 10, 40, 70, 60, 50, 80]);
    }
}
