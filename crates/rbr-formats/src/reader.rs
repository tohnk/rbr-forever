//! Bounds-checked little-endian binary reader for RBR/HedgeHog3D files.

use crate::{FormatError, Result};

/// A zero-copy, bounds-checked little-endian cursor over a byte slice.
#[derive(Debug, Clone)]
pub struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    #[must_use]
    pub const fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    #[must_use]
    pub const fn pos(&self) -> usize {
        self.pos
    }

    #[must_use]
    pub const fn len(&self) -> usize {
        self.data.len()
    }

    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[must_use]
    pub const fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.pos)
    }

    #[must_use]
    pub const fn is_eof(&self) -> bool {
        self.pos >= self.data.len()
    }

    #[must_use]
    pub const fn as_slice(&self) -> &'a [u8] {
        self.data
    }

    pub fn seek(&mut self, offset: usize) -> Result<()> {
        if offset > self.data.len() {
            return Err(FormatError::UnexpectedEof {
                offset,
                needed: 0,
                available: self.data.len(),
            });
        }
        self.pos = offset;
        Ok(())
    }

    pub fn skip(&mut self, count: usize) -> Result<()> {
        let end = self.pos.checked_add(count).ok_or(FormatError::UnexpectedEof {
            offset: self.pos,
            needed: count,
            available: self.remaining(),
        })?;
        if end > self.data.len() {
            return Err(FormatError::UnexpectedEof {
                offset: self.pos,
                needed: count,
                available: self.remaining(),
            });
        }
        self.pos = end;
        Ok(())
    }

    pub fn read_bytes(&mut self, count: usize) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(count).ok_or(FormatError::UnexpectedEof {
            offset: self.pos,
            needed: count,
            available: self.remaining(),
        })?;
        if end > self.data.len() {
            return Err(FormatError::UnexpectedEof {
                offset: self.pos,
                needed: count,
                available: self.remaining(),
            });
        }
        let slice = &self.data[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    pub fn read_array<const N: usize>(&mut self) -> Result<[u8; N]> {
        let bytes = self.read_bytes(N)?;
        let mut out = [0u8; N];
        out.copy_from_slice(bytes);
        Ok(out)
    }

    pub fn read_u8(&mut self) -> Result<u8> {
        Ok(self.read_array::<1>()?[0])
    }

    pub fn read_u16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(self.read_array::<2>()?))
    }

    pub fn read_u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.read_array::<4>()?))
    }

    pub fn read_u64(&mut self) -> Result<u64> {
        Ok(u64::from_le_bytes(self.read_array::<8>()?))
    }

    pub fn read_i32(&mut self) -> Result<i32> {
        Ok(i32::from_le_bytes(self.read_array::<4>()?))
    }

    pub fn read_f32(&mut self) -> Result<f32> {
        Ok(f32::from_le_bytes(self.read_array::<4>()?))
    }

    pub fn read_vec3(&mut self) -> Result<[f32; 3]> {
        Ok([self.read_f32()?, self.read_f32()?, self.read_f32()?])
    }

    pub fn read_vec4(&mut self) -> Result<[f32; 4]> {
        Ok([
            self.read_f32()?,
            self.read_f32()?,
            self.read_f32()?,
            self.read_f32()?,
        ])
    }

    /// Reads a null-terminated Latin-1/ASCII C string (matching `FUN_00419970`).
    pub fn read_cstr(&mut self) -> Result<String> {
        let start = self.pos;
        let Some(rel_nul) = self.data[start..].iter().position(|&b| b == 0) else {
            return Err(FormatError::UnexpectedEof {
                offset: start,
                needed: 1,
                available: self.remaining(),
            });
        };
        let raw = &self.data[start..start + rel_nul];
        self.pos = start + rel_nul + 1;
        Ok(decode_latin1(raw))
    }

    /// Reads a fixed-size buffer and trims at the first NUL byte.
    pub fn read_fixed_cstr(&mut self, len: usize) -> Result<String> {
        let raw = self.read_bytes(len)?;
        let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
        Ok(decode_latin1(&raw[..end]))
    }

    /// Reads a null-terminated string at an arbitrary absolute byte offset without moving `self.pos`.
    pub fn cstr_at(&self, offset: usize) -> Result<String> {
        if offset >= self.data.len() {
            return Err(FormatError::UnexpectedEof {
                offset,
                needed: 1,
                available: 0,
            });
        }
        let slice = &self.data[offset..];
        let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
        Ok(decode_latin1(&slice[..end]))
    }
}

/// Decodes raw Windows-1252 / Latin-1 bytes into UTF-8 losslessly (zero replacement errors on accented track names).
#[must_use]
pub fn decode_latin1(bytes: &[u8]) -> String {
    bytes.iter().map(|&b| b as char).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_primitives_and_cstr() {
        let buf = [1u8, 0, 2, 0, 0, 0, b'h', b'i', 0];
        let mut r = Reader::new(&buf);
        assert_eq!(r.read_u16().unwrap(), 1);
        assert_eq!(r.read_u32().unwrap(), 2);
        assert_eq!(r.read_cstr().unwrap(), "hi");
        assert!(r.is_eof());
    }

    #[test]
    fn rejects_eof_and_unterminated_cstr() {
        let mut r = Reader::new(b"ab");
        assert!(matches!(r.read_u32(), Err(FormatError::UnexpectedEof { .. })));
        assert!(matches!(r.read_cstr(), Err(FormatError::UnexpectedEof { .. })));
    }
}
