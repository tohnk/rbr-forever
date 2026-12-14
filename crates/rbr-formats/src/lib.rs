//! Clean-room parsers and Virtual Filesystem (VFS) for Richard Burns Rally 1.02,
//! NGP 7.5 (rev 779), and RallySimFans (RSF) offline game assets.
//!
//! All binary layouts in this crate are derived independently from static analysis
//! of `RichardBurnsRally_SSE.exe`, `HedgeHog3D.dll`, and `Plugins/NGP.dll` plus
//! verification against unpacked RSF game assets.

pub mod arp;
pub mod bnk;
pub mod btb;
pub mod catalog;
pub mod col;
pub mod credits;
pub mod dat;
pub mod dds;
pub mod digidash;
pub mod directorscut;
pub mod dls;
pub mod eng;
pub mod fmod_studio;

pub use replay::StageWear;
pub mod fnc;
pub mod gauger;
pub mod generic_bnk;
pub mod ini;
pub mod lbs;
pub mod locale;
pub mod lsp;
pub mod mat;
pub mod menumap;
pub mod openrbrvr;
pub mod pacenote;
pub mod profile;
pub mod rbrhud;
pub mod reader;
pub mod replay;
pub mod scripts;
pub mod season;
pub mod setup;
pub mod sga;
pub mod sgc;
pub mod sgs;
pub mod sim_rig;
pub mod splash;
pub(crate) mod toml_mini;
pub mod triples;
pub mod trk;
pub mod vfs;
pub mod xfile;

use std::fmt;
use std::io;

/// Unified error type returned by `rbr-formats` parsers and VFS operations.
#[derive(Debug)]
pub enum FormatError {
    /// Underlying filesystem or ZIP I/O error.
    Io(io::Error),
    /// ZIP archive decoding error (`.rbz` containers).
    Zip(String),
    /// Unexpected end of input at `offset` while attempting to read `needed` bytes.
    UnexpectedEof { offset: usize, needed: usize, available: usize },
    /// Invalid file signature / magic header.
    InvalidMagic { expected: &'static str, actual: String },
    /// Unsupported binary format version.
    UnsupportedVersion { format: &'static str, version: u32 },
    /// Structural invariant violation (out-of-bounds offset, truncated chunk, invalid index).
    InvalidData { context: &'static str, detail: String },
    /// Text syntax error (INI / `.lsp` S-expression).
    Syntax { format: &'static str, line: usize, detail: String },
    /// Asset path not found in VFS.
    NotFound(String),
}

impl fmt::Display for FormatError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::Zip(msg) => write!(f, "ZIP/RBZ error: {msg}"),
            Self::UnexpectedEof { offset, needed, available } => {
                write!(
                    f,
                    "unexpected EOF at offset {offset:#x}: needed {needed} bytes, only {available} available"
                )
            }
            Self::InvalidMagic { expected, actual } => {
                write!(f, "invalid magic: expected {expected}, got {actual}")
            }
            Self::UnsupportedVersion { format, version } => {
                write!(f, "unsupported {format} version: {version}")
            }
            Self::InvalidData { context, detail } => {
                write!(f, "invalid {context} data: {detail}")
            }
            Self::Syntax { format, line, detail } => {
                write!(f, "{format} syntax error at line {line}: {detail}")
            }
            Self::NotFound(path) => write!(f, "asset not found: {path}"),
        }
    }
}

impl std::error::Error for FormatError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for FormatError {
    fn from(value: io::Error) -> Self {
        Self::Io(value)
    }
}

impl From<zip::result::ZipError> for FormatError {
    fn from(value: zip::result::ZipError) -> Self {
        Self::Zip(value.to_string())
    }
}

/// Convenience result alias for this crate.
pub type Result<T> = std::result::Result<T, FormatError>;
