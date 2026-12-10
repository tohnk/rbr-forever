//! Retail Credits script parser (`misc.rbz:Misc/credz_E.txt`).
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` (`CCreditsDaemon`):
//! - `0x0055ac00`: loads `Misc\credz_E.txt` and invokes `0x0055a8a0`
//! - `0x0055a8a0`: splits pages on `#` (`0x23`), stops at `$` (`0x24`), normalizes `\r` -> space
//! - `0x0055a9d0`: renders page `page_idx % (num_hashes + 1)` with 4 line classes:
//!   - leading `@` (`0x40`): heading style (`4`), localized key resolved via `bstrings.*`
//!   - leading `£` (`0xA3`): body style (`3`), localized key resolved via `bstrings.*`
//!   - leading `*` (`0x2A`): heading style (`4`), literal text
//!   - any other text: body style (`3`), literal text
//! - `0x0055ab90`: advances page every `4.0 s` (`0x0072d150`)
//! - `0x0055abc0`: message `0x40000020` advances page on non-zero arg or resets to page 0.

use std::path::Path;

use crate::locale::LocaleStringTable;
use crate::vfs::{read_rbz_entry, resolve_path_ci};

/// Retail `CCreditsDaemon::Update` page dwell time in seconds (`rbr_sse_non4gb:0x0055ab9b`).
///
/// Provenance: rbr_sse_non4gb:0x0055ab90
pub const RETAIL_CREDITS_PAGE_DURATION_S: f32 = 4.0;

/// Visual line class matching `CCreditsDaemon::Render` (`rbr_sse_non4gb:0x0055aac7..0x0055ab36`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CreditsLineStyle {
    /// Accent/heading style (retail style `4`: `@KEY` or `*LITERAL`).
    Heading,
    /// Regular body style (retail style `3`: `£KEY` or plain literal).
    Body,
    /// Intentional blank vertical spacer between groups.
    Spacer,
}

/// One parsed line inside a retail Credits page.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CreditsLine {
    pub style: CreditsLineStyle,
    /// Localization key in `Strings/bstrings.*` when prefixed with `@` or `£`.
    pub localized_key: Option<String>,
    /// Literal CP1252-decoded text (or fallback text when `localized_key` is `Some`).
    pub text: String,
}

/// One screen/page of retail Credits separated by `#` in `Misc/credz_E.txt`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CreditsPage {
    pub lines: Vec<CreditsLine>,
}

/// Complete parsed retail Credits document (`Misc/credz_E.txt`).
///
/// Provenance: rbr_sse_non4gb:0x0055a8a0, rbr_sse_non4gb:0x0055a9d0, rbr_sse_non4gb:0x0055ac00
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CreditsDocument {
    pub pages: Vec<CreditsPage>,
}

fn decode_cp1252_byte(b: u8) -> char {
    match b {
        0x80 => '\u{20AC}',
        0x82 => '\u{201A}',
        0x83 => '\u{0192}',
        0x84 => '\u{201E}',
        0x85 => '\u{2026}',
        0x86 => '\u{2020}',
        0x87 => '\u{2021}',
        0x88 => '\u{02C6}',
        0x89 => '\u{2030}',
        0x8A => '\u{0160}',
        0x8B => '\u{2039}',
        0x8C => '\u{0152}',
        0x8E => '\u{017D}',
        0x91 => '\u{2018}',
        0x92 => '\u{2019}',
        0x93 => '\u{201C}',
        0x94 => '\u{201D}',
        0x95 => '\u{2022}',
        0x96 => '\u{2013}',
        0x97 => '\u{2014}',
        0x98 => '\u{02DC}',
        0x99 => '\u{2122}',
        0x9A => '\u{0161}',
        0x9B => '\u{203A}',
        0x9C => '\u{0153}',
        0x9E => '\u{017E}',
        0x9F => '\u{0178}',
        other => char::from(other),
    }
}

fn decode_cp1252(bytes: &[u8]) -> String {
    bytes.iter().copied().map(decode_cp1252_byte).collect()
}

impl CreditsDocument {
    /// Parses `Misc/credz_E.txt` bytes matching `rbr_sse_non4gb:0x0055a8a0` & `0x0055a9d0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0055a8a0, rbr_sse_non4gb:0x0055a9d0
    #[must_use]
    pub fn parse(raw: &[u8]) -> Self {
        let end = raw.iter().position(|&b| b == b'$').unwrap_or(raw.len());
        let decoded = decode_cp1252(&raw[..end]);

        let mut pages = Vec::new();
        let mut cur_lines: Vec<CreditsLine> = Vec::new();

        for raw_line in decoded.split('\n') {
            let trimmed = raw_line.trim_end_matches('\r').trim();
            if trimmed == "#" {
                while matches!(cur_lines.last(), Some(l) if l.style == CreditsLineStyle::Spacer) {
                    cur_lines.pop();
                }
                pages.push(CreditsPage {
                    lines: std::mem::take(&mut cur_lines),
                });
                continue;
            }
            if trimmed.is_empty() {
                if !cur_lines.is_empty()
                    && !matches!(cur_lines.last(), Some(l) if l.style == CreditsLineStyle::Spacer)
                {
                    cur_lines.push(CreditsLine {
                        style: CreditsLineStyle::Spacer,
                        localized_key: None,
                        text: String::new(),
                    });
                }
                continue;
            }
            if let Some(key) = trimmed.strip_prefix('@') {
                let k = key.trim().to_string();
                cur_lines.push(CreditsLine {
                    style: CreditsLineStyle::Heading,
                    localized_key: Some(k.clone()),
                    text: k,
                });
            } else if let Some(key) = trimmed.strip_prefix('\u{00A3}') {
                let k = key.trim().to_string();
                cur_lines.push(CreditsLine {
                    style: CreditsLineStyle::Body,
                    localized_key: Some(k.clone()),
                    text: k,
                });
            } else if let Some(lit) = trimmed.strip_prefix('*') {
                cur_lines.push(CreditsLine {
                    style: CreditsLineStyle::Heading,
                    localized_key: None,
                    text: lit.trim().to_string(),
                });
            } else {
                cur_lines.push(CreditsLine {
                    style: CreditsLineStyle::Body,
                    localized_key: None,
                    text: trimmed.to_string(),
                });
            }
        }

        while matches!(cur_lines.last(), Some(l) if l.style == CreditsLineStyle::Spacer) {
            cur_lines.pop();
        }
        if !cur_lines.is_empty() || pages.is_empty() {
            pages.push(CreditsPage { lines: cur_lines });
        }
        Self { pages }
    }

    /// Loads `Misc/credz_E.txt` from loose files first, then `misc.rbz` (`rbr_sse_non4gb:0x0055ac00`).
    #[must_use]
    pub fn load_from_game_root(game_root: &Path) -> Option<Self> {
        if let Some(loose) = resolve_path_ci(game_root, "Misc/credz_E.txt")
            && let Ok(bytes) = std::fs::read(&loose)
        {
            return Some(Self::parse(&bytes));
        }
        let misc_rbz = resolve_path_ci(game_root, "misc.rbz")?;
        let bytes = read_rbz_entry(&misc_rbz, "Misc/credz_E.txt").ok()?;
        Some(Self::parse(&bytes))
    }

    /// Number of `#`-delimited credits pages (`0` only when completely empty).
    #[must_use]
    pub fn page_count(&self) -> usize {
        self.pages.len()
    }

    /// Resolves all lines on `page_idx % page_count()` using `strings` (`Strings/bstrings.*`)
    /// for `@KEY` and `£KEY` entries, returning `(style, display_text)` pairs.
    #[must_use]
    pub fn resolve_page(
        &self,
        page_idx: usize,
        strings: Option<&LocaleStringTable>,
    ) -> Vec<(CreditsLineStyle, String)> {
        if self.pages.is_empty() {
            return Vec::new();
        }
        let page = &self.pages[page_idx % self.pages.len()];
        page.lines
            .iter()
            .map(|line| {
                let txt = if let Some(key) = &line.localized_key {
                    strings
                        .and_then(|s| s.get_clean(key))
                        .map(str::to_string)
                        .unwrap_or_else(|| line.text.clone())
                } else {
                    line.text.clone()
                };
                (line.style, txt)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_credz_tags_pages_and_terminator() {
        let raw = b"@C_PUBSCI \r\nwww.sci.co.uk\r\n\r\n*CUSTOM HEAD\r\n\xa3C_VR\r\n#\r\nPage 2\r\n$\r\nIGNORED\r\n";
        let doc = CreditsDocument::parse(raw);
        assert_eq!(doc.page_count(), 2);
        assert_eq!(doc.pages[0].lines[0].style, CreditsLineStyle::Heading);
        assert_eq!(doc.pages[0].lines[0].localized_key.as_deref(), Some("C_PUBSCI"));
        assert_eq!(doc.pages[0].lines[1].text, "www.sci.co.uk");
        assert_eq!(doc.pages[0].lines[2].style, CreditsLineStyle::Spacer);
        assert_eq!(doc.pages[0].lines[3].style, CreditsLineStyle::Heading);
        assert_eq!(doc.pages[0].lines[3].localized_key, None);
        assert_eq!(doc.pages[0].lines[3].text, "CUSTOM HEAD");
        assert_eq!(doc.pages[0].lines[4].style, CreditsLineStyle::Body);
        assert_eq!(doc.pages[0].lines[4].localized_key.as_deref(), Some("C_VR"));
        assert_eq!(doc.pages[1].lines.len(), 1);
        assert_eq!(doc.pages[1].lines[0].text, "Page 2");
    }

    #[test]
    fn shipped_credz_e_txt_parses_28_pages_and_resolves_all_bstrings_keys() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("misc.rbz").is_file() {
            return;
        }
        let doc = CreditsDocument::load_from_game_root(&root).expect("load Misc/credz_E.txt");
        assert_eq!(doc.page_count(), 28);
        let strings = LocaleStringTable::load_from_game_root(&root, "eng").expect("bstrings.eng");
        let mut key_count = 0usize;
        for page in &doc.pages {
            for line in &page.lines {
                if let Some(key) = &line.localized_key {
                    assert!(
                        strings.get_clean(key).is_some(),
                        "credz_E.txt key '{key}' missing in Strings/bstrings.eng"
                    );
                    key_count += 1;
                }
            }
        }
        assert!(key_count >= 65);
        // Verify CP1252 diacritics decoded properly (e.g. Carl Tönsgård on page 1).
        let p1 = doc.resolve_page(1, Some(&strings));
        assert!(
            p1.iter().any(|(_, t)| t.contains("Tönsgård")),
            "expected CP1252 diacritic name on page 1, got {p1:?}"
        );
    }
}
