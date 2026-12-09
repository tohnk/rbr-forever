//! Minimal zero-dependency TOML subset parser shared by `openRBRTriples.toml` and
//! `openRBRVR.toml` config loaders.
//!
//! Supports:
//! - `#` line and inline comments (outside quotes)
//! - `[table]` and `[table.subtable]` headers (bare or quoted path segments)
//! - `key = value` assignments with bare or quoted keys
//! - Scalar values: `bool`, `i64`, `f64` (including scientific notation), single- and double-quoted
//!   strings (with standard basic-string escapes)
//! - Homogeneous or mixed arrays `[v1, v2, ...]` (single-line or multi-line)
//! - Inline tables `{ k1 = v1, k2 = v2 }`

use std::collections::BTreeMap;

use crate::{FormatError, Result};

/// Parsed TOML value node.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum TomlValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    Array(Vec<Self>),
    Table(BTreeMap<String, Self>),
}

impl TomlValue {
    pub(crate) fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub(crate) fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(i) => Some(*i),
            _ => None,
        }
    }

    pub(crate) fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(f) if f.is_finite() => Some(*f),
            Self::Int(i) => Some(*i as f64),
            _ => None,
        }
    }

    pub(crate) fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub(crate) fn as_array(&self) -> Option<&[Self]> {
        match self {
            Self::Array(a) => Some(a.as_slice()),
            _ => None,
        }
    }

    pub(crate) fn as_table(&self) -> Option<&BTreeMap<String, Self>> {
        match self {
            Self::Table(t) => Some(t),
            _ => None,
        }
    }
}

/// Parses a TOML document into a nested root table.
pub(crate) fn parse_toml_document(
    format: &'static str,
    input: &str,
) -> Result<BTreeMap<String, TomlValue>> {
    let input = input.strip_prefix('\u{feff}').unwrap_or(input);
    let mut root: BTreeMap<String, TomlValue> = BTreeMap::new();
    let mut current_path: Vec<String> = Vec::new();
    let lines: Vec<&str> = input.lines().collect();
    let mut line_idx = 0usize;

    while line_idx < lines.len() {
        let start_line_no = line_idx + 1;
        let stripped = strip_comment(lines[line_idx]).trim();
        line_idx += 1;
        if stripped.is_empty() {
            continue;
        }
        if stripped.starts_with('[') {
            if !stripped.ends_with(']') {
                return Err(FormatError::Syntax {
                    format,
                    line: start_line_no,
                    detail: "unterminated table header".to_string(),
                });
            }
            let inner = stripped[1..stripped.len() - 1].trim();
            if inner.is_empty() || inner.starts_with('[') {
                return Err(FormatError::Syntax {
                    format,
                    line: start_line_no,
                    detail: "invalid or empty table header".to_string(),
                });
            }
            let path = parse_key_path(format, start_line_no, inner)?;
            ensure_table_path(format, start_line_no, &mut root, &path)?;
            current_path = path;
            continue;
        }

        // Accumulate multi-line arrays/inline tables when brackets/braces are unbalanced.
        let mut combined = stripped.to_string();
        while has_unclosed_delimiters(&combined) && line_idx < lines.len() {
            let next_part = strip_comment(lines[line_idx]).trim();
            line_idx += 1;
            if !next_part.is_empty() {
                combined.push(' ');
                combined.push_str(next_part);
            }
        }
        if has_unclosed_delimiters(&combined) {
            return Err(FormatError::Syntax {
                format,
                line: start_line_no,
                detail: "unclosed array or inline table".to_string(),
            });
        }

        let Some(eq_pos) = find_top_level_char(&combined, '=') else {
            return Err(FormatError::Syntax {
                format,
                line: start_line_no,
                detail: format!("expected 'key = value', got '{combined}'"),
            });
        };
        let key_part = combined[..eq_pos].trim();
        let val_part = combined[eq_pos + 1..].trim();
        let mut key_segments = parse_key_path(format, start_line_no, key_part)?;
        let Some(leaf_key) = key_segments.pop() else {
            return Err(FormatError::Syntax {
                format,
                line: start_line_no,
                detail: "empty key".to_string(),
            });
        };
        let val = parse_value(format, start_line_no, val_part)?;

        let mut full_path = current_path.clone();
        full_path.extend(key_segments);
        let tbl = ensure_table_path(format, start_line_no, &mut root, &full_path)?;
        tbl.insert(leaf_key, val);
    }

    Ok(root)
}

fn ensure_table_path<'a>(
    format: &'static str,
    line: usize,
    root: &'a mut BTreeMap<String, TomlValue>,
    path: &[String],
) -> Result<&'a mut BTreeMap<String, TomlValue>> {
    let mut cur = root;
    for seg in path {
        let entry = cur
            .entry(seg.clone())
            .or_insert_with(|| TomlValue::Table(BTreeMap::new()));
        cur = match entry {
            TomlValue::Table(t) => t,
            _ => {
                return Err(FormatError::Syntax {
                    format,
                    line,
                    detail: format!("key '{seg}' is not a table"),
                });
            }
        };
    }
    Ok(cur)
}

fn strip_comment(line: &str) -> &str {
    let bytes = line.as_bytes();
    let mut i = 0;
    let mut in_single = false;
    let mut in_double = false;
    while i < bytes.len() {
        let b = bytes[i];
        if in_double {
            if b == b'\\' && i + 1 < bytes.len() {
                i += 2;
                continue;
            }
            if b == b'"' {
                in_double = false;
            }
        } else if in_single {
            if b == b'\'' {
                in_single = false;
            }
        } else {
            match b {
                b'"' => in_double = true,
                b'\'' => in_single = true,
                b'#' => return &line[..i],
                _ => {}
            }
        }
        i += 1;
    }
    line
}

fn has_unclosed_delimiters(s: &str) -> bool {
    let bytes = s.as_bytes();
    let mut i = 0;
    let mut in_single = false;
    let mut in_double = false;
    let mut brackets = 0i32;
    let mut braces = 0i32;
    while i < bytes.len() {
        let b = bytes[i];
        if in_double {
            if b == b'\\' && i + 1 < bytes.len() {
                i += 2;
                continue;
            }
            if b == b'"' {
                in_double = false;
            }
        } else if in_single {
            if b == b'\'' {
                in_single = false;
            }
        } else {
            match b {
                b'"' => in_double = true,
                b'\'' => in_single = true,
                b'[' => brackets += 1,
                b']' => brackets -= 1,
                b'{' => braces += 1,
                b'}' => braces -= 1,
                _ => {}
            }
        }
        i += 1;
    }
    brackets > 0 || braces > 0
}

fn find_top_level_char(s: &str, needle: char) -> Option<usize> {
    let mut in_single = false;
    let mut in_double = false;
    let mut escape = false;
    let mut depth = 0i32;
    for (idx, ch) in s.char_indices() {
        if in_double {
            if escape {
                escape = false;
                continue;
            }
            if ch == '\\' {
                escape = true;
            } else if ch == '"' {
                in_double = false;
            }
        } else if in_single {
            if ch == '\'' {
                in_single = false;
            }
        } else {
            match ch {
                '"' => in_double = true,
                '\'' => in_single = true,
                '[' | '{' => depth += 1,
                ']' | '}' => depth -= 1,
                c if c == needle && depth == 0 => return Some(idx),
                _ => {}
            }
        }
    }
    None
}

fn split_top_level(s: &str, sep: char) -> Vec<&str> {
    let mut parts = Vec::new();
    let mut start = 0usize;
    let mut in_single = false;
    let mut in_double = false;
    let mut escape = false;
    let mut depth = 0i32;
    for (idx, ch) in s.char_indices() {
        if in_double {
            if escape {
                escape = false;
                continue;
            }
            if ch == '\\' {
                escape = true;
            } else if ch == '"' {
                in_double = false;
            }
        } else if in_single {
            if ch == '\'' {
                in_single = false;
            }
        } else {
            match ch {
                '"' => in_double = true,
                '\'' => in_single = true,
                '[' | '{' => depth += 1,
                ']' | '}' => depth -= 1,
                c if c == sep && depth == 0 => {
                    parts.push(&s[start..idx]);
                    start = idx + ch.len_utf8();
                }
                _ => {}
            }
        }
    }
    parts.push(&s[start..]);
    parts
}

fn parse_key_path(format: &'static str, line: usize, raw: &str) -> Result<Vec<String>> {
    let parts = split_top_level(raw, '.');
    let mut out = Vec::with_capacity(parts.len());
    for part in parts {
        let p = part.trim();
        if p.is_empty() {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("empty key segment in '{raw}'"),
            });
        }
        if (p.starts_with('"') && p.ends_with('"') && p.len() >= 2)
            || (p.starts_with('\'') && p.ends_with('\'') && p.len() >= 2)
        {
            out.push(parse_string(format, line, p)?);
        } else if p
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            out.push(p.to_string());
        } else {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("invalid bare key '{p}'"),
            });
        }
    }
    Ok(out)
}

fn parse_string(format: &'static str, line: usize, raw: &str) -> Result<String> {
    if raw.starts_with('\'') && raw.ends_with('\'') && raw.len() >= 2 {
        return Ok(raw[1..raw.len() - 1].to_string());
    }
    if !(raw.starts_with('"') && raw.ends_with('"') && raw.len() >= 2) {
        return Err(FormatError::Syntax {
            format,
            line,
            detail: format!("invalid quoted string '{raw}'"),
        });
    }
    let inner = &raw[1..raw.len() - 1];
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    while let Some(c) = chars.next() {
        if c == '\\' {
            match chars.next() {
                Some('n') => out.push('\n'),
                Some('r') => out.push('\r'),
                Some('t') => out.push('\t'),
                Some('\\') => out.push('\\'),
                Some('"') => out.push('"'),
                Some(other) => {
                    out.push('\\');
                    out.push(other);
                }
                None => {
                    return Err(FormatError::Syntax {
                        format,
                        line,
                        detail: "unterminated escape in string".to_string(),
                    });
                }
            }
        } else {
            out.push(c);
        }
    }
    Ok(out)
}

fn parse_value(format: &'static str, line: usize, raw: &str) -> Result<TomlValue> {
    let s = raw.trim();
    if s.is_empty() {
        return Err(FormatError::Syntax {
            format,
            line,
            detail: "missing value".to_string(),
        });
    }
    if s == "true" {
        return Ok(TomlValue::Bool(true));
    }
    if s == "false" {
        return Ok(TomlValue::Bool(false));
    }
    if s.starts_with('"') || s.starts_with('\'') {
        return Ok(TomlValue::Str(parse_string(format, line, s)?));
    }
    if s.starts_with('[') && s.ends_with(']') {
        let inner = s[1..s.len() - 1].trim();
        if inner.is_empty() {
            return Ok(TomlValue::Array(Vec::new()));
        }
        let mut items = Vec::new();
        for part in split_top_level(inner, ',') {
            let p = part.trim();
            if p.is_empty() {
                continue;
            }
            items.push(parse_value(format, line, p)?);
        }
        return Ok(TomlValue::Array(items));
    }
    if s.starts_with('{') && s.ends_with('}') {
        let inner = s[1..s.len() - 1].trim();
        let mut map = BTreeMap::new();
        if !inner.is_empty() {
            for part in split_top_level(inner, ',') {
                let p = part.trim();
                if p.is_empty() {
                    continue;
                }
                let Some(eq) = find_top_level_char(p, '=') else {
                    return Err(FormatError::Syntax {
                        format,
                        line,
                        detail: format!("invalid inline table entry '{p}'"),
                    });
                };
                let mut segs = parse_key_path(format, line, p[..eq].trim())?;
                let leaf = segs.pop().ok_or_else(|| FormatError::Syntax {
                    format,
                    line,
                    detail: "empty inline table key".to_string(),
                })?;
                let v = parse_value(format, line, p[eq + 1..].trim())?;
                let dst = ensure_table_path(format, line, &mut map, &segs)?;
                dst.insert(leaf, v);
            }
        }
        return Ok(TomlValue::Table(map));
    }

    let cleaned = s.replace('_', "");
    if let Some(hex) = cleaned.strip_prefix("0x").or_else(|| cleaned.strip_prefix("0X"))
        && let Ok(v) = i64::from_str_radix(hex, 16)
    {
        return Ok(TomlValue::Int(v));
    }
    let looks_float = cleaned.contains('.') || cleaned.contains('e') || cleaned.contains('E');
    if !looks_float
        && let Ok(i) = cleaned.parse::<i64>()
    {
        return Ok(TomlValue::Int(i));
    }
    if let Ok(f) = cleaned.parse::<f64>()
        && f.is_finite()
    {
        return Ok(TomlValue::Float(f));
    }
    Err(FormatError::Syntax {
        format,
        line,
        detail: format!("unrecognized TOML value '{s}'"),
    })
}
