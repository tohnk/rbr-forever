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

use std::collections::{BTreeMap, BTreeSet};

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

#[derive(Clone, Copy, PartialEq, Eq)]
enum QuoteState {
    None,
    Single,
    Double,
    MultiSingle,
    MultiDouble,
}

/// Scans `line` starting in `qstate`, stripping `#` comments only when `qstate == QuoteState::None`,
/// and updating `qstate`, `brackets`, and `braces` across multi-line strings/arrays/inline tables.
fn scan_line_strip_comment<'a>(
    line: &'a str,
    qstate: &mut QuoteState,
    brackets: &mut i32,
    braces: &mut i32,
) -> &'a str {
    let bytes = line.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        match *qstate {
            QuoteState::Double => {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i] == b'"' {
                    *qstate = QuoteState::None;
                }
                i += 1;
            }
            QuoteState::Single => {
                if bytes[i] == b'\'' {
                    *qstate = QuoteState::None;
                }
                i += 1;
            }
            QuoteState::MultiDouble => {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i..].starts_with(b"\"\"\"") && bytes.get(i + 3) != Some(&b'"') {
                    *qstate = QuoteState::None;
                    i += 3;
                } else {
                    i += 1;
                }
            }
            QuoteState::MultiSingle => {
                if bytes[i..].starts_with(b"'''") && bytes.get(i + 3) != Some(&b'\'') {
                    *qstate = QuoteState::None;
                    i += 3;
                } else {
                    i += 1;
                }
            }
            QuoteState::None => {
                if bytes[i..].starts_with(b"\"\"\"") {
                    *qstate = QuoteState::MultiDouble;
                    i += 3;
                } else if bytes[i..].starts_with(b"'''") {
                    *qstate = QuoteState::MultiSingle;
                    i += 3;
                } else {
                    match bytes[i] {
                        b'"' => *qstate = QuoteState::Double,
                        b'\'' => *qstate = QuoteState::Single,
                        b'#' => return &line[..i],
                        b'[' => *brackets += 1,
                        b']' => *brackets -= 1,
                        b'{' => *braces += 1,
                        b'}' => *braces -= 1,
                        _ => {}
                    }
                    i += 1;
                }
            }
        }
    }
    line
}

fn record_inline_table_paths(
    prefix: &[String],
    val: &TomlValue,
    inline_tables: &mut BTreeSet<Vec<String>>,
    closed_tables: &mut BTreeSet<Vec<String>>,
) {
    if let TomlValue::Table(map) = val {
        inline_tables.insert(prefix.to_vec());
        closed_tables.insert(prefix.to_vec());
        for (k, v) in map {
            let mut child = prefix.to_vec();
            child.push(k.clone());
            record_inline_table_paths(&child, v, inline_tables, closed_tables);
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
    let mut explicit_tables: BTreeSet<Vec<String>> = BTreeSet::new();
    let mut closed_tables: BTreeSet<Vec<String>> = BTreeSet::new();
    let mut inline_tables: BTreeSet<Vec<String>> = BTreeSet::new();
    let mut current_path: Vec<String> = Vec::new();
    let lines: Vec<&str> = input.lines().collect();
    let mut line_idx = 0usize;

    while line_idx < lines.len() {
        let start_line_no = line_idx + 1;
        let raw_first = lines[line_idx];
        let mut qstate = QuoteState::None;
        let mut brackets = 0i32;
        let mut braces = 0i32;
        let first_stripped = scan_line_strip_comment(raw_first, &mut qstate, &mut brackets, &mut braces);
        let first_trimmed = first_stripped.trim();
        line_idx += 1;
        if first_trimmed.is_empty() && qstate == QuoteState::None {
            continue;
        }
        if qstate == QuoteState::None && first_trimmed.starts_with('[') && brackets == 0 && braces == 0 {
            if !first_trimmed.ends_with(']') {
                return Err(FormatError::Syntax {
                    format,
                    line: start_line_no,
                    detail: "unterminated table header".to_string(),
                });
            }
            let inner = first_trimmed[1..first_trimmed.len() - 1].trim();
            if inner.is_empty() || inner.starts_with('[') {
                return Err(FormatError::Syntax {
                    format,
                    line: start_line_no,
                    detail: "invalid or empty table header".to_string(),
                });
            }
            let path = parse_key_path(format, start_line_no, inner)?;
            if !explicit_tables.insert(path.clone()) || closed_tables.contains(&path) {
                return Err(FormatError::Syntax {
                    format,
                    line: start_line_no,
                    detail: format!("duplicate or reopened table header '[{}]'", path.join(".")),
                });
            }
            // Reject defining a subtable inside an immutable inline table.
            for prefix_len in 1..path.len() {
                if inline_tables.contains(&path[..prefix_len]) {
                    return Err(FormatError::Syntax {
                        format,
                        line: start_line_no,
                        detail: format!(
                            "cannot extend inline table '{}' via header '[{}]'",
                            path[..prefix_len].join("."),
                            path.join(".")
                        ),
                    });
                }
            }
            ensure_table_path(format, start_line_no, &mut root, &path)?;
            current_path = path;
            continue;
        }

        // Accumulate multi-line strings (`"""`/`'''`), arrays, and inline tables.
        let mut combined = if matches!(qstate, QuoteState::MultiDouble | QuoteState::MultiSingle) {
            first_stripped.trim_start().to_string()
        } else {
            first_trimmed.to_string()
        };
        while (matches!(qstate, QuoteState::MultiDouble | QuoteState::MultiSingle)
            || brackets > 0
            || braces > 0)
            && line_idx < lines.len()
        {
            let was_in_multiline =
                matches!(qstate, QuoteState::MultiDouble | QuoteState::MultiSingle);
            let next_raw = lines[line_idx];
            line_idx += 1;
            let next_part =
                scan_line_strip_comment(next_raw, &mut qstate, &mut brackets, &mut braces);
            if was_in_multiline {
                combined.push('\n');
                combined.push_str(next_part);
            } else {
                let next_trimmed = next_part.trim();
                if !next_trimmed.is_empty() {
                    combined.push(' ');
                    combined.push_str(next_trimmed);
                }
            }
        }
        if qstate != QuoteState::None || brackets > 0 || braces > 0 {
            return Err(FormatError::Syntax {
                format,
                line: start_line_no,
                detail: "unclosed multi-line string, array, or inline table".to_string(),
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
        let val = parse_value(format, start_line_no, val_part, 0)?;

        let mut full_path = current_path.clone();
        for seg in &key_segments {
            full_path.push(seg.clone());
            if inline_tables.contains(&full_path) {
                return Err(FormatError::Syntax {
                    format,
                    line: start_line_no,
                    detail: format!("cannot extend inline table '{}'", full_path.join(".")),
                });
            }
            // Dotted keys define a table that cannot later be reopened by a `[table]` header.
            closed_tables.insert(full_path.clone());
        }
        let tbl = ensure_table_path(format, start_line_no, &mut root, &full_path)?;
        if tbl.contains_key(&leaf_key) {
            return Err(FormatError::Syntax {
                format,
                line: start_line_no,
                detail: format!("duplicate key '{leaf_key}'"),
            });
        }
        let mut leaf_path = full_path;
        leaf_path.push(leaf_key.clone());
        record_inline_table_paths(&leaf_path, &val, &mut inline_tables, &mut closed_tables);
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

fn find_top_level_char(s: &str, needle: char) -> Option<usize> {
    let bytes = s.as_bytes();
    let needle_byte = u8::try_from(u32::from(needle)).ok();
    let mut qstate = QuoteState::None;
    let mut depth = 0i32;
    let mut i = 0usize;
    while i < bytes.len() {
        match qstate {
            QuoteState::Double => {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i] == b'"' {
                    qstate = QuoteState::None;
                }
                i += 1;
            }
            QuoteState::Single => {
                if bytes[i] == b'\'' {
                    qstate = QuoteState::None;
                }
                i += 1;
            }
            QuoteState::MultiDouble => {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i..].starts_with(b"\"\"\"") && bytes.get(i + 3) != Some(&b'"') {
                    qstate = QuoteState::None;
                    i += 3;
                } else {
                    i += 1;
                }
            }
            QuoteState::MultiSingle => {
                if bytes[i..].starts_with(b"'''") && bytes.get(i + 3) != Some(&b'\'') {
                    qstate = QuoteState::None;
                    i += 3;
                } else {
                    i += 1;
                }
            }
            QuoteState::None => {
                if bytes[i..].starts_with(b"\"\"\"") {
                    qstate = QuoteState::MultiDouble;
                    i += 3;
                } else if bytes[i..].starts_with(b"'''") {
                    qstate = QuoteState::MultiSingle;
                    i += 3;
                } else {
                    match bytes[i] {
                        b'"' => qstate = QuoteState::Double,
                        b'\'' => qstate = QuoteState::Single,
                        b'[' | b'{' => depth += 1,
                        b']' | b'}' => depth -= 1,
                        b if Some(b) == needle_byte && depth == 0 => return Some(i),
                        _ => {}
                    }
                    i += 1;
                }
            }
        }
    }
    None
}

fn split_top_level(s: &str, sep: char) -> Vec<&str> {
    let bytes = s.as_bytes();
    let sep_byte = u8::try_from(u32::from(sep)).ok();
    let mut parts = Vec::new();
    let mut start = 0usize;
    let mut qstate = QuoteState::None;
    let mut depth = 0i32;
    let mut i = 0usize;
    while i < bytes.len() {
        match qstate {
            QuoteState::Double => {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i] == b'"' {
                    qstate = QuoteState::None;
                }
                i += 1;
            }
            QuoteState::Single => {
                if bytes[i] == b'\'' {
                    qstate = QuoteState::None;
                }
                i += 1;
            }
            QuoteState::MultiDouble => {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                    continue;
                }
                if bytes[i..].starts_with(b"\"\"\"") && bytes.get(i + 3) != Some(&b'"') {
                    qstate = QuoteState::None;
                    i += 3;
                } else {
                    i += 1;
                }
            }
            QuoteState::MultiSingle => {
                if bytes[i..].starts_with(b"'''") && bytes.get(i + 3) != Some(&b'\'') {
                    qstate = QuoteState::None;
                    i += 3;
                } else {
                    i += 1;
                }
            }
            QuoteState::None => {
                if bytes[i..].starts_with(b"\"\"\"") {
                    qstate = QuoteState::MultiDouble;
                    i += 3;
                } else if bytes[i..].starts_with(b"'''") {
                    qstate = QuoteState::MultiSingle;
                    i += 3;
                } else {
                    match bytes[i] {
                        b'"' => qstate = QuoteState::Double,
                        b'\'' => qstate = QuoteState::Single,
                        b'[' | b'{' => depth += 1,
                        b']' | b'}' => depth -= 1,
                        b if Some(b) == sep_byte && depth == 0 => {
                            parts.push(&s[start..i]);
                            start = i + 1;
                        }
                        _ => {}
                    }
                    i += 1;
                }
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
        // TOML 1.0 forbids multi-line strings as keys.
        if p.starts_with("\"\"\"") || p.starts_with("'''") {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("multi-line string not allowed as TOML key '{p}'"),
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
    if raw.starts_with("\"\"\"") {
        if raw.len() < 6 || !raw.ends_with("\"\"\"") {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("unterminated multi-line basic string '{raw}'"),
            });
        }
        let inner = &raw[3..raw.len() - 3];
        let inner = inner
            .strip_prefix("\r\n")
            .or_else(|| inner.strip_prefix('\n'))
            .unwrap_or(inner);
        return parse_basic_string_body(format, line, inner, true);
    }
    if raw.starts_with("'''") {
        if raw.len() < 6 || !raw.ends_with("'''") {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("unterminated multi-line literal string '{raw}'"),
            });
        }
        let inner = &raw[3..raw.len() - 3];
        let inner = inner
            .strip_prefix("\r\n")
            .or_else(|| inner.strip_prefix('\n'))
            .unwrap_or(inner);
        if inner.contains("'''") {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("unexpected ''' inside literal string '{raw}'"),
            });
        }
        return Ok(inner.to_string());
    }
    if raw.starts_with('\'') && raw.ends_with('\'') && raw.len() >= 2 {
        let inner = &raw[1..raw.len() - 1];
        if inner.contains('\'') {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("unescaped single quote inside literal string '{raw}'"),
            });
        }
        return Ok(inner.to_string());
    }
    if !(raw.starts_with('"') && raw.ends_with('"') && raw.len() >= 2) {
        return Err(FormatError::Syntax {
            format,
            line,
            detail: format!("invalid quoted string '{raw}'"),
        });
    }
    let inner = &raw[1..raw.len() - 1];
    parse_basic_string_body(format, line, inner, false)
}

fn parse_basic_string_body(
    format: &'static str,
    line: usize,
    inner: &str,
    multiline: bool,
) -> Result<String> {
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    let mut consecutive_quotes = 0usize;
    while let Some(c) = chars.next() {
        if c == '"' {
            if !multiline {
                return Err(FormatError::Syntax {
                    format,
                    line,
                    detail: "unescaped quote inside basic string".to_string(),
                });
            }
            consecutive_quotes += 1;
            if consecutive_quotes >= 3 {
                return Err(FormatError::Syntax {
                    format,
                    line,
                    detail: "unexpected triple quote inside multi-line basic string".to_string(),
                });
            }
            out.push('"');
            continue;
        }
        consecutive_quotes = 0;
        if c == '\\' {
            match chars.next() {
                Some('b') => out.push('\u{0008}'),
                Some('f') => out.push('\u{000C}'),
                Some('n') => out.push('\n'),
                Some('r') => out.push('\r'),
                Some('t') => out.push('\t'),
                Some('\\') => out.push('\\'),
                Some('"') => out.push('"'),
                Some('u') => {
                    let ch = parse_unicode_escape(format, line, &mut chars, 4)?;
                    out.push(ch);
                }
                Some('U') => {
                    let ch = parse_unicode_escape(format, line, &mut chars, 8)?;
                    out.push(ch);
                }
                Some(other) => {
                    return Err(FormatError::Syntax {
                        format,
                        line,
                        detail: format!("invalid escape sequence '\\{other}'"),
                    });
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

fn parse_unicode_escape(
    format: &'static str,
    line: usize,
    chars: &mut std::str::Chars<'_>,
    digits: usize,
) -> Result<char> {
    let mut hex = String::with_capacity(digits);
    for _ in 0..digits {
        let Some(ch) = chars.next() else {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("truncated \\u/\\U unicode escape (expected {digits} hex digits)"),
            });
        };
        if !ch.is_ascii_hexdigit() {
            return Err(FormatError::Syntax {
                format,
                line,
                detail: format!("invalid hex digit '{ch}' in unicode escape"),
            });
        }
        hex.push(ch);
    }
    let code = u32::from_str_radix(&hex, 16).map_err(|_| FormatError::Syntax {
        format,
        line,
        detail: format!("invalid unicode scalar '{hex}'"),
    })?;
    char::from_u32(code).ok_or_else(|| FormatError::Syntax {
        format,
        line,
        detail: format!("invalid unicode scalar U+{code:04X}"),
    })
}

fn validate_digit_underscores(s: &str, radix: u32) -> bool {
    if s.is_empty() {
        return false;
    }
    let bytes = s.as_bytes();
    let is_digit = |b: u8| match radix {
        2 => b == b'0' || b == b'1',
        8 => (b'0'..=b'7').contains(&b),
        10 => b.is_ascii_digit(),
        16 => b.is_ascii_hexdigit(),
        _ => false,
    };
    if !is_digit(bytes[0]) || !is_digit(bytes[bytes.len() - 1]) {
        return false;
    }
    let mut prev_underscore = false;
    for &b in bytes {
        if b == b'_' {
            if prev_underscore {
                return false;
            }
            prev_underscore = true;
        } else if is_digit(b) {
            prev_underscore = false;
        } else {
            return false;
        }
    }
    true
}

fn validate_decimal_no_leading_zero(unsigned: &str) -> bool {
    if !validate_digit_underscores(unsigned, 10) {
        return false;
    }
    let bytes = unsigned.as_bytes();
    if bytes[0] == b'0' && bytes.len() > 1 {
        return false;
    }
    true
}

fn validate_toml_float(s: &str) -> bool {
    let body = s
        .strip_prefix('+')
        .or_else(|| s.strip_prefix('-'))
        .unwrap_or(s);
    if body.is_empty() {
        return false;
    }
    let (mantissa, exp_opt) = match body.find(['e', 'E']) {
        Some(idx) => (&body[..idx], Some(&body[idx + 1..])),
        None => (body, None),
    };
    if let Some(exp) = exp_opt {
        let exp_digits = exp
            .strip_prefix('+')
            .or_else(|| exp.strip_prefix('-'))
            .unwrap_or(exp);
        if !validate_digit_underscores(exp_digits, 10) {
            return false;
        }
    }
    if let Some((int_part, frac_part)) = mantissa.split_once('.') {
        validate_decimal_no_leading_zero(int_part) && validate_digit_underscores(frac_part, 10)
    } else {
        exp_opt.is_some() && validate_decimal_no_leading_zero(mantissa)
    }
}

/// Maximum nesting depth for TOML arrays and inline tables (`A1-O1-10`).
const MAX_TOML_VALUE_DEPTH: usize = 128;

fn parse_value(
    format: &'static str,
    line: usize,
    raw: &str,
    depth: usize,
) -> Result<TomlValue> {
    if depth >= MAX_TOML_VALUE_DEPTH {
        return Err(FormatError::Syntax {
            format,
            line,
            detail: "TOML nesting depth limit exceeded".to_string(),
        });
    }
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
        let parts = split_top_level(inner, ',');
        let last_idx = parts.len().saturating_sub(1);
        let mut items = Vec::new();
        for (idx, part) in parts.into_iter().enumerate() {
            let p = part.trim();
            if p.is_empty() {
                // TOML permits a single trailing comma in arrays, not empty/leading elements.
                if idx == last_idx && !items.is_empty() {
                    continue;
                }
                return Err(FormatError::Syntax {
                    format,
                    line,
                    detail: format!("empty element in TOML array '{s}'"),
                });
            }
            items.push(parse_value(format, line, p, depth + 1)?);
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
                    return Err(FormatError::Syntax {
                        format,
                        line,
                        detail: format!("empty entry or trailing comma in inline table '{s}'"),
                    });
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
                let v = parse_value(format, line, p[eq + 1..].trim(), depth + 1)?;
                let dst = ensure_table_path(format, line, &mut map, &segs)?;
                if dst.contains_key(&leaf) {
                    return Err(FormatError::Syntax {
                        format,
                        line,
                        detail: format!("duplicate key '{leaf}' in inline table"),
                    });
                }
                dst.insert(leaf, v);
            }
        }
        return Ok(TomlValue::Table(map));
    }

    if let Some((prefix_radix, digits)) = s
        .strip_prefix("0x")
        .or_else(|| s.strip_prefix("0X"))
        .map(|d| (16u32, d))
        .or_else(|| {
            s.strip_prefix("0o")
                .or_else(|| s.strip_prefix("0O"))
                .map(|d| (8u32, d))
        })
        .or_else(|| {
            s.strip_prefix("0b")
                .or_else(|| s.strip_prefix("0B"))
                .map(|d| (2u32, d))
        })
    {
        if validate_digit_underscores(digits, prefix_radix)
            && let Ok(v) = i64::from_str_radix(&digits.replace('_', ""), prefix_radix)
        {
            return Ok(TomlValue::Int(v));
        }
        return Err(FormatError::Syntax {
            format,
            line,
            detail: format!("invalid base-{prefix_radix} integer '{s}'"),
        });
    }

    let looks_float = s.contains('.') || s.contains('e') || s.contains('E');
    if !looks_float {
        let unsigned = s
            .strip_prefix('+')
            .or_else(|| s.strip_prefix('-'))
            .unwrap_or(s);
        if validate_decimal_no_leading_zero(unsigned)
            && let Ok(i) = s.replace('_', "").parse::<i64>()
        {
            return Ok(TomlValue::Int(i));
        }
    } else if validate_toml_float(s)
        && let Ok(f) = s.replace('_', "").parse::<f64>()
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

/// Formats a TOML key segment, quoting it if it cannot be written as a bare key.
pub(crate) fn format_toml_key_segment(seg: &str) -> String {
    if !seg.is_empty()
        && seg
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    {
        seg.to_string()
    } else {
        let mut out = String::with_capacity(seg.len() + 2);
        out.push('"');
        for ch in seg.chars() {
            match ch {
                '\\' => out.push_str("\\\\"),
                '"' => out.push_str("\\\""),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                _ => out.push(ch),
            }
        }
        out.push('"');
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toml_mini_strict_strings_duplicates_and_numbers() {
        // Reject unescaped interior quotes and invalid escapes.
        assert!(parse_toml_document("test", "a = \"x\" \"y\"\n").is_err());
        assert!(parse_toml_document("test", "a = 'x' 'y'\n").is_err());
        assert!(parse_toml_document("test", "a = \"bad\\q\"\n").is_err());
        // Support valid escapes + triple-quoted single-line strings.
        let doc = parse_toml_document(
            "test",
            "a = \"\"\"hi\"\"\"\nb = '''lo'''\nc = \"\\u0041\\b\\f\"\nd = 0o755\ne = 0b1010_0101\n",
        )
        .expect("valid escapes and radices");
        assert_eq!(doc.get("a").and_then(TomlValue::as_str), Some("hi"));
        assert_eq!(doc.get("b").and_then(TomlValue::as_str), Some("lo"));
        assert_eq!(doc.get("c").and_then(TomlValue::as_str), Some("A\u{0008}\u{000C}"));
        assert_eq!(doc.get("d").and_then(TomlValue::as_i64), Some(0o755));
        assert_eq!(doc.get("e").and_then(TomlValue::as_i64), Some(0b1010_0101));

        // Reject duplicate table headers, duplicate keys, and scalar overwriting a table.
        assert!(parse_toml_document("test", "[a]\nx = 1\n[a]\ny = 2\n").is_err());
        assert!(parse_toml_document("test", "x = 1\nx = 2\n").is_err());
        assert!(parse_toml_document("test", "[screen.center]\nw = 1\n[screen]\n").is_ok());
        assert!(parse_toml_document("test", "x = 1\n[x]\na = 2\n").is_err());
        assert!(parse_toml_document("test", "x = { a = 1, a = 2 }\n").is_err());

        // Reject malformed underscores, leading zeros, and empty array/table commas.
        assert!(parse_toml_document("test", "a = _1\n").is_err());
        assert!(parse_toml_document("test", "a = 1_\n").is_err());
        assert!(parse_toml_document("test", "a = 1__2\n").is_err());
        assert!(parse_toml_document("test", "a = 0x_1\n").is_err());
        assert!(parse_toml_document("test", "a = 01\n").is_err());
        assert!(parse_toml_document("test", "a = [1,,2]\n").is_err());
        assert!(parse_toml_document("test", "a = [,1]\n").is_err());
        assert!(parse_toml_document("test", "a = {,x = 1}\n").is_err());
        assert!(parse_toml_document("test", "a = [1, 2,]\n").is_ok());

        // True multi-line `"""`/`'''` strings with embedded quotes, `#`, `=`, `,`, and leading newline trim.
        let ml = parse_toml_document(
            "test",
            "m1 = \"\"\"\nline1\n\"hi # there\" = ok\n\"\"\"\nm2 = '''\nraw # 'quote'\n'''\narr = [\"\"\"a, \"b, c\" d\"\"\", \"x\"]\n",
        )
        .expect("multi-line triple-quoted strings");
        assert_eq!(
            ml.get("m1").and_then(TomlValue::as_str),
            Some("line1\n\"hi # there\" = ok\n")
        );
        assert_eq!(
            ml.get("m2").and_then(TomlValue::as_str),
            Some("raw # 'quote'\n")
        );
        let arr = ml.get("arr").and_then(TomlValue::as_array).expect("arr");
        assert_eq!(arr[0].as_str(), Some("a, \"b, c\" d"));
        assert_eq!(arr[1].as_str(), Some("x"));

        // Reject triple-quoted keys and reopening inline or dotted-key tables (`TG-R2-M2`).
        assert!(parse_toml_document("test", "\"\"\"key\"\"\" = 1\n").is_err());
        assert!(parse_toml_document("test", "'''key''' = 1\n").is_err());
        assert!(parse_toml_document("test", "[screen]\ncenter = { w = 1 }\n[screen.center]\nh = 2\n").is_err());
        assert!(parse_toml_document("test", "[screen]\ncenter.w = 1\n[screen.center]\nh = 2\n").is_err());
        assert!(parse_toml_document("test", "t = { a = 1 }\nt.b = 2\n").is_err());
    }
}
