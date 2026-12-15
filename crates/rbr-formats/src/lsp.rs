//! S-expression parser for RBR 1.02 and NGP 7.5 `.lsp` physics files.
//!
//! Handles `physics/physics.lsp` (both vanilla 80 KB and NGP 7.5 197 KB),
//! `physics/localphysics.lsp`, tire parameter `.lsp` files (`michelin/`, `pirelli/`),
//! and car physics `.lsp` files (`common.lsp`, `gravel.lsp`, `tarmac.lsp`, `snow.lsp`,
//! `r_*.lsp`, and custom NGP car packs).

use crate::reader::decode_latin1;
use crate::{FormatError, Result};

/// A single node in an RBR `.lsp` S-expression tree.
#[derive(Debug, Clone, PartialEq)]
pub enum LspValue {
    /// Quoted string literal, e.g. `"PhysicsEngine"` or `"CAR_ROOT"`.
    String(String),
    /// Unquoted identifier / symbol, e.g. `DefManager`, `InverseMass`.
    Atom(String),
    /// Numeric literal (parsed as `f64` for exact representation of both ints and floats).
    Number(f64),
    /// Parenthesized list `(a b c ...)`.
    List(Vec<LspValue>),
}

impl LspValue {
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(s) | Self::Atom(s) => Some(s.as_str()),
            _ => None,
        }
    }

    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(n) => Some(*n),
            _ => None,
        }
    }

    #[must_use]
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Number(n) if n.fract() == 0.0 && *n >= i64::MIN as f64 && *n <= i64::MAX as f64 => {
                Some(*n as i64)
            }
            _ => None,
        }
    }

    #[must_use]
    pub fn as_list(&self) -> Option<&[LspValue]> {
        match self {
            Self::List(items) => Some(items.as_slice()),
            _ => None,
        }
    }
}

/// Top-level parsed `.lsp` document.
#[derive(Debug, Clone)]
pub struct LspDocument {
    pub roots: Vec<LspValue>,
    /// Count of stray trailing `)` tokens at EOF after the final root expression
    /// (observed in original Warthog `Physics/michelin/tyres.lsp` and `Physics/pirelli/tyres.lsp`,
    /// both of which end with one extra `)`).
    pub trailing_extra_parens: usize,
}

/// A typed `(TypeName (InstanceName Key Val ...))` entry inside a `DefManager` block.
#[derive(Debug, Clone)]
pub struct LspDefEntry<'a> {
    pub def_type: &'a str,
    pub def_name: &'a str,
    pub body: &'a [LspValue],
}

/// A named key-value block `Key ("Header" Key Val ...)` inside an `.lsp` list
/// (used by `CarSetup`, `r_*.lsp`, `Engine`, `Drive`, `SpringDamper`, `Tyre`, `MaterialManager`, etc.).
#[derive(Debug, Clone, Copy)]
pub struct LspBlock<'a> {
    pub header: &'a str,
    pub body: &'a [LspValue],
}

impl<'a> LspBlock<'a> {
    #[must_use]
    pub fn from_list(list: &'a [LspValue]) -> Option<Self> {
        let header = list.first()?.as_str()?;
        Some(Self {
            header,
            body: &list[1..],
        })
    }

    #[must_use]
    pub fn field_values(&self, key: &str) -> Option<&'a [LspValue]> {
        lookup_field_values(self.body, key)
    }

    #[must_use]
    pub fn field_f64(&self, key: &str) -> Option<f64> {
        self.field_values(key)?.first()?.as_f64()
    }

    #[must_use]
    pub fn field_i64(&self, key: &str) -> Option<i64> {
        self.field_values(key)?.first()?.as_i64()
    }

    #[must_use]
    pub fn field_vec3(&self, key: &str) -> Option<[f64; 3]> {
        let vals = self.field_values(key)?;
        if vals.len() < 3 {
            return None;
        }
        Some([vals[0].as_f64()?, vals[1].as_f64()?, vals[2].as_f64()?])
    }

    /// Finds a nested `Key ("Header" ...)` sub-block inside `self.body` (case-insensitive).
    #[must_use]
    pub fn sub_block(&self, key: &str) -> Option<Self> {
        let vals = self.field_values(key)?;
        let list = vals.first()?.as_list()?;
        Self::from_list(list)
    }
}

/// Finds a key (case-insensitive) inside `body` and returns the trailing values until the next non-numeric key or list.
#[must_use]
pub fn lookup_field_values<'a>(body: &'a [LspValue], key: &str) -> Option<&'a [LspValue]> {
    for (i, item) in body.iter().enumerate() {
        if let LspValue::Atom(atom) = item
            && atom.eq_ignore_ascii_case(key)
        {
            let start = i + 1;
            if start >= body.len() {
                return Some(&[]);
            }
            // Single list/string value or sequence of numeric scalars (e.g. vec3)
            if matches!(body[start], LspValue::List(_) | LspValue::String(_)) {
                return Some(&body[start..=start]);
            }
            let mut end = start;
            while end < body.len() && matches!(body[end], LspValue::Number(_)) {
                end += 1;
            }
            if end == start {
                // Atom value
                return Some(&body[start..=start]);
            }
            return Some(&body[start..end]);
        }
    }
    None
}

impl<'a> LspDefEntry<'a> {
    /// Returns this definition entry as an `LspBlock` for accessing sub-blocks and fields.
    #[must_use]
    pub const fn as_block(&self) -> LspBlock<'a> {
        LspBlock {
            header: self.def_name,
            body: self.body,
        }
    }

    /// Finds a key (case-insensitive) inside `body` and returns the trailing values until the next non-numeric key or list.
    #[must_use]
    pub fn field_values(&self, key: &str) -> Option<&'a [LspValue]> {
        lookup_field_values(self.body, key)
    }

    #[must_use]
    pub fn field_f64(&self, key: &str) -> Option<f64> {
        self.field_values(key)?.first()?.as_f64()
    }

    #[must_use]
    pub fn field_vec3(&self, key: &str) -> Option<[f64; 3]> {
        let vals = self.field_values(key)?;
        if vals.len() < 3 {
            return None;
        }
        Some([vals[0].as_f64()?, vals[1].as_f64()?, vals[2].as_f64()?])
    }

    #[must_use]
    pub fn sub_block(&self, key: &str) -> Option<LspBlock<'a>> {
        self.as_block().sub_block(key)
    }
}

impl LspDocument {
    /// Parses `.lsp` bytes (Latin-1 safe, strips optional UTF-8 BOM).
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self> {
        let bytes = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
        let text = decode_latin1(bytes);
        Self::parse_str(&text)
    }

    /// Parses an `.lsp` S-expression document (stripping any leading UTF-8 BOM `\u{feff}`).
    pub fn parse_str(input: &str) -> Result<Self> {
        let input = input.strip_prefix('\u{feff}').unwrap_or(input);
        let mut lex = Lexer::new(input);
        let mut roots = Vec::new();
        let mut trailing_extra_parens = 0usize;
        while let Some(tok) = lex.next_token()? {
            match tok {
                Token::RParen(line) if !roots.is_empty() => {
                    // Retail RBR's NTweak parser stops once the root list closes; tolerate
                    // trailing `)` only if nothing besides `)` follows until EOF.
                    trailing_extra_parens += 1;
                    while let Some(next) = lex.next_token()? {
                        match next {
                            Token::RParen(_) => trailing_extra_parens += 1,
                            _ => {
                                return Err(FormatError::Syntax {
                                    format: "lsp",
                                    line,
                                    detail: "unexpected ')' followed by additional tokens"
                                        .to_string(),
                                });
                            }
                        }
                    }
                    break;
                }
                other => roots.push(parse_expr(other, &mut lex)?),
            }
        }
        Ok(Self {
            roots,
            trailing_extra_parens,
        })
    }

    /// Returns the primary root block `(("Header" ...))` of an RBR `.lsp` file
    /// (e.g. `"PhysicsEngine"`, `"CarSetup"`, or `"(null)"`).
    #[must_use]
    pub fn root_block(&self) -> Option<LspBlock<'_>> {
        let outer = self.roots.first()?.as_list()?;
        let inner = outer.first()?.as_list()?;
        LspBlock::from_list(inner)
    }

    /// Iterates every `("Type" ("Name" ...))` definition inside any `DefManager (...)` section.
    #[must_use]
    pub fn def_entries(&self) -> Vec<LspDefEntry<'_>> {
        let mut out = Vec::new();
        for root in &self.roots {
            collect_def_managers(root, &mut out);
        }
        out
    }

    /// Counts total AST nodes across the document (useful for sanity/completeness checks).
    #[must_use]
    pub fn node_count(&self) -> usize {
        let mut total = 0usize;
        let mut stack: Vec<&LspValue> = self.roots.iter().collect();
        while let Some(node) = stack.pop() {
            total += 1;
            if let LspValue::List(items) = node {
                stack.extend(items.iter());
            }
        }
        total
    }
}

fn collect_def_managers<'a>(root: &'a LspValue, out: &mut Vec<LspDefEntry<'a>>) {
    let Some(root_items) = root.as_list() else {
        return;
    };
    let mut stack: Vec<(&'a [LspValue], usize)> = vec![(root_items, 0)];
    while let Some((items, idx)) = stack.last_mut() {
        if *idx >= items.len() {
            stack.pop();
            continue;
        }
        let i = *idx;
        if let LspValue::Atom(a) = &items[i]
            && a.eq_ignore_ascii_case("DefManager")
            && let Some(defs) = items.get(i + 1).and_then(LspValue::as_list)
        {
            for def in defs {
                if let Some(pair) = def.as_list()
                    && pair.len() >= 2
                    && let Some(def_type) = pair[0].as_str()
                    && let Some(inner) = pair[1].as_list()
                    && let Some(def_name) = inner.first().and_then(LspValue::as_str)
                {
                    out.push(LspDefEntry {
                        def_type,
                        def_name,
                        body: &inner[1..],
                    });
                }
            }
            *idx = i + 2;
            continue;
        }
        *idx = i + 1;
        if let Some(child_items) = items[i].as_list() {
            stack.push((child_items, 0));
        }
    }
}

#[derive(Debug)]
enum Token {
    LParen(usize),
    RParen(usize),
    String(String),
    Atom(String),
}

struct Lexer<'a> {
    bytes: &'a [u8],
    pos: usize,
    line: usize,
}

impl<'a> Lexer<'a> {
    const fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
            line: 1,
        }
    }

    fn skip_ws_and_comments(&mut self) {
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            match b {
                b'\n' => {
                    self.line += 1;
                    self.pos += 1;
                }
                b if b.is_ascii_whitespace() || b == b',' || b == 0x0B || b == 0x00 => {
                    self.pos += 1;
                }
                b';' => {
                    while self.pos < self.bytes.len() && self.bytes[self.pos] != b'\n' {
                        self.pos += 1;
                    }
                }
                b'/' if self.bytes.get(self.pos + 1) == Some(&b'/') => {
                    while self.pos < self.bytes.len() && self.bytes[self.pos] != b'\n' {
                        self.pos += 1;
                    }
                }
                b'/' if self.bytes.get(self.pos + 1) == Some(&b'*') => {
                    self.pos += 2;
                    let mut closed = false;
                    while self.pos + 1 < self.bytes.len() {
                        if self.bytes[self.pos] == b'\n' {
                            self.line += 1;
                        }
                        if self.bytes[self.pos] == b'*' && self.bytes[self.pos + 1] == b'/' {
                            self.pos += 2;
                            closed = true;
                            break;
                        }
                        self.pos += 1;
                    }
                    if !closed {
                        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'\n' {
                            self.line += 1;
                        }
                        self.pos = self.bytes.len();
                    }
                }
                _ => break,
            }
        }
    }

    fn next_token(&mut self) -> Result<Option<Token>> {
        self.skip_ws_and_comments();
        if self.pos >= self.bytes.len() {
            return Ok(None);
        }
        let start_line = self.line;
        match self.bytes[self.pos] {
            b'(' => {
                self.pos += 1;
                Ok(Some(Token::LParen(start_line)))
            }
            b')' => {
                self.pos += 1;
                Ok(Some(Token::RParen(start_line)))
            }
            b'"' => {
                self.pos += 1;
                let mut raw = Vec::new();
                while self.pos < self.bytes.len() {
                    let b = self.bytes[self.pos];
                    self.pos += 1;
                    match b {
                        b'"' => {
                            let s = String::from_utf8(raw).map_err(|e| FormatError::Syntax {
                                format: "lsp",
                                line: start_line,
                                detail: e.to_string(),
                            })?;
                            return Ok(Some(Token::String(s)));
                        }
                        b'\\' if self.pos < self.bytes.len() => {
                            let esc = self.bytes[self.pos];
                            self.pos += 1;
                            match esc {
                                b'n' => raw.push(b'\n'),
                                b't' => raw.push(b'\t'),
                                b'r' => raw.push(b'\r'),
                                other => raw.push(other),
                            }
                        }
                        b'\n' => {
                            self.line += 1;
                            raw.push(b'\n');
                        }
                        other => raw.push(other),
                    }
                }
                Err(FormatError::Syntax {
                    format: "lsp",
                    line: start_line,
                    detail: "unterminated string literal".to_string(),
                })
            }
            _ => {
                let start = self.pos;
                while self.pos < self.bytes.len() {
                    let b = self.bytes[self.pos];
                    if b.is_ascii_whitespace()
                        || b == 0x0B
                        || matches!(b, b'(' | b')' | b'"' | b';' | b',')
                    {
                        break;
                    }
                    if b == b'/' && matches!(self.bytes.get(self.pos + 1), Some(b'/' | b'*')) {
                        break;
                    }
                    self.pos += 1;
                }
                let raw = std::str::from_utf8(&self.bytes[start..self.pos])
                    .map_err(|e| FormatError::Syntax {
                        format: "lsp",
                        line: start_line,
                        detail: e.to_string(),
                    })?;
                Ok(Some(Token::Atom(raw.to_string())))
            }
        }
    }
}

const MAX_LSP_DEPTH: usize = 256;

fn parse_expr(first: Token, lex: &mut Lexer<'_>) -> Result<LspValue> {
    let mut stack: Vec<(usize, Vec<LspValue>)> = Vec::new();
    let mut current = first;
    loop {
        let maybe_val = match current {
            Token::LParen(open_line) => {
                if stack.len() >= MAX_LSP_DEPTH {
                    return Err(FormatError::Syntax {
                        format: "lsp",
                        line: open_line,
                        detail: format!("maximum nesting depth ({MAX_LSP_DEPTH}) exceeded"),
                    });
                }
                stack.push((open_line, Vec::new()));
                None
            }
            Token::RParen(line) => {
                if let Some((_, items)) = stack.pop() {
                    Some(LspValue::List(items))
                } else {
                    return Err(FormatError::Syntax {
                        format: "lsp",
                        line,
                        detail: "unexpected ')'".to_string(),
                    });
                }
            }
            Token::String(s) => Some(LspValue::String(s)),
            Token::Atom(atom) => {
                if let Ok(num) = atom.parse::<f64>()
                    && num.is_finite()
                {
                    Some(LspValue::Number(num))
                } else {
                    Some(LspValue::Atom(atom))
                }
            }
        };

        if let Some(val) = maybe_val {
            if let Some((_, parent_items)) = stack.last_mut() {
                parent_items.push(val);
            } else {
                return Ok(val);
            }
        }

        match lex.next_token()? {
            Some(tok) => current = tok,
            None => {
                let open_line = stack.last().map_or(lex.line, |&(l, _)| l);
                return Err(FormatError::Syntax {
                    format: "lsp",
                    line: open_line,
                    detail: "unclosed '('".to_string(),
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_car_def_manager_and_extracts_fields() {
        let src = r#"
        (("PhysicsEngine"
          ; sample comment
          DefManager (("Car" ("CAR_ROOT"
                              CarId 5
                              InverseMass 0.000714
                              vecLocalInverseInertiaDiagonal 0.00075 0.00169 0.00075
                              PhysicsRevision_NGP 779)))))
        "#;
        let doc = LspDocument::parse_str(src).unwrap();
        let defs = doc.def_entries();
        assert_eq!(defs.len(), 1);
        assert_eq!(defs[0].def_type, "Car");
        assert_eq!(defs[0].def_name, "CAR_ROOT");
        assert_eq!(defs[0].field_f64("CarId"), Some(5.0));
        assert_eq!(defs[0].field_f64("PhysicsRevision_NGP"), Some(779.0));
        assert_eq!(
            defs[0].field_vec3("vecLocalInverseInertiaDiagonal"),
            Some([0.00075, 0.00169, 0.00075])
        );
    }

    #[test]
    fn rejects_unbalanced_parens_and_tracks_eof_extra_paren() {
        assert!(matches!(
            LspDocument::parse_str("(a (b c)"),
            Err(FormatError::Syntax { .. })
        ));
        assert!(matches!(
            LspDocument::parse_str(")"),
            Err(FormatError::Syntax { .. })
        ));
        assert!(matches!(
            LspDocument::parse_str("(a)) (b)"),
            Err(FormatError::Syntax { .. })
        ));
        let doc = LspDocument::parse_str("(a b))").unwrap();
        assert_eq!(doc.roots.len(), 1);
        assert_eq!(doc.trailing_extra_parens, 1);
    }
}
