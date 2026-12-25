use thiserror::Error;

#[derive(Debug, Error)]
pub enum SexprError {
    #[error("unexpected EOF at byte {0}")]
    UnexpectedEof(usize),
    #[error("unexpected closing paren at byte {0}")]
    UnexpectedClose(usize),
    #[error("unterminated string starting at byte {0}")]
    UnterminatedString(usize),
}

#[derive(Debug, Clone, PartialEq)]
pub enum Sexpr {
    Atom(String),
    List(Vec<Sexpr>),
}

impl Sexpr {
    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Sexpr::Atom(s) => Some(s.as_str()),
            Sexpr::List(_) => None,
        }
    }

    pub fn as_list(&self) -> Option<&[Sexpr]> {
        match self {
            Sexpr::List(v) => Some(v.as_slice()),
            Sexpr::Atom(_) => None,
        }
    }

    pub fn head(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }

    pub fn child(&self, key: &str) -> Option<&[Sexpr]> {
        self.as_list()?
            .iter()
            .find(|item| item.head() == Some(key))?
            .as_list()
    }

    pub fn children<'a>(&'a self, key: &'a str) -> impl Iterator<Item = &'a [Sexpr]> {
        self.as_list()
            .into_iter()
            .flat_map(|v| v.iter())
            .filter(move |item| item.head() == Some(key))
            .filter_map(|item| item.as_list())
    }
}

/// Parses Specctra DSN / KiCad DRU S-expressions into a tree.
/// Handles `(parser (string_quote <ch>) ...)` safely by recognizing `"` quotes
/// (default in KiCad DSN and `.kicad_dru`).
pub fn parse_sexpr(input: &str) -> Result<Sexpr, SexprError> {
    let bytes = input.as_bytes();
    let mut i = 0usize;
    let mut quote_char = b'"';
    let mut stack: Vec<Vec<Sexpr>> = Vec::new();
    let mut root: Option<Sexpr> = None;

    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        // Handle `#` line comments in `.kicad_dru`
        if b == b'#' {
            while i < bytes.len() && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        if b == b'(' {
            stack.push(Vec::new());
            i += 1;
            continue;
        }
        if b == b')' {
            let list = stack.pop().ok_or(SexprError::UnexpectedClose(i))?;
            // Detect `(string_quote <ch>)` inside `(parser ...)` to honor custom quote chars.
            if list.len() == 2 && list[0].as_atom() == Some("string_quote") {
                if let Some(q) = list[1].as_atom() {
                    if q.len() == 1 {
                        quote_char = q.as_bytes()[0];
                    }
                }
            }
            let node = Sexpr::List(list);
            if let Some(parent) = stack.last_mut() {
                parent.push(node);
            } else {
                root = Some(node);
                break;
            }
            i += 1;
            continue;
        }
        if b == quote_char {
            let start = i;
            i += 1;
            let mut s = String::new();
            let mut closed = false;
            while i < bytes.len() {
                let c = bytes[i];
                if c == b'\\' && i + 1 < bytes.len() {
                    i += 1;
                    s.push(bytes[i] as char);
                    i += 1;
                    continue;
                }
                if c == quote_char {
                    i += 1;
                    closed = true;
                    break;
                }
                s.push(c as char);
                i += 1;
            }
            if !closed {
                return Err(SexprError::UnterminatedString(start));
            }
            let node = Sexpr::Atom(s);
            if let Some(parent) = stack.last_mut() {
                parent.push(node);
            } else {
                root = Some(node);
            }
            continue;
        }
        // Unquoted atom (UTF-8 safe)
        let start = i;
        while i < bytes.len() {
            let c = bytes[i];
            if c.is_ascii_whitespace() || c == b'(' || c == b')' {
                break;
            }
            i += 1;
        }
        let atom = input[start..i].to_string();
        let node = Sexpr::Atom(atom);
        if let Some(parent) = stack.last_mut() {
            parent.push(node);
        } else {
            root = Some(node);
        }
    }

    if !stack.is_empty() {
        return Err(SexprError::UnexpectedEof(bytes.len()));
    }
    root.ok_or(SexprError::UnexpectedEof(0))
}

/// Parses a sequence of top-level S-expressions (e.g. `.kicad_dru` files).
pub fn parse_sexpr_list(input: &str) -> Result<Vec<Sexpr>, SexprError> {
    let wrapped = format!("(__root__ {input}\n)");
    match parse_sexpr(&wrapped)? {
        Sexpr::List(mut items) => {
            if !items.is_empty() {
                items.remove(0);
            }
            Ok(items)
        }
        Sexpr::Atom(_) => Ok(Vec::new()),
    }
}

/// Escape an atom for Specctra S-expression output.
pub fn quote_atom(s: &str) -> String {
    if s.is_empty()
        || s.bytes().any(|b| {
            b.is_ascii_whitespace()
                || matches!(
                    b,
                    b'(' | b')' | b'"' | b'/' | b'\\' | b'[' | b']' | b'+' | b'-' | b':' | b';'
                )
        })
    {
        let escaped = s.replace('\\', "\\\\").replace('"', "\\\"");
        format!("\"{escaped}\"")
    } else {
        s.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_nested_and_quoted() {
        let s = r#"(pcb "my board.dsn" (resolution um 10) (rule (width 200)))"#;
        let tree = parse_sexpr(s).unwrap();
        assert_eq!(tree.head(), Some("pcb"));
        assert_eq!(tree.as_list().unwrap()[1].as_atom(), Some("my board.dsn"));
        let res = tree.child("resolution").unwrap();
        assert_eq!(res[1].as_atom(), Some("um"));
        assert_eq!(res[2].as_atom(), Some("10"));
    }

    #[test]
    fn parses_dru_multi_top_level() {
        let s = r#"
        (version 1)
        # comment
        (rule "r1" (constraint clearance (min 0.15mm)))
        "#;
        let list = parse_sexpr_list(s).unwrap();
        assert_eq!(list.len(), 2);
        assert_eq!(list[0].head(), Some("version"));
        assert_eq!(list[1].head(), Some("rule"));
    }
}
