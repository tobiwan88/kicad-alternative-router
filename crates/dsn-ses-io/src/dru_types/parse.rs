#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ItemKind {
    Track,
    Pad,
    Via,
    PthPad,
    NpthPad,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum NetRel {
    Any,
    Same,
    Different,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct TypeCond {
    pub a: Option<ItemKind>,
    pub b: Option<ItemKind>,
    pub net_rel: NetRel,
}

impl TypeCond {
    pub fn matches_single(self, kind: ItemKind) -> bool {
        (self.a == Some(kind) && self.b.is_none()) || (self.b == Some(kind) && self.a.is_none())
    }

    pub fn matches_pair(self, k1: ItemKind, k2: ItemKind) -> bool {
        (self.a == Some(k1) && self.b == Some(k2)) || (self.a == Some(k2) && self.b == Some(k1))
    }
}

fn strip_outer_parens(mut s: &str) -> Option<&str> {
    loop {
        s = s.trim();
        if !s.starts_with('(') || !s.ends_with(')') {
            return Some(s);
        }
        let mut depth = 0i32;
        let mut quote: Option<char> = None;
        let mut escape = false;
        let mut wraps_all = true;
        let bytes = s.as_bytes();
        for (i, ch) in s.char_indices() {
            if let Some(q) = quote {
                if escape {
                    escape = false;
                } else if ch == '\\' {
                    escape = true;
                } else if ch == q {
                    quote = None;
                }
                continue;
            }
            match ch {
                '\'' | '"' => quote = Some(ch),
                '(' => depth += 1,
                ')' => {
                    depth -= 1;
                    if depth < 0 {
                        return None;
                    }
                    if depth == 0 && i + ch.len_utf8() < bytes.len() {
                        wraps_all = false;
                    }
                }
                _ => {}
            }
        }
        if quote.is_some() || depth != 0 {
            return None;
        }
        if wraps_all {
            s = &s[1..s.len() - 1];
        } else {
            return Some(s);
        }
    }
}

fn split_and_clauses(cond: &str) -> Option<Vec<&str>> {
    let mut parts = Vec::new();
    let mut start = 0usize;
    let mut depth = 0i32;
    let mut quote: Option<char> = None;
    let mut escape = false;
    let mut it = cond.char_indices().peekable();
    while let Some((i, ch)) = it.next() {
        if let Some(q) = quote {
            if escape {
                escape = false;
            } else if ch == '\\' {
                escape = true;
            } else if ch == q {
                quote = None;
            }
            continue;
        }
        match ch {
            '\'' | '"' => quote = Some(ch),
            '(' => depth += 1,
            ')' => {
                depth -= 1;
                if depth < 0 {
                    return None;
                }
            }
            '|' if it.peek().is_some_and(|&(_, next)| next == '|') => return None,
            '&' if depth == 0 && it.peek().is_some_and(|&(_, next)| next == '&') => {
                let clause = cond[start..i].trim();
                if clause.is_empty() {
                    return None;
                }
                parts.push(clause);
                it.next();
                start = i + 2;
            }
            _ => {}
        }
    }
    if quote.is_some() || depth != 0 {
        return None;
    }
    let tail = cond[start..].trim();
    if tail.is_empty() {
        return None;
    }
    parts.push(tail);
    Some(parts)
}

fn parse_exact_quoted(s: &str) -> Option<&str> {
    let s = s.trim();
    let mut chars = s.char_indices();
    let (_, q) = chars.next()?;
    if q != '\'' && q != '"' {
        return None;
    }
    let mut escape = false;
    for (i, ch) in chars {
        if escape {
            escape = false;
        } else if ch == '\\' {
            escape = true;
        } else if ch == q {
            let end = i + ch.len_utf8();
            if s[end..].trim().is_empty() {
                return Some(&s[1..i]);
            }
            return None;
        }
    }
    None
}

fn merge_kind(slot: &mut Option<ItemKind>, next: ItemKind) -> bool {
    match (*slot, next) {
        (None, k) => {
            *slot = Some(k);
            true
        }
        (Some(cur), k) if cur == k => true,
        (Some(ItemKind::Pad), k @ (ItemKind::PthPad | ItemKind::NpthPad))
        | (Some(k @ (ItemKind::PthPad | ItemKind::NpthPad)), ItemKind::Pad) => {
            *slot = Some(k);
            true
        }
        _ => false,
    }
}

fn split_cmp(clause: &str) -> Option<(&str, bool, &str)> {
    let mut quote: Option<char> = None;
    let mut escape = false;
    let bytes = clause.as_bytes();
    for (i, ch) in clause.char_indices() {
        if let Some(q) = quote {
            if escape {
                escape = false;
            } else if ch == '\\' {
                escape = true;
            } else if ch == q {
                quote = None;
            }
            continue;
        }
        match ch {
            '\'' | '"' => quote = Some(ch),
            '=' if bytes.get(i + 1) == Some(&b'=') => {
                return Some((clause[..i].trim(), false, clause[i + 2..].trim()));
            }
            '!' if bytes.get(i + 1) == Some(&b'=') => {
                return Some((clause[..i].trim(), true, clause[i + 2..].trim()));
            }
            '!' => return None,
            _ => {}
        }
    }
    None
}

pub(super) fn parse_type_cond(cond: &str) -> Option<TypeCond> {
    let trimmed = strip_outer_parens(cond)?;
    if trimmed.is_empty() {
        return None;
    }
    let clauses = split_and_clauses(trimmed)?;
    let mut out = TypeCond {
        a: None,
        b: None,
        net_rel: NetRel::Any,
    };
    for raw in clauses {
        let clause = strip_outer_parens(raw)?;
        let (lhs, is_ne, rhs) = split_cmp(clause)?;
        if matches!(
            (lhs, rhs),
            ("A.Net", "B.Net")
                | ("B.Net", "A.Net")
                | ("A.NetCode", "B.NetCode")
                | ("B.NetCode", "A.NetCode")
        ) {
            let rel = if is_ne {
                NetRel::Different
            } else {
                NetRel::Same
            };
            if out.net_rel != NetRel::Any && out.net_rel != rel {
                return None;
            }
            out.net_rel = rel;
            continue;
        }
        if is_ne {
            return None;
        }
        let (side, field) = lhs.split_once('.')?;
        let slot = match side {
            "A" => &mut out.a,
            "B" => &mut out.b,
            _ => return None,
        };
        let val = parse_exact_quoted(rhs)?;
        // In KiCad DRC, a pad's Type is 'Pad'; 'Through-hole'/'NPTH, mechanical' live on Pad_Type.
        let kind = match field {
            "Type" => match val {
                "Track" => ItemKind::Track,
                "Pad" => ItemKind::Pad,
                "Via" => ItemKind::Via,
                _ => return None,
            },
            "Pad_Type" => match val {
                "Through-hole" => ItemKind::PthPad,
                "NPTH, mechanical" | "NPTH" => ItemKind::NpthPad,
                _ => return None,
            },
            _ => return None,
        };
        if !merge_kind(slot, kind) {
            return None;
        }
    }
    (out.a.is_some() || out.b.is_some()).then_some(out)
}

pub(crate) fn parse_same_ref_cond(cond: &str) -> Option<String> {
    let trimmed = strip_outer_parens(cond)?;
    if trimmed.is_empty() {
        return None;
    }
    let clauses = split_and_clauses(trimmed)?;
    let mut a_pad = false;
    let mut b_pad = false;
    let mut ref_a: Option<&str> = None;
    let mut ref_b: Option<&str> = None;
    for raw in clauses {
        let clause = strip_outer_parens(raw)?;
        let (lhs, is_ne, rhs) = split_cmp(clause)?;
        if is_ne {
            if !matches!(
                (lhs, rhs),
                ("A.Net", "B.Net")
                    | ("B.Net", "A.Net")
                    | ("A.NetCode", "B.NetCode")
                    | ("B.NetCode", "A.NetCode")
            ) {
                return None;
            }
            continue;
        }
        let val = parse_exact_quoted(rhs)?;
        match lhs {
            "A.Type" if val == "Pad" => a_pad = true,
            "B.Type" if val == "Pad" => b_pad = true,
            "A.Reference" if !val.is_empty() => {
                if ref_a.is_some_and(|cur| cur != val) {
                    return None;
                }
                ref_a = Some(val);
            }
            "B.Reference" if !val.is_empty() => {
                if ref_b.is_some_and(|cur| cur != val) {
                    return None;
                }
                ref_b = Some(val);
            }
            _ => return None,
        }
    }
    match (a_pad == b_pad, ref_a, ref_b) {
        (true, Some(ra), Some(rb)) if ra == rb => Some(ra.to_string()),
        _ => None,
    }
}
