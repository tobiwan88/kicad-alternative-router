use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DruExpr {
    Net(String),
    Class(String),
    Not(Box<DruExpr>),
    And(Vec<DruExpr>),
    Or(Vec<DruExpr>),
}

struct Parser {
    chars: Vec<char>,
    pos: usize,
}

impl Parser {
    fn skip_ws(&mut self) {
        while self.peek().is_some_and(|c| c.is_whitespace()) {
            self.pos += 1;
        }
    }
    fn peek(&self) -> Option<char> {
        self.chars.get(self.pos).copied()
    }
    fn eat(&mut self, s: &str) -> bool {
        let rest: String = self.chars.iter().skip(self.pos).take(s.len()).collect();
        if rest == s {
            self.pos += s.chars().count();
            true
        } else {
            false
        }
    }
    fn expect(&mut self, c: char) -> Result<(), String> {
        self.skip_ws();
        if self.peek() == Some(c) {
            self.pos += 1;
            Ok(())
        } else {
            Err(format!("expected '{c}' at position {}", self.pos))
        }
    }
    fn ident(&mut self) -> Result<String, String> {
        self.skip_ws();
        let start = self.pos;
        while self.peek().is_some_and(|c| c.is_alphanumeric() || c == '_') {
            self.pos += 1;
        }
        if self.pos == start {
            return Err(format!("expected identifier at position {start}"));
        }
        Ok(self.chars[start..self.pos].iter().collect())
    }
    fn quoted(&mut self) -> Result<String, String> {
        self.skip_ws();
        let q = self.peek().ok_or("expected quoted string, found end")?;
        if q != '\'' && q != '"' {
            return Err(format!("expected quoted string at position {}", self.pos));
        }
        self.pos += 1;
        let mut out = String::new();
        loop {
            match self.peek() {
                None => return Err("unterminated quoted string".to_string()),
                Some(c) if c == q => {
                    self.pos += 1;
                    return Ok(out);
                }
                Some('\\') => {
                    self.pos += 1;
                    match self.peek() {
                        Some(n) => {
                            out.push(n);
                            self.pos += 1;
                        }
                        None => return Err("unterminated quoted string".to_string()),
                    }
                }
                Some(c) => {
                    out.push(c);
                    self.pos += 1;
                }
            }
        }
    }
    fn parse_or(&mut self) -> Result<DruExpr, String> {
        let mut parts = vec![self.parse_and()?];
        loop {
            self.skip_ws();
            if self.eat("||") {
                parts.push(self.parse_and()?);
            } else {
                break;
            }
        }
        Ok(if parts.len() == 1 {
            parts.pop().unwrap()
        } else {
            DruExpr::Or(parts)
        })
    }
    fn parse_and(&mut self) -> Result<DruExpr, String> {
        let mut parts = vec![self.parse_unary()?];
        loop {
            self.skip_ws();
            if self.eat("&&") {
                parts.push(self.parse_unary()?);
            } else {
                break;
            }
        }
        Ok(if parts.len() == 1 {
            parts.pop().unwrap()
        } else {
            DruExpr::And(parts)
        })
    }
    fn parse_unary(&mut self) -> Result<DruExpr, String> {
        self.skip_ws();
        match self.peek() {
            Some('!') => {
                self.pos += 1;
                Ok(DruExpr::Not(Box::new(self.parse_unary()?)))
            }
            Some('(') => {
                self.pos += 1;
                let e = self.parse_or()?;
                self.expect(')')?;
                Ok(e)
            }
            _ => self.parse_predicate(),
        }
    }
    fn parse_predicate(&mut self) -> Result<DruExpr, String> {
        let side = self.ident()?;
        if side != "A" {
            return Err(format!(
                "unsupported DRU side '{side}': only 'A' predicates are supported"
            ));
        }
        self.expect('.')?;
        let field = self.ident()?;
        if field.eq_ignore_ascii_case("hasNetclass") {
            self.expect('(')?;
            let v = self.quoted()?;
            self.expect(')')?;
            return Ok(DruExpr::Class(v));
        }
        let is_net = field.eq_ignore_ascii_case("NetName");
        let is_class = field.eq_ignore_ascii_case("NetClass");
        if !is_net && !is_class {
            return Err(format!("unsupported DRU predicate 'A.{field}'"));
        }
        self.skip_ws();
        let neg = if self.eat("==") {
            false
        } else if self.eat("!=") {
            true
        } else {
            return Err(format!(
                "expected '==' or '!=' after 'A.{field}' at position {}",
                self.pos
            ));
        };
        let v = self.quoted()?;
        let e = if is_net {
            DruExpr::Net(v)
        } else {
            DruExpr::Class(v)
        };
        Ok(if neg { DruExpr::Not(Box::new(e)) } else { e })
    }
}

pub fn parse_dru_expr(input: &str) -> Result<DruExpr, String> {
    if input.trim().is_empty() {
        return Err("empty DRU condition".to_string());
    }
    let mut p = Parser {
        chars: input.chars().collect(),
        pos: 0,
    };
    let e = p.parse_or()?;
    p.skip_ws();
    if p.pos != p.chars.len() {
        return Err(format!(
            "trailing characters in DRU condition at position {}",
            p.pos
        ));
    }
    Ok(e)
}

fn glob_match(pattern: &str, text: &str) -> bool {
    let p: Vec<char> = pattern.chars().collect();
    let t: Vec<char> = text.chars().collect();
    let mut dp = vec![vec![false; t.len() + 1]; p.len() + 1];
    dp[0][0] = true;
    for i in 1..=p.len() {
        if p[i - 1] == '*' {
            dp[i][0] = dp[i - 1][0];
        }
    }
    for i in 1..=p.len() {
        for j in 1..=t.len() {
            dp[i][j] = match p[i - 1] {
                '*' => dp[i - 1][j] || dp[i][j - 1],
                '?' => dp[i - 1][j - 1],
                c => dp[i - 1][j - 1] && c == t[j - 1],
            };
        }
    }
    dp[p.len()][t.len()]
}

fn canon_class(s: &str) -> String {
    let t = s.trim().to_ascii_lowercase();
    if t == "kicad_default" {
        "default".to_string()
    } else {
        t
    }
}

fn class_matches(pattern: &str, net_class: &str) -> bool {
    let want = canon_class(pattern);
    net_class
        .split(',')
        .any(|tok| glob_match(&want, &canon_class(tok)))
}

pub fn eval_dru_expr(expr: &DruExpr, net_name: &str, net_class: &str) -> bool {
    match expr {
        DruExpr::Net(p) => glob_match(p, net_name),
        DruExpr::Class(p) => class_matches(p, net_class),
        DruExpr::Not(e) => !eval_dru_expr(e, net_name, net_class),
        DruExpr::And(v) => v.iter().all(|e| eval_dru_expr(e, net_name, net_class)),
        DruExpr::Or(v) => v.iter().any(|e| eval_dru_expr(e, net_name, net_class)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_and_evaluates_glob_not_and_parens() {
        let e = parse_dru_expr(
            "(A.hasNetclass('DDR3_DATA_LB') && A.NetName != '/DRAM/SDQM0') || A.NetName == '/DRAM/SDQS1*' || A.NetName == '/DRAM/SDQM1'",
        )
        .unwrap();
        assert!(eval_dru_expr(&e, "/DRAM/DQ0", "DDR3_DATA_LB"));
        assert!(!eval_dru_expr(&e, "/DRAM/SDQM0", "DDR3_DATA_LB"));
        assert!(eval_dru_expr(&e, "/DRAM/SDQS1P", "Default"));
        assert!(eval_dru_expr(&e, "/DRAM/SDQM1", "Default"));
        assert!(!eval_dru_expr(&e, "/DRAM/DQ8", "DDR3_DATA_HB"));
    }
    #[test]
    fn class_matches_comma_list_and_kicad_default_alias() {
        let e = parse_dru_expr("A.NetClass == 'Default'").unwrap();
        assert!(eval_dru_expr(&e, "X", "kicad_default"));
        assert!(eval_dru_expr(&e, "X", "EMMC,kicad_default"));
        assert!(eval_dru_expr(&e, "X", "EMMC, Default"));
        assert!(!eval_dru_expr(&e, "X", "EMMC"));
        let e2 = parse_dru_expr("A.hasNETCLASS(\"PoE\")").unwrap();
        assert!(eval_dru_expr(&e2, "X", "PoE"));
        let e3 = parse_dru_expr("!A.NetName == 'GND'").unwrap();
        assert!(!eval_dru_expr(&e3, "GND", "Default"));
    }
    #[test]
    fn rejects_unknown_predicates_and_b_side() {
        assert!(parse_dru_expr("A.insideArea('X')").is_err());
        assert!(parse_dru_expr("B.NetName == 'X'").is_err());
        assert!(parse_dru_expr("A.NetName == 'X' junk").is_err());
        assert!(parse_dru_expr("").is_err());
        assert!(parse_dru_expr("A.Foo == 'X'").is_err());
    }
}
