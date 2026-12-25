use crate::sexpr::{parse_sexpr_list, Sexpr};
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum DruError {
    #[error("failed to parse .kicad_dru: {0}")]
    Parse(#[from] crate::sexpr::SexprError),
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DruRules {
    pub inner_pth_hole_clearance_nm: Option<i64>,
    pub global_min_clearance_nm: Option<i64>,
    pub min_annular_width_nm: Option<i64>,
    pub pad_pair_overrides: Vec<PadPairClearanceOverride>,
    pub raw_rule_count: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PadPairClearanceOverride {
    pub rule_name: String,
    pub reference: String,
    pub min_clearance_nm: i64,
}

fn parse_length_nm(token: &str) -> Option<i64> {
    let t = token.trim();
    if let Some(v) = t.strip_suffix("mm") {
        return v
            .trim()
            .parse::<f64>()
            .ok()
            .map(|x| (x * 1_000_000.0).round() as i64);
    }
    if let Some(v) = t.strip_suffix("um") {
        return v
            .trim()
            .parse::<f64>()
            .ok()
            .map(|x| (x * 1_000.0).round() as i64);
    }
    if let Some(v) = t.strip_suffix("mil") {
        return v
            .trim()
            .parse::<f64>()
            .ok()
            .map(|x| (x * 25_400.0).round() as i64);
    }
    t.parse::<f64>()
        .ok()
        .map(|x| (x * 1_000_000.0).round() as i64)
}

fn extract_min_nm(constraint: &[Sexpr]) -> Option<i64> {
    for item in constraint.iter().skip(2) {
        if let Some(lst) = item.as_list() {
            if lst.first().and_then(|s| s.as_atom()) == Some("min") {
                if let Some(tok) = lst.get(1).and_then(|s| s.as_atom()) {
                    return parse_length_nm(tok);
                }
            }
        }
    }
    None
}

fn extract_same_ref(cond: &str) -> Option<String> {
    // Matches simple `A.Reference == 'U3' && B.Reference == 'U3'`
    let mut refs = Vec::new();
    let mut rest = cond;
    while let Some(idx) = rest.find("Reference") {
        let after = &rest[idx + "Reference".len()..];
        let after = after.trim_start();
        if let Some(after) = after.strip_prefix("==") {
            let after = after.trim_start();
            if let Some(quoted) = after.strip_prefix('\'') {
                if let Some(end) = quoted.find('\'') {
                    refs.push(quoted[..end].to_string());
                }
            }
        }
        rest = &rest[idx + "Reference".len()..];
    }
    if refs.len() == 2 && refs[0] == refs[1] {
        Some(refs[0].clone())
    } else {
        None
    }
}

/// Parses KiCad `.kicad_dru` custom design rules into typed overrides.
pub fn parse_dru(input: &str) -> Result<DruRules, DruError> {
    let nodes = parse_sexpr_list(input)?;
    let mut rules = DruRules::default();

    for node in &nodes {
        let Some(lst) = node.as_list() else { continue };
        if lst.first().and_then(|s| s.as_atom()) != Some("rule") {
            continue;
        }
        rules.raw_rule_count += 1;
        let rule_name = lst
            .get(1)
            .and_then(|s| s.as_atom())
            .unwrap_or("")
            .to_string();
        let layer_scope = node
            .child("layer")
            .and_then(|c| c.get(1))
            .and_then(|s| s.as_atom())
            .unwrap_or("");
        let cond = node
            .child("condition")
            .and_then(|c| c.get(1))
            .and_then(|s| s.as_atom())
            .unwrap_or("");

        for constraint in node.children("constraint") {
            let ctype = constraint.get(1).and_then(|s| s.as_atom()).unwrap_or("");
            let Some(min_nm) = extract_min_nm(constraint) else {
                continue;
            };
            match ctype {
                "hole_clearance" => {
                    if layer_scope == "inner" || cond.contains("Through-hole") || cond.is_empty() {
                        rules.inner_pth_hole_clearance_nm = Some(
                            rules
                                .inner_pth_hole_clearance_nm
                                .map_or(min_nm, |v| v.max(min_nm)),
                        );
                    }
                }
                "annular_width" => {
                    rules.min_annular_width_nm =
                        Some(rules.min_annular_width_nm.map_or(min_nm, |v| v.max(min_nm)));
                }
                "clearance" => {
                    if cond.is_empty() {
                        rules.global_min_clearance_nm = Some(
                            rules
                                .global_min_clearance_nm
                                .map_or(min_nm, |v| v.max(min_nm)),
                        );
                    } else if let Some(ref_name) = extract_same_ref(cond) {
                        rules.pad_pair_overrides.push(PadPairClearanceOverride {
                            rule_name: rule_name.clone(),
                            reference: ref_name,
                            min_clearance_nm: min_nm,
                        });
                    }
                }
                _ => {}
            }
        }
    }

    Ok(rules)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_crabby_dru_rules() {
        let dru = r#"
(version 1)
(rule "U3 LGA pad pairs"
    (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.Reference == 'U3' && B.Reference == 'U3'")
    (constraint clearance (min 0.15mm)))
(rule "JLCPCB plated component hole ring"
    (condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'")
    (constraint annular_width (min 0.20mm)))
(rule "JLCPCB inner PTH drill to unrelated copper"
    (layer inner)
    (condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'")
    (constraint hole_clearance (min 0.30mm)))
"#;
        let parsed = parse_dru(dru).unwrap();
        assert_eq!(parsed.raw_rule_count, 3);
        assert_eq!(parsed.inner_pth_hole_clearance_nm, Some(300_000));
        assert_eq!(parsed.min_annular_width_nm, Some(200_000));
        assert_eq!(parsed.pad_pair_overrides.len(), 1);
        assert_eq!(parsed.pad_pair_overrides[0].reference, "U3");
        assert_eq!(parsed.pad_pair_overrides[0].min_clearance_nm, 150_000);
    }
}
