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
    #[serde(default)]
    pub disallowed_layer_rules: Vec<DisallowedLayerRule>,
    #[serde(default)]
    pub class_pair_clearances: Vec<ClassPairClearance>,
    #[serde(default)]
    pub net_hole_clearances: Vec<NetHoleClearance>,
    #[serde(default)]
    pub skew_rules: Vec<crate::dru_hs::DruSkewRule>,
    #[serde(default)]
    pub pair_gap_rules: Vec<crate::dru_hs::DruPairGapRule>,
    #[serde(default)]
    pub hs_warnings: Vec<String>,
    #[serde(default)]
    pub type_rules: crate::dru_types::DruTypeRules,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PadPairClearanceOverride {
    pub rule_name: String,
    pub reference: String,
    pub min_clearance_nm: i64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DisallowedLayerRule {
    pub rule_name: String,
    pub layer_scope: String,
    pub disallow_tracks: bool,
    pub disallow_vias: bool,
    pub net_name_globs: Vec<String>,
    pub net_classes: Vec<String>,
    /// True only for an empty condition (applies to every net).
    #[serde(default)]
    pub unconditional: bool,
    #[serde(default)]
    pub cond_expr: Option<crate::dru_expr::DruExpr>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClassPairClearance {
    pub rule_name: String,
    pub class_a: String,
    pub class_b: String,
    pub min_clearance_nm: i64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetHoleClearance {
    pub rule_name: String,
    pub net_name_glob: String,
    pub min_hole_clearance_nm: i64,
}

const MAX_LEN_NM: f64 = 1e15;

pub(crate) fn parse_length_nm(token: &str) -> Option<i64> {
    let t = token.trim();
    let (num, scale) = if let Some(v) = t.strip_suffix("mm") {
        (v.trim(), 1_000_000.0)
    } else if let Some(v) = t.strip_suffix("um") {
        (v.trim(), 1_000.0)
    } else if let Some(v) = t.strip_suffix("mil") {
        (v.trim(), 25_400.0)
    } else {
        (t, 1_000_000.0)
    };
    let x = num.parse::<f64>().ok()?;
    let nm = (x * scale).round();
    if !nm.is_finite() || nm.abs() > MAX_LEN_NM {
        return None;
    }
    Some(nm as i64)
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

fn parse_quoted(s: &str) -> Option<String> {
    let s = s.trim_start();
    let q = s.chars().next()?;
    if q != '\'' && q != '"' {
        return None;
    }
    let mut out = String::new();
    let mut chars = s[1..].chars();
    while let Some(c) = chars.next() {
        if c == '\\' {
            if let Some(n) = chars.next() {
                out.push(n);
            }
        } else if c == q {
            return Some(out);
        } else {
            out.push(c);
        }
    }
    None
}

fn extract_eq_values(cond: &str, field: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = cond;
    while let Some(idx) = rest.find(field) {
        let after = rest[idx + field.len()..].trim_start();
        if let Some(stripped) = after.strip_prefix("==") {
            if let Some(v) = parse_quoted(stripped) {
                out.push(v);
            }
        }
        rest = &rest[idx + field.len()..];
    }
    out
}

fn extract_class_values(cond: &str, side: &str) -> Vec<String> {
    let mut out = extract_eq_values(cond, &format!("{side}.NetClass"));
    let needle = format!("{side}.hasNetclass(");
    let mut rest = cond;
    while let Some(idx) = rest.find(&needle) {
        let after = &rest[idx + needle.len()..];
        if let Some(v) = parse_quoted(after) {
            out.push(v);
        }
        rest = &rest[idx + needle.len()..];
    }
    out
}

/// Unsafe pair/hole conditions; `!(A.Type == 'Zone' && B.Type == 'Zone')` stays allowed.
fn pair_condition_unsupported(cond: &str) -> bool {
    cond.contains("!=") || cond.contains("||") || cond.contains("B.NetName")
}

fn legacy_has_extra_restriction(cond: &str, allow_zone_exclusion: bool) -> bool {
    let cleaned = if allow_zone_exclusion {
        cond.replace("!(A.Type == 'Zone' && B.Type == 'Zone')", "")
            .replace("!(A.Type == \"Zone\" && B.Type == \"Zone\")", "")
    } else {
        cond.to_string()
    };
    [
        "Type",
        "Pad_Type",
        "inside",
        "intersects",
        "Footprint",
        "Reference",
    ]
    .iter()
    .any(|tok| cleaned.contains(tok))
}

/// Parses KiCad `.kicad_dru` custom design rules into typed overrides.
pub fn parse_dru(input: &str) -> Result<DruRules, DruError> {
    let nodes = parse_sexpr_list(input)?;
    let mut rules = DruRules::default();
    let mut prios = crate::dru_types::TypeRulePriorities::default();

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
        let prio = node
            .child("priority")
            .and_then(|c| c.get(1))
            .and_then(|s| s.as_atom())
            .and_then(|s| s.parse::<i32>().ok())
            .unwrap_or(0);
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
            if ctype == "disallow" {
                let toks: Vec<&str> = constraint
                    .iter()
                    .skip(2)
                    .filter_map(|s| s.as_atom())
                    .collect();
                let disallow_tracks = toks.contains(&"track");
                let disallow_vias = toks.contains(&"via");
                if disallow_tracks || disallow_vias {
                    if cond.trim().is_empty() {
                        rules.disallowed_layer_rules.push(DisallowedLayerRule {
                            rule_name: rule_name.clone(),
                            layer_scope: layer_scope.to_string(),
                            disallow_tracks,
                            disallow_vias,
                            net_name_globs: Vec::new(),
                            net_classes: Vec::new(),
                            unconditional: true,
                            cond_expr: None,
                        });
                    } else if let Ok(expr) = crate::dru_expr::parse_dru_expr(cond) {
                        rules.disallowed_layer_rules.push(DisallowedLayerRule {
                            rule_name: rule_name.clone(),
                            layer_scope: layer_scope.to_string(),
                            disallow_tracks,
                            disallow_vias,
                            net_name_globs: extract_eq_values(cond, "A.NetName"),
                            net_classes: [
                                extract_class_values(cond, "A"),
                                extract_class_values(cond, "B"),
                            ]
                            .concat(),
                            unconditional: false,
                            cond_expr: Some(expr),
                        });
                    }
                }
                continue;
            }
            if ctype == "skew" || ctype == "diff_pair_gap" {
                crate::dru_hs::parse_hs_constraint(
                    &mut rules,
                    &rule_name,
                    layer_scope,
                    cond,
                    constraint,
                );
                continue;
            }
            let Some(min_nm) = extract_min_nm(constraint) else {
                continue;
            };
            match ctype {
                "hole_clearance" => {
                    if !pair_condition_unsupported(cond)
                        && !legacy_has_extra_restriction(cond, true)
                    {
                        let net_globs = extract_eq_values(cond, "A.NetName");
                        for glob in &net_globs {
                            rules.net_hole_clearances.push(NetHoleClearance {
                                rule_name: rule_name.clone(),
                                net_name_glob: glob.clone(),
                                min_hole_clearance_nm: min_nm,
                            });
                        }
                    }
                    crate::dru_types::apply_type_constraint(
                        &mut rules,
                        &mut prios,
                        prio,
                        ctype,
                        layer_scope,
                        cond,
                        min_nm,
                    );
                }
                "annular_width" => {
                    rules.min_annular_width_nm =
                        Some(rules.min_annular_width_nm.map_or(min_nm, |v| v.max(min_nm)));
                }
                "clearance" => {
                    let scope = layer_scope.trim();
                    if cond.trim().is_empty() {
                        if scope.is_empty() {
                            crate::dru_types::apply_global_clearance(
                                &mut rules, &mut prios, prio, min_nm,
                            );
                        }
                    } else if let Some(ref_name) = scope
                        .is_empty()
                        .then(|| crate::dru_types::parse_same_ref_cond(cond))
                        .flatten()
                    {
                        rules.pad_pair_overrides.push(PadPairClearanceOverride {
                            rule_name: rule_name.clone(),
                            reference: ref_name,
                            min_clearance_nm: min_nm,
                        });
                    } else if !crate::dru_types::apply_type_constraint(
                        &mut rules,
                        &mut prios,
                        prio,
                        ctype,
                        layer_scope,
                        cond,
                        min_nm,
                    ) && scope.is_empty()
                        && !pair_condition_unsupported(cond)
                        && !cond.contains("isCoupledDiffPair")
                        && !legacy_has_extra_restriction(cond, false)
                    {
                        let a_vals = extract_class_values(cond, "A");
                        let b_vals = extract_class_values(cond, "B");
                        if let (Some(ca), Some(cb)) = (a_vals.first(), b_vals.first()) {
                            rules.class_pair_clearances.push(ClassPairClearance {
                                rule_name: rule_name.clone(),
                                class_a: ca.clone(),
                                class_b: cb.clone(),
                                min_clearance_nm: min_nm,
                            });
                        }
                    }
                }
                "edge_clearance" | "hole_to_hole" | "track_width" | "via_diameter"
                | "hole_size" => {
                    crate::dru_types::apply_type_constraint(
                        &mut rules,
                        &mut prios,
                        prio,
                        ctype,
                        layer_scope,
                        cond,
                        min_nm,
                    );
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
        let dru = r#"(version 1) (rule "U3 LGA pad pairs" (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.Reference == 'U3' && B.Reference == 'U3'") (constraint clearance (min 0.15mm))) (rule "ring" (condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'") (constraint annular_width (min 0.20mm))) (rule "inner" (layer inner) (condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'") (constraint hole_clearance (min 0.30mm)))"#;
        let parsed = parse_dru(dru).unwrap();
        assert_eq!(parsed.raw_rule_count, 3);
        assert_eq!(parsed.inner_pth_hole_clearance_nm, Some(300_000));
        assert_eq!(parsed.min_annular_width_nm, Some(200_000));
        assert_eq!(parsed.pad_pair_overrides.len(), 1);
        assert_eq!(parsed.pad_pair_overrides[0].reference, "U3");
        assert_eq!(parsed.pad_pair_overrides[0].min_clearance_nm, 150_000);
    }

    #[test]
    fn parses_h616_disallow_and_orin_class_and_hole_rules() {
        let dru = r#"(version 1) (rule "DDR3_DISALLOW_IN6_REF" (layer "In6.Cu") (condition "A.NetName == '/DRAM/*'") (constraint disallow track)) (rule "clearance_PoE" (condition "A.NetClass == 'Default' && B.NetClass == 'PoE'") (constraint clearance (min 0.5mm))) (rule "clearance3" (condition "A.NetName == 'GND' && !(A.Type == 'Zone' && B.Type == 'Zone')") (constraint hole_clearance (min 0.25mm)))"#;
        let p = parse_dru(dru).unwrap();
        assert_eq!(p.raw_rule_count, 3);
        assert_eq!(p.disallowed_layer_rules.len(), 1);
        let d = &p.disallowed_layer_rules[0];
        assert_eq!(d.rule_name, "DDR3_DISALLOW_IN6_REF");
        assert_eq!(d.layer_scope, "In6.Cu");
        assert!(d.disallow_tracks && !d.disallow_vias);
        assert_eq!(d.net_name_globs, vec!["/DRAM/*".to_string()]);
        assert_eq!(p.class_pair_clearances.len(), 1);
        assert_eq!(p.class_pair_clearances[0].rule_name, "clearance_PoE");
        assert_eq!(p.class_pair_clearances[0].class_a, "Default");
        assert_eq!(p.class_pair_clearances[0].class_b, "PoE");
        assert_eq!(p.class_pair_clearances[0].min_clearance_nm, 500_000);
        assert_eq!(p.net_hole_clearances.len(), 1);
        assert_eq!(p.net_hole_clearances[0].rule_name, "clearance3");
        assert_eq!(p.net_hole_clearances[0].net_name_glob, "GND");
        assert_eq!(p.net_hole_clearances[0].min_hole_clearance_nm, 250_000);
        assert_eq!(p.inner_pth_hole_clearance_nm, None);
    }

    #[test]
    fn parses_double_quoted_hasnetclass_and_multi_disallow() {
        let dru = r#"
(version 1)
(rule "x"
    (layer "In1.Cu")
    (condition "A.hasNetclass(\"PoE\")")
    (constraint disallow track via))
"#;
        let p = parse_dru(dru).unwrap();
        assert_eq!(p.disallowed_layer_rules.len(), 1);
        assert!(p.disallowed_layer_rules[0].disallow_tracks);
        assert!(p.disallowed_layer_rules[0].disallow_vias);
        assert_eq!(
            p.disallowed_layer_rules[0].net_classes,
            vec!["PoE".to_string()]
        );
        assert!(!p.disallowed_layer_rules[0].unconditional);
    }

    #[test]
    fn unsupported_and_ne_conditions_skipped_empty_is_unconditional() {
        let p = parse_dru("(version 1) (rule \"a\" (layer \"In6.Cu\") (condition \"A.insideArea('X')\") (constraint disallow track)) (rule \"b\" (layer \"In6.Cu\") (condition \"A.NetName != 'GND'\") (constraint disallow track)) (rule \"c\" (condition \"A.Footprint == 'U1'\") (constraint disallow track via))").unwrap();
        assert_eq!(p.disallowed_layer_rules.len(), 1);
        let d = &p.disallowed_layer_rules[0];
        assert_eq!(d.rule_name, "b");
        assert!(d.cond_expr.is_some() && !d.unconditional);
        assert!(crate::dru_expr::eval_dru_expr(
            d.cond_expr.as_ref().unwrap(),
            "/CLK",
            "Default"
        ));
        assert!(!crate::dru_expr::eval_dru_expr(
            d.cond_expr.as_ref().unwrap(),
            "GND",
            "Default"
        ));
        let p = parse_dru("(version 1) (rule \"h\" (condition \"A.NetName != 'GND'\") (constraint hole_clearance (min 0.25mm))) (rule \"d\" (layer \"In1.Cu\") (condition \"A.NetName != 'GND'\") (constraint disallow track)) (rule \"e\" (condition \"A.NetName != 'GND' && A.NetClass == 'Default' && B.NetClass == 'PoE'\") (constraint clearance (min 0.5mm)))").unwrap();
        assert!(p.net_hole_clearances.is_empty());
        assert_eq!(p.disallowed_layer_rules.len(), 1);
        assert!(p.class_pair_clearances.is_empty());
        let p = parse_dru("(version 1) (rule \"all\" (layer \"inner\") (condition \"\") (constraint disallow track))").unwrap();
        assert_eq!(p.disallowed_layer_rules.len(), 1);
        let d = &p.disallowed_layer_rules[0];
        assert!(d.unconditional && d.net_name_globs.is_empty() && d.net_classes.is_empty());
    }
}
