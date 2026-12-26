use crate::dru::{parse_length_nm, DruRules};
use crate::dru_expr::{eval_dru_expr, parse_dru_expr, DruExpr};
use crate::sexpr::Sexpr;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DruSkewRule {
    pub name: String,
    pub cond: DruExpr,
    pub max_ps: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DruPairGapRule {
    pub name: String,
    pub cond: DruExpr,
    pub layer: String,
    pub min_nm: Option<i64>,
    pub opt_nm: Option<i64>,
    pub max_nm: Option<i64>,
}

fn param_atom(constraint: &[Sexpr], key: &str) -> Option<String> {
    for item in constraint.iter().skip(2) {
        let Some(lst) = item.as_list() else { continue };
        if lst.first().and_then(|s| s.as_atom()) == Some(key) {
            return lst.get(1).and_then(|s| s.as_atom()).map(str::to_string);
        }
    }
    None
}

fn param_nm(constraint: &[Sexpr], key: &str) -> Option<i64> {
    param_atom(constraint, key).and_then(|t| parse_length_nm(&t))
}

fn parse_ps(token: &str) -> Option<f64> {
    let t = token.trim();
    let v = if let Some(v) = t.strip_suffix("ps") {
        v.trim().parse::<f64>().ok()?
    } else if let Some(v) = t.strip_suffix("ns") {
        v.trim().parse::<f64>().ok()? * 1000.0
    } else {
        t.parse::<f64>().ok()?
    };
    if !v.is_finite() || v < 0.0 {
        None
    } else {
        Some(v)
    }
}

fn parse_cond(rules: &mut DruRules, rule_name: &str, kind: &str, cond: &str) -> Option<DruExpr> {
    if cond.trim().is_empty() {
        rules.hs_warnings.push(format!(
            "{rule_name}: {kind} constraint with empty condition skipped (never widened)"
        ));
        return None;
    }
    match parse_dru_expr(cond) {
        Ok(e) => Some(e),
        Err(err) => {
            rules.hs_warnings.push(format!(
                "{rule_name}: unsupported {kind} condition '{cond}': {err}; rule skipped"
            ));
            None
        }
    }
}

pub fn parse_hs_constraint(
    rules: &mut DruRules,
    rule_name: &str,
    layer_scope: &str,
    cond: &str,
    constraint: &[Sexpr],
) {
    let ctype = constraint.get(1).and_then(|s| s.as_atom()).unwrap_or("");
    match ctype {
        "skew" => {
            let Some(max_ps) = param_atom(constraint, "max").and_then(|t| parse_ps(&t)) else {
                rules.hs_warnings.push(format!(
                    "{rule_name}: skew constraint without parseable (max Xps); skipped"
                ));
                return;
            };
            if let Some(expr) = parse_cond(rules, rule_name, "skew", cond) {
                rules.skew_rules.push(DruSkewRule {
                    name: rule_name.to_string(),
                    cond: expr,
                    max_ps,
                });
            }
        }
        "diff_pair_gap" => {
            if let Some(expr) = parse_cond(rules, rule_name, "diff_pair_gap", cond) {
                rules.pair_gap_rules.push(DruPairGapRule {
                    name: rule_name.to_string(),
                    cond: expr,
                    layer: layer_scope.to_string(),
                    min_nm: param_nm(constraint, "min"),
                    opt_nm: param_nm(constraint, "opt"),
                    max_nm: param_nm(constraint, "max"),
                });
            }
        }
        _ => {}
    }
}

pub fn cond_matches(cond: &DruExpr, net_name: &str, net_class: &str) -> bool {
    eval_dru_expr(cond, net_name, net_class)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dru::parse_dru;

    const FIXTURE: &str = r#"
(version 1)
(rule "DDR3_DIFF_SKEW_CLK" (condition "A.NetName == '/DRAM/SCK*'") (constraint skew (max 1.5ps)))
(rule "DDR3_DIFF_SKEW_DQS0" (condition "A.NetName == '/DRAM/SDQS0*'") (constraint skew (max 1.5ps)))
(rule "DDR3_DIFF_SKEW_DQS1" (condition "A.NetName == '/DRAM/SDQS1*'") (constraint skew (max 1.5ps)))
(rule "DDR3_BYTE_LB_LANE_SKEW" (condition "(A.hasNetclass('DDR3_DATA_LB') && A.NetName != '/DRAM/SDQM0') || A.NetName == '/DRAM/SDQS1*' || A.NetName == '/DRAM/SDQM1'") (constraint skew (max 12ps)))
(rule "DDR3_BYTE_HB_LANE_SKEW" (condition "(A.hasNetclass('DDR3_DATA_HB') && A.NetName != '/DRAM/SDQM1') || A.NetName == '/DRAM/SDQS0*' || A.NetName == '/DRAM/SDQM0'") (constraint skew (max 12ps)))
(rule "DDR3_ADDR_CMD_CTRL_SKEW" (condition "A.hasNetclass('DDR3_ADDR') || A.NetName == '/DRAM/SCK*' || A.NetName == '/DRAM/SBA*' || A.NetName == '/DRAM/SRAS' || A.NetName == '/DRAM/SCAS' || A.NetName == '/DRAM/SWE' || A.NetName == '/DRAM/SCS*' || A.NetName == '/DRAM/SCKE*' || A.NetName == '/DRAM/SODT*'") (constraint skew (max 35ps)))
(rule "eMMC_Skew_Tolerance" (condition "A.hasNetclass('EMMC') && A.NetName != '/IO1/EMMC_RSTN' && A.NetName != '/IO1/EMMC_CLK'") (constraint skew (max 50ps)))
(rule "DIFF_100_OHM_OUTER" (layer outer) (condition "A.hasNetclass('DDR3_DIFF') || A.NetName == '/IO2/CK*' || A.NetName == '/IO2/D0*' || A.NetName == '/IO2/D1*' || A.NetName == '/IO2/D2*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.2032mm) (max 0.8500mm)))
(rule "DIFF_100_OHM_IN2" (layer "In2.Cu") (condition "A.hasNetclass('DDR3_DIFF') || A.NetName == '/IO2/CK*' || A.NetName == '/IO2/D0*' || A.NetName == '/IO2/D1*' || A.NetName == '/IO2/D2*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.3500mm) (max 0.8500mm)))
(rule "DIFF_100_OHM_IN5" (layer "In5.Cu") (condition "A.hasNetclass('DDR3_DIFF') || A.NetName == '/IO2/CK*' || A.NetName == '/IO2/D0*' || A.NetName == '/IO2/D1*' || A.NetName == '/IO2/D2*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.3500mm) (max 0.8500mm)))
(rule "USB_90_OHM_DIFF_OUTER" (layer outer) (condition "A.hasNetclass('USB')") (constraint diff_pair_gap (min 0.0900mm) (opt 0.2032mm) (max 0.8500mm)))
(rule "USB_90_OHM_DIFF_IN2" (layer "In2.Cu") (condition "A.hasNetclass('USB')") (constraint diff_pair_gap (min 0.0900mm) (opt 0.2032mm) (max 0.8500mm)))
(rule "USB_90_OHM_DIFF_IN5" (layer "In5.Cu") (condition "A.hasNetclass('USB')") (constraint diff_pair_gap (min 0.0900mm) (opt 0.2032mm) (max 0.8500mm)))
"#;

    #[test]
    fn t30_h616_skew_and_gap_forms_parse() {
        let p = parse_dru(FIXTURE).unwrap();
        assert_eq!(p.skew_rules.len(), 7, "{:?}", p.hs_warnings);
        assert_eq!(p.pair_gap_rules.len(), 6, "{:?}", p.hs_warnings);
        assert!(p.hs_warnings.is_empty());
        assert_eq!(p.skew_rules[0].max_ps, 1.5);
        assert_eq!(p.skew_rules[3].max_ps, 12.0);
        assert_eq!(p.skew_rules[6].max_ps, 50.0);
        let lb = &p.skew_rules[3];
        assert!(cond_matches(&lb.cond, "/DRAM/DQ0", "DDR3_DATA_LB"));
        assert!(!cond_matches(&lb.cond, "/DRAM/SDQM0", "DDR3_DATA_LB"));
        let g = &p.pair_gap_rules[0];
        assert_eq!(g.layer, "outer");
        assert_eq!(g.opt_nm, Some(203_200));
        assert_eq!(g.min_nm, Some(90_000));
        assert_eq!(g.max_nm, Some(850_000));
        assert_eq!(p.pair_gap_rules[1].layer, "In2.Cu");
        assert_eq!(p.pair_gap_rules[1].opt_nm, Some(350_000));
    }

    #[test]
    fn t30_nonfinite_or_negative_ps_rejected() {
        for tok in ["-5ps", "NaNps", "infps", "-1ns", "NaNns"] {
            let dr = format!(
                "(version 1) (rule \"bad\" (condition \"A.NetName == '/X'\") (constraint skew (max {tok})))"
            );
            let p = parse_dru(&dr).unwrap();
            assert!(p.skew_rules.is_empty(), "{tok}: {:?}", p.skew_rules);
            assert!(!p.hs_warnings.is_empty(), "{tok}");
        }
        assert_eq!(parse_ps("0ps"), Some(0.0));
        assert_eq!(parse_ps("1.5ps"), Some(1.5));
    }

    #[test]
    fn t30_unknown_function_warned_and_not_widened() {
        let p = parse_dru(
            "(version 1) (rule \"bad\" (condition \"A.insideArea('X')\") (constraint skew (max 5ps))) (rule \"badgap\" (condition \"B.NetName == 'X'\") (constraint diff_pair_gap (opt 0.2mm)))",
        )
        .unwrap();
        assert!(p.skew_rules.is_empty());
        assert!(p.pair_gap_rules.is_empty());
        assert_eq!(p.hs_warnings.len(), 2);
        assert!(
            p.hs_warnings[0].contains("insideArea"),
            "{:?}",
            p.hs_warnings
        );
        assert!(
            p.hs_warnings[1].contains("B.NetName"),
            "{:?}",
            p.hs_warnings
        );
    }
}
