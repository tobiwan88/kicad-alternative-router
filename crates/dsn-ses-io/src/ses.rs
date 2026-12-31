use crate::dsn::DsnDesign;
use crate::sexpr::quote_atom;

#[derive(Debug, Clone)]
pub struct SesWire {
    pub layer: String,
    pub width_nm: i64,
    /// Path points in KiCad nanometer coordinates (y-down).
    pub points_nm: Vec<(i64, i64)>,
}

#[derive(Debug, Clone)]
pub struct SesVia {
    pub padstack: String,
    /// Position in KiCad nanometer coordinates (y-down).
    pub x_nm: i64,
    pub y_nm: i64,
}

#[derive(Debug, Clone)]
pub struct SesNetRoute {
    pub net_name: String,
    pub wires: Vec<SesWire>,
    pub vias: Vec<SesVia>,
}

#[derive(Debug, Clone)]
pub struct SesViaDef {
    pub name: String,
    pub diameter_nm: i64,
    pub layers: Vec<String>,
}

/// Converts KiCad nm coordinate (y-down) to DSN/SES integer units (y-up).
#[inline]
fn nm_to_dsn_x(x_nm: i64, nm_per_unit: f64) -> i64 {
    (x_nm as f64 / nm_per_unit).round() as i64
}

#[inline]
fn nm_to_dsn_y(y_nm: i64, nm_per_unit: f64) -> i64 {
    (-y_nm as f64 / nm_per_unit).round() as i64
}

/// Writes a Specctra `.ses` session file compatible with KiCad 10's `ImportSpecctraSES`.
pub fn write_ses(
    _dsn: &DsnDesign,
    design_name: &str,
    via_defs: &[SesViaDef],
    routes: &[SesNetRoute],
) -> String {
    // Match Freerouting/KiCad SES convention: `(resolution um 10)` => 100 nm per integer unit.
    let (res_unit, res_mult, nm_per_unit) = ("um".to_string(), 10i64, 100.0f64);
    let mut out = String::with_capacity(routes.len() * 256 + 1024);

    out.push_str(&format!("(session {}\n", quote_atom(design_name)));
    out.push_str(&format!("  (base_design {})\n", quote_atom(design_name)));
    // Routing never moves footprints. KiCad's DSN aliases for duplicate references
    // (e.g. REF**_1) cannot be resolved on the original PCB.
    out.push_str(&format!(
        "  (placement (resolution {res_unit} {res_mult}))\n"
    ));
    out.push_str("  (was_is\n  )\n");
    out.push_str("  (routes\n");
    out.push_str(&format!("    (resolution {res_unit} {res_mult})\n"));
    out.push_str("    (parser\n");
    out.push_str("      (string_quote \")\n");
    out.push_str("      (space_in_quoted_tokens on)\n");
    out.push_str("      (host_cad \"kicad-alternative-router\")\n");
    out.push_str("      (host_version \"0.1.0\")\n");
    out.push_str("    )\n");

    // Library out: emit padstack definitions for every via used.
    out.push_str("    (library_out\n");
    for vd in via_defs {
        let dia_u = (vd.diameter_nm as f64 / nm_per_unit).round() as i64;
        out.push_str(&format!("      (padstack {}\n", quote_atom(&vd.name)));
        for l in &vd.layers {
            out.push_str(&format!(
                "        (shape (circle {} {dia_u} 0 0))\n",
                quote_atom(l)
            ));
        }
        out.push_str("        (attach off)\n");
        out.push_str("      )\n");
    }
    out.push_str("    )\n");

    out.push_str("    (network_out\n");
    for net in routes {
        if net.wires.is_empty() && net.vias.is_empty() {
            continue;
        }
        out.push_str(&format!("      (net {}\n", quote_atom(&net.net_name)));
        for w in &net.wires {
            if w.points_nm.len() < 2 {
                continue;
            }
            let width_u = (w.width_nm as f64 / nm_per_unit).round().max(1.0) as i64;
            out.push_str("        (wire\n");
            out.push_str(&format!(
                "          (path {} {width_u}",
                quote_atom(&w.layer)
            ));
            for &(x, y) in &w.points_nm {
                out.push_str(&format!(
                    " {} {}",
                    nm_to_dsn_x(x, nm_per_unit),
                    nm_to_dsn_y(y, nm_per_unit)
                ));
            }
            out.push_str(")\n");
            out.push_str("        )\n");
        }
        for v in &net.vias {
            out.push_str(&format!(
                "        (via {} {} {})\n",
                quote_atom(&v.padstack),
                nm_to_dsn_x(v.x_nm, nm_per_unit),
                nm_to_dsn_y(v.y_nm, nm_per_unit)
            ));
        }
        out.push_str("      )\n");
    }
    out.push_str("    )\n");
    out.push_str("  )\n");
    out.push_str(")\n");
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parse_dsn;

    #[test]
    fn routing_session_leaves_original_placements_untouched() {
        let dsn = parse_dsn(
            "(pcb board (placement
                (component Logo (place REF** 100 -200 front 0) (place REF**_1 110 -220 back 90))
                (component Chip (place U1 150 -300 front 45))))",
        )
        .unwrap();
        assert_eq!(dsn.placements.len(), 3);
        let route = SesNetRoute {
            net_name: "SIG".into(),
            wires: vec![SesWire {
                layer: "F.Cu".into(),
                width_nm: 150_000,
                points_nm: vec![(100_000, 200_000), (150_000, 300_000)],
            }],
            vias: vec![],
        };
        let ses = write_ses(&dsn, "board", &[], &[route]);
        assert!(ses.contains("(placement (resolution um 10))"));
        assert!(!ses.contains("(place "));
        assert!(ses.contains("(net SIG"));
        assert!(ses.contains("(path F.Cu 1500 1000 -2000 1500 -3000)"));
    }
}
