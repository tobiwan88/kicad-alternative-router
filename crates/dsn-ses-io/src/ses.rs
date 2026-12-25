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
    dsn: &DsnDesign,
    design_name: &str,
    via_defs: &[SesViaDef],
    routes: &[SesNetRoute],
) -> String {
    // Match Freerouting/KiCad SES convention: `(resolution um 10)` => 100 nm per integer unit.
    let (res_unit, res_mult, nm_per_unit) = ("um".to_string(), 10i64, 100.0f64);
    let mut out = String::with_capacity(routes.len() * 256 + 1024);

    out.push_str(&format!("(session {}\n", quote_atom(design_name)));
    out.push_str(&format!("  (base_design {})\n", quote_atom(design_name)));
    out.push_str("  (placement\n");
    out.push_str(&format!("    (resolution {res_unit} {res_mult})\n"));

    // Group placements by component image name
    let mut by_comp: Vec<(&str, Vec<_>)> = Vec::new();
    for pl in &dsn.placements {
        if let Some(entry) = by_comp
            .iter_mut()
            .find(|(k, _)| *k == pl.component.as_str())
        {
            entry.1.push(pl);
        } else {
            by_comp.push((pl.component.as_str(), vec![pl]));
        }
    }
    for (comp, places) in by_comp {
        out.push_str(&format!("    (component {}\n", quote_atom(comp)));
        for pl in places {
            let side = if pl.front { "front" } else { "back" };
            let px = nm_to_dsn_x(pl.x_nm, nm_per_unit);
            let py = nm_to_dsn_y(pl.y_nm, nm_per_unit);
            out.push_str(&format!(
                "      (place {} {} {} {} {})\n",
                quote_atom(&pl.reference),
                px,
                py,
                side,
                format_deg(pl.rotation_deg)
            ));
        }
        out.push_str("    )\n");
    }
    out.push_str("  )\n");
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

fn format_deg(deg: f64) -> String {
    let r = deg.round();
    if (deg - r).abs() < 1e-4 {
        format!("{}", r as i64)
    } else {
        format!("{deg:.4}")
    }
}
