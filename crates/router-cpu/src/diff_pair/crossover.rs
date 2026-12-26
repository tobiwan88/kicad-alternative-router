use super::*;
type Point = (i64, i64);

// Fan the two through vias away from the straight leg before swapping sides.
pub(super) fn bridge(
    board: &BoardIR,
    dp: &CompiledDiffPair,
    c: &CompiledConstraints,
    layer: usize,
    p: &mut Vec<Point>,
    n: &mut Vec<Point>,
    vias: &mut Vec<ViaIR>,
) -> Option<(usize, usize)> {
    if !c.is_via_allowed(dp.pos_net) || p.len() != n.len() {
        return None;
    }
    let other = (0..board.num_layers()).find(|&l| {
        l != layer
            && !board.layers[l].is_power_plane
            && (dp.allowed_layer_mask == 0 || dp.allowed_layer_mask & (1 << l) != 0)
            && c.is_layer_allowed(dp.pos_net, l)
    })?;
    let via_def_idx = board.net(dp.pos_net).via_def_idx;
    let vd = board.via_defs.get(via_def_idx)?;
    let span =
        (vd.diameter_nm + board.pair_clearance_nm(dp.pos_net, dp.neg_net) + dp.width_nm) as f64;
    let length = |w: &[Point]| ((w[1].0 - w[0].0) as f64).hypot((w[1].1 - w[0].1) as f64);
    let (i, w) = p
        .windows(2)
        .enumerate()
        .max_by(|a, b| length(a.1).total_cmp(&length(b.1)))?;
    let len = length(w);
    if len < 4. * span {
        return None;
    }
    let dx = (w[1].0 - w[0].0) as f64 / len;
    let dy = (w[1].1 - w[0].1) as f64 / len;
    let sign = ((w[0].1 - n[i].1) as f64 * dx - (w[0].0 - n[i].0) as f64 * dy).signum();
    let (x, y) = ((w[0].0 + w[1].0) as f64 / 2., (w[0].1 + w[1].1) as f64 / 2.);
    let point = |along: f64, across: f64| {
        (
            (x + along * dx - across * dy * sign).round() as i64,
            (y + along * dy + across * dx * sign).round() as i64,
        )
    };
    let gap = (dp.width_nm + dp.gap_for_layer(layer)) as f64;
    let a = point(-span, span);
    let b = point(span, -span - gap);
    for (x_nm, y_nm) in [a, b] {
        vias.push(ViaIR {
            net_id: dp.pos_net,
            x_nm,
            y_nm,
            via_def_idx,
            diameter_nm: vd.diameter_nm,
            drill_nm: vd.drill_nm,
            top_layer: 0,
            bottom_layer: board.num_layers() - 1,
        });
    }
    p[i + 1..].swap_with_slice(&mut n[i + 1..]);
    p.splice(
        i + 1..i + 1,
        [point(-2. * span, 0.), a, b, point(2. * span, -gap)],
    );
    n.splice(i + 1..i + 1, [point(-span, -gap), point(span, 0.)]);
    Some((i + 2, other))
}
