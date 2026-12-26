use super::*;
pub(super) type Hop = (usize, usize, usize, usize);
/// Find best matching `(p_src, n_src, p_dst, n_dst)` pad quadruple for a 2-pin differential pair.
pub(super) fn match_pair_endpoints(
    board: &BoardIR,
    dp: &CompiledDiffPair,
) -> Option<(usize, usize, usize, usize)> {
    let p_pads = &board.net(dp.pos_net).pad_ids;
    let n_pads = &board.net(dp.neg_net).pad_ids;
    if p_pads.len() < 2 || n_pads.len() < 2 {
        return None;
    }
    // Pair each pos pad with its nearest distinct neg pad.
    let mut best_pairs: Vec<(usize, usize, f64)> = Vec::new();
    let mut used_n: HashSet<usize> = HashSet::new();
    for &pp in p_pads {
        let pa = &board.pads[pp];
        if let Some((&np, dist)) = n_pads
            .iter()
            .filter(|np| !used_n.contains(np))
            .map(|np| {
                let pb = &board.pads[*np];
                (
                    np,
                    ((pa.x_nm - pb.x_nm) as f64).hypot((pa.y_nm - pb.y_nm) as f64),
                )
            })
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(Ordering::Equal))
        {
            if dist <= 5_000_000.0 {
                used_n.insert(np);
                best_pairs.push((pp, np, dist));
            }
        }
    }
    if best_pairs.len() < 2 {
        return None;
    }
    // Take the two farthest matched ends (start & end of the differential channel).
    let mut far = (0usize, 1usize, -1.0f64);
    for i in 0..best_pairs.len() {
        let pa = &board.pads[best_pairs[i].0];
        for j in (i + 1)..best_pairs.len() {
            let pb = &board.pads[best_pairs[j].0];
            let d = ((pa.x_nm - pb.x_nm) as f64).hypot((pa.y_nm - pb.y_nm) as f64);
            if d > far.2 {
                far = (i, j, d);
            }
        }
    }
    let (p_src, n_src, _) = best_pairs[far.0];
    let (p_dst, n_dst, _) = best_pairs[far.1];
    Some((p_src, n_src, p_dst, n_dst))
}

type End = (usize, usize);

pub(super) fn hops(board: &BoardIR, dp: &CompiledDiffPair, hs: bool) -> Vec<Vec<Hop>> {
    let legacy = || {
        match_pair_endpoints(board, dp)
            .map(|h| vec![vec![h]])
            .unwrap_or_default()
    };
    if !hs {
        return legacy();
    }
    let pads = &board.pads;
    let mut sizes = std::collections::HashMap::new();
    for p in pads {
        *sizes.entry(&p.reference).or_insert(0usize) += 1;
    }
    let active = |r: &String| r.starts_with(['U', 'J']) || r.starts_with("IC") || sizes[r] >= 8;
    let mut clusters = std::collections::BTreeMap::new();
    let distance = |a: usize, b: usize| {
        ((pads[a].x_nm - pads[b].x_nm) as f64).hypot((pads[a].y_nm - pads[b].y_nm) as f64)
    };
    for &p in &board.net(dp.pos_net).pad_ids {
        let r = &pads[p].reference;
        if !active(r) {
            continue;
        }
        for &n in &board.net(dp.neg_net).pad_ids {
            let t = &pads[n].reference;
            if !active(t) {
                continue;
            }
            if r != t
                && (distance(p, n) > 5e6
                    || board
                        .net(dp.neg_net)
                        .pad_ids
                        .iter()
                        .any(|&i| pads[i].reference == *r)
                    || board
                        .net(dp.pos_net)
                        .pad_ids
                        .iter()
                        .any(|&i| pads[i].reference == *t))
            {
                continue;
            }
            clusters.entry((r, t)).or_insert_with(Vec::new).push((p, n));
        }
    }
    if clusters.len() < 2 {
        return legacy();
    }
    let mut remaining: Vec<_> = clusters.into_values().collect();
    for ends in &mut remaining {
        ends.sort_by(|&(p, n), &(q, m)| distance(p, n).total_cmp(&distance(q, m)));
    }
    remaining.sort_by_key(|e| pads[e[0].0].reference.starts_with('J'));
    let mid = |(p, n): End| {
        (
            (pads[p].x_nm + pads[n].x_nm) / 2,
            (pads[p].y_nm + pads[n].y_nm) / 2,
        )
    };
    let mut tree = vec![remaining.remove(0)];
    let mut hops = Vec::new();
    while !remaining.is_empty() {
        let mut best = (f64::INFINITY, 0, 0);
        for (i, a) in tree.iter().enumerate() {
            for (j, b) in remaining.iter().enumerate() {
                let ((x, y), (u, v)) = (mid(a[0]), mid(b[0]));
                let d = ((x - u) as f64).hypot((y - v) as f64);
                if d < best.0 {
                    best = (d, i, j)
                }
            }
        }
        let next = remaining.remove(best.2);
        let mut choices = Vec::new();
        for &(p, n) in &tree[best.1] {
            for &(q, m) in &next {
                let ((x, y), (u, v)) = (mid((p, n)), mid((q, m)));
                let side = |a: usize, b: usize| {
                    (pads[a].y_nm - pads[b].y_nm) as f64 * (u - x) as f64
                        - (pads[a].x_nm - pads[b].x_nm) as f64 * (v - y) as f64
                };
                let span = ((u - x) as f64).hypot((v - y) as f64).max(1.);
                let longitudinal = |a: usize, b: usize| {
                    ((pads[a].x_nm - pads[b].x_nm) as f64 * (u - x) as f64
                        + (pads[a].y_nm - pads[b].y_nm) as f64 * (v - y) as f64)
                        .abs()
                        / span
                };
                choices.push((
                    side(p, n) * side(q, m) <= 0.,
                    distance(p, n) + distance(q, m) + longitudinal(p, n) + longitudinal(q, m),
                    (p, n, q, m),
                ));
            }
        }
        choices.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        hops.push(choices.into_iter().map(|c| c.2).collect());
        tree.push(next);
    }
    hops
}
