use crate::{
    geometry::connectivity::NetPartition,
    types::{RouteTask, TaskGoal},
};
use grid_core::{BoardIR, NetId};
use std::collections::{BTreeSet, BinaryHeap};

pub(crate) fn ordered_open_pairs(
    board: &BoardIR,
    part: &NetPartition,
    limit: usize,
    pending: &BTreeSet<usize>,
) -> Vec<(usize, usize, i64)> {
    let isolated: BTreeSet<_> = part
        .groups()
        .iter()
        .filter_map(|group| match group.as_slice() {
            [id] if pending.contains(id) => Some(*id),
            _ => None,
        })
        .collect();
    let mut pairs = ordered_open_pairs_where(board, part, limit, |a, b| {
        isolated.is_empty() || isolated.contains(&a) || isolated.contains(&b)
    });
    for (a, b, _) in &mut pairs {
        if isolated.contains(b) && !isolated.contains(a) {
            std::mem::swap(a, b);
        }
    }
    pairs
}

pub(crate) fn ordered_open_pairs_where(
    board: &BoardIR,
    part: &NetPartition,
    limit: usize,
    eligible: impl Fn(usize, usize) -> bool,
) -> Vec<(usize, usize, i64)> {
    if limit == 0 {
        return Vec::new();
    }
    let groups = part.groups();
    let mut heap: BinaryHeap<(u128, usize, usize)> = BinaryHeap::with_capacity(limit.min(64));
    for (gi, ga) in groups.iter().enumerate() {
        for gb in &groups[gi + 1..] {
            for &pa in ga {
                for &pb in gb {
                    if !eligible(pa, pb) {
                        continue;
                    }
                    let (a, b) = (&board.pads[pa], &board.pads[pb]);
                    let d2 = (a.x_nm.abs_diff(b.x_nm) as u128).pow(2)
                        + (a.y_nm.abs_diff(b.y_nm) as u128).pow(2);
                    let entry = (d2, pa, pb);
                    if heap.len() < limit {
                        heap.push(entry);
                    } else if heap.peek().is_some_and(|top| entry < *top) {
                        heap.pop();
                        heap.push(entry);
                    }
                }
            }
        }
    }
    heap.into_sorted_vec()
        .into_iter()
        .map(|(d2, pa, pb)| (pa, pb, (d2 as f64).sqrt() as i64))
        .collect()
}

pub(crate) fn make_task(
    b: &BoardIR,
    n: NetId,
    w: i64,
    (pa, pb, dist): (usize, usize, i64),
) -> RouteTask {
    let net = b.net(n);
    let idx = net.via_def_idx;
    let (via_dia_nm, via_drill_nm, via_def_idx) = b
        .via_defs
        .get(idx)
        .map_or((0, 0, 0), |v| (v.diameter_nm, v.drill_nm, idx));
    let (p0, p1) = (&b.pads[pa], &b.pads[pb]);
    let bbox_nm = (
        p0.x_nm.min(p1.x_nm),
        p0.y_nm.min(p1.y_nm),
        p0.x_nm.max(p1.x_nm),
        p0.y_nm.max(p1.y_nm),
    );
    RouteTask {
        id: 0,
        net_id: n,
        class_id: net.class_id,
        width_nm: w,
        via_dia_nm,
        via_drill_nm,
        via_def_idx,
        src_pad_id: pa,
        goal: TaskGoal::Pad(pb),
        est_dist_nm: dist,
        bbox_nm,
    }
}

#[test]
fn ordered_open_pairs_streams_closest_pairs() {
    use crate::{
        escape::tests::{ball_grid, board},
        geometry::connectivity::ContactMode,
    };
    let mut pads = ball_grid(2, 4_000_000, 250_000);
    pads.truncate(3);
    for p in &mut pads {
        p.net_id = 1;
    }
    pads[0].x_nm = 2_000_000;
    pads[1].x_nm = 5_000_000;
    pads[2].x_nm = 10_000_000;
    pads[0].y_nm = 4_000_000;
    pads[1].y_nm = 4_000_000;
    pads[2].y_nm = 4_000_000;
    let b = board(2, (500_000, 250_000), pads);
    let d = drc_check::DrcEngine::new(&b);
    let part = NetPartition::of(&b, &d, 1, ContactMode::Exact);
    assert!(ordered_open_pairs(&b, &part, 0, &BTreeSet::new()).is_empty());
    let top1 = ordered_open_pairs(&b, &part, 1, &BTreeSet::new());
    assert_eq!(top1.len(), 1);
    assert_eq!((top1[0].0, top1[0].1), (0, 1));
    let pending = BTreeSet::from([2]);
    assert_eq!(
        ordered_open_pairs(&b, &part, 1, &pending),
        [(2, 1, 5_000_000)]
    );
    let joined = NetPartition::new(vec![vec![0], vec![1, 2]]);
    assert_eq!(ordered_open_pairs(&b, &joined, 1, &pending), top1);
    let top2 = ordered_open_pairs(&b, &part, 2, &BTreeSet::new());
    assert_eq!(
        top2.iter().map(|&(a, b, _)| (a, b)).collect::<Vec<_>>(),
        vec![(0, 1), (1, 2)]
    );
}
