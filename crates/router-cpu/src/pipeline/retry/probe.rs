use super::*;
use grid_core::SegmentIR;
use std::collections::BTreeSet;

impl Retry<'_> {
    pub(super) fn probe(&self, live: &mut DrcEngine, t: &RouteTask, dst: usize) -> Vec<String> {
        let mut results = Vec::new();
        for (src, end) in [(t.src_pad_id, dst), (dst, t.src_pad_id)] {
            let task = RouteTask {
                src_pad_id: src,
                goal: TaskGoal::Pad(end),
                ..t.clone()
            };
            let mut fixed = DrcEngine::new(self.board);
            let mut status = String::new();
            let result = self.route(&mut fixed, &task, end, 75_000, &mut status);
            let p = &self.board.pads[src];
            let mut line = format!(
                "fixed75 {}.{} {status} {}",
                p.reference,
                p.pad_num,
                result.err().unwrap_or("connected")
            );
            if result.is_ok() {
                let blockers = exit_conflicts(live, &fixed, (p.x_nm, p.y_nm));
                line.push_str(&format!(" exit={blockers:?}"));
            }
            results.push(line);
        }
        results
    }
}

// Limit the probe to the first 1.5 mm around the source, including long tracks crossing the boundary.
fn exit_conflicts(live: &mut DrcEngine, fixed: &DrcEngine, center: (i64, i64)) -> BTreeSet<String> {
    let name = |n: u32| {
        live.board
            .nets
            .get(n.wrapping_sub(1) as usize)
            .map_or("unassigned", |net| net.name.as_str())
    };
    let mut ids = BTreeSet::new();
    let mut conflicts = Vec::new();
    for s in fixed.segs[fixed.fixed_seg_count..].iter().flatten() {
        if let Some(part) = clip(s, center) {
            conflicts.extend(live.find_all_segment_conflicts(&part, None));
        }
    }
    for v in fixed.vias[fixed.fixed_via_count..].iter().flatten() {
        if v.x_nm.abs_diff(center.0).max(v.y_nm.abs_diff(center.1)) <= 1_500_000 {
            conflicts.extend(live.find_all_via_conflicts(v, None));
        }
    }
    for (seg, via, _) in conflicts {
        if let Some(i) = seg {
            if let Some(s) = &live.segs[i] {
                ids.insert(format!("track:{}", name(s.net_id)));
            }
        } else if let Some(i) = via {
            if let Some(v) = &live.vias[i] {
                ids.insert(format!("via:{}", name(v.net_id)));
            }
        } else {
            ids.insert("static".into());
        }
    }
    ids
}

fn clip(s: &SegmentIR, center: (i64, i64)) -> Option<SegmentIR> {
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for (a, b, c) in [(s.ax_nm, s.bx_nm, center.0), (s.ay_nm, s.by_nm, center.1)] {
        let d = b as f64 - a as f64;
        if d == 0.0 {
            if a.abs_diff(c) > 1_500_000 {
                return None;
            }
            continue;
        }
        let x = (c as f64 - a as f64 - 1_500_000.0) / d;
        let y = (c as f64 - a as f64 + 1_500_000.0) / d;
        lo = lo.max(x.min(y));
        hi = hi.min(x.max(y));
    }
    let at = |a: i64, b: i64, t: f64| (a as f64 + (b as f64 - a as f64) * t).round() as i64;
    (lo <= hi).then(|| SegmentIR {
        ax_nm: at(s.ax_nm, s.bx_nm, lo),
        ay_nm: at(s.ay_nm, s.by_nm, lo),
        bx_nm: at(s.ax_nm, s.bx_nm, hi),
        by_nm: at(s.ay_nm, s.by_nm, hi),
        ..s.clone()
    })
}

#[test]
fn probe_clips_long_segments_and_preserves_live_copper() {
    use crate::escape::tests::{ball_grid, board, segment};
    let b = board(2, (500_000, 250_000), ball_grid(2, 4_000_000, 250_000));
    let mut fixed = DrcEngine::new(&b);
    let mut live = DrcEngine::new(&b);
    let center = (5_000_000, 5_000_000);
    let path = segment(1, 0, (10_000_000, 5_000_000), center);
    assert_eq!(clip(&path, center).unwrap().ax_nm, 6_500_000);
    fixed.add_segment(path);
    live.add_segment(segment(
        2,
        0,
        (8_000_000, 4_000_000),
        (8_000_000, 6_000_000),
    ));
    assert!(exit_conflicts(&mut live, &fixed, center).is_empty());
    live.add_segment(segment(
        2,
        0,
        (6_000_000, 4_000_000),
        (6_000_000, 6_000_000),
    ));
    let before = format!("{:?}", live.segs);
    assert_eq!(
        exit_conflicts(&mut live, &fixed, center),
        BTreeSet::from([format!("track:{}", b.net(2).name)])
    );
    assert_eq!(format!("{:?}", live.segs), before);
}
