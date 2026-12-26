use super::*;
use crate::escape::assign_sites;
use crate::escape::pad_candidates;
use crate::escape::AssignInput;
use crate::escape::Candidate;
use grid_core::pad_to_point_dist;

fn all_candidates(board: &BoardIR, arr: &PadArray) -> Vec<Vec<Candidate>> {
    let mut drc = DrcEngine::new(board);
    (0..arr.pad_ids.len())
        .map(|s| pad_candidates(board, &mut drc, arr, s, false))
        .collect()
}

fn assign_all(board: &BoardIR, cands: &[Vec<Candidate>]) -> Vec<Option<usize>> {
    assign_sites(&AssignInput {
        cands,
        groups: &[],
        board,
    })
}

fn chosen<'c>(cands: &'c [Vec<Candidate>], picks: &[Option<usize>]) -> Vec<&'c AccessGeom> {
    cands
        .iter()
        .zip(picks)
        .filter_map(|(c, p)| p.map(|i| &c[i].geom))
        .collect()
}

fn is_ideal(board: &BoardIR, g: &AccessGeom, half_pitch: i64) -> bool {
    let p = &board.pads[g.pad_id];
    let off = |v: i64, c: i64| ((v - c).abs() - half_pitch).abs() <= 1_000;
    off(g.via.x_nm, p.x_nm) && off(g.via.y_nm, p.y_nm)
}

fn assert_candidate_limits(cands: &[Candidate]) {
    assert!(cands.len() <= 8);
    for q in 0..4 {
        assert!(cands.iter().filter(|c| c.quadrant == q).count() <= 3);
    }
    assert!(cands.windows(2).all(|w| w[0].cost <= w[1].cost));
    for g in cands.iter().map(|c| &c.geom) {
        let s = &g.segs[0];
        assert!([g.via.x_nm, g.via.y_nm, s.ax_nm, s.ay_nm]
            .iter()
            .all(|v| v % 100 == 0));
        assert_eq!((s.bx_nm, s.by_nm), (g.via.x_nm, g.via.y_nm));
    }
}

#[test]
fn kintex_like_dogbone_450_200() {
    let mut pads = ball_grid(30, 1_000_000, 250_000);
    for (i, p) in pads.iter_mut().enumerate() {
        p.x_nm += (i as i64 * 37) % 2_001 - 1_000;
        p.y_nm += (i as i64 * 91) % 2_001 - 1_000;
    }
    let b = board(6, (450_000, 200_000), pads);
    let arr = only_array(&b, ArrayKind::Area);
    let cands = all_candidates(&b, &arr);
    cands.iter().for_each(|c| assert_candidate_limits(c));
    let picks = assign_all(&b, &cands);
    assert_eq!(picks.len(), 900);
    assert!(picks.iter().all(Option::is_some));
    assert_jointly_legal(&b, chosen(&cands, &picks));

    let again = all_candidates(&b, &arr);
    let sites = |cs: &[Vec<Candidate>]| -> Vec<(i64, i64, u32)> {
        cs.iter()
            .flatten()
            .map(|c| (c.geom.via.x_nm, c.geom.via.y_nm, c.cost))
            .collect()
    };
    assert_eq!(sites(&cands), sites(&again));
    assert_eq!(picks, assign_all(&b, &again));
}

#[test]
fn polar_like_08_square() {
    const PITCH: i64 = 800_000;
    let mut b = board(6, (450_000, 150_000), ball_grid(10, PITCH, 200_000));
    // Inner-layer tracks 300 um outside both site rows next to ball row 5.
    let row_y = ORIGIN_NM + 5 * PITCH;
    let foreign = b.nets.len() as NetId + 1;
    let mut net = b.nets[0].clone();
    (net.id, net.pad_ids) = (foreign, vec![]);
    b.nets.push(net);
    for y in [row_y - PITCH / 2 - 300_000, row_y + PITCH / 2 + 300_000] {
        b.fixed_segments.push(segment(
            foreign,
            2,
            (1_000_000, y),
            (b.bbox_nm.2 - 1_000_000, y),
        ));
    }
    let arr = only_array(&b, ArrayKind::Area);
    let cands = all_candidates(&b, &arr);
    let picks = assign_all(&b, &cands);
    assert!(picks.iter().all(Option::is_some));
    let geoms = chosen(&cands, &picks);
    assert_jointly_legal(&b, geoms.iter().copied());
    for g in geoms {
        let in_row = b.pads[g.pad_id].y_nm == row_y;
        assert!(!in_row || !is_ideal(&b, g, PITCH / 2));
    }
    assert!(cands[0].iter().any(|c| is_ideal(&b, &c.geom, PITCH / 2)));
}

/// 12 leads per side at 0.4 mm; east and west leads use a 90 degree rotation.
fn qfn(via: (i64, i64)) -> BoardIR {
    const HALF: (i64, i64) = (100_000, 400_000);
    let span = 13 * 400_000;
    let mut pads = Vec::new();
    for side in 0..4 {
        for i in 0..12 {
            let along = ORIGIN_NM + 400_000 * (i + 1);
            let across = ORIGIN_NM + if side < 2 { 0 } else { span };
            let net = pads.len() as NetId + 1;
            pads.push(if side % 2 == 0 {
                pad(net, along, across, HALF, 0.0)
            } else {
                pad(net, across, along, HALF, 90.0)
            });
        }
    }
    board(4, via, pads)
}

#[test]
fn qfn_04_no_inter_lead() {
    let b = qfn((450_000, 200_000));
    let arr = only_array(&b, ArrayKind::Perimeter);
    let cands = all_candidates(&b, &arr);
    for (slot, slot_cands) in cands.iter().enumerate() {
        let p = &b.pads[arr.pad_ids[slot]];
        assert_candidate_limits(slot_cands);
        assert!(!slot_cands.is_empty(), "pad {} has no axial site", p.id);
        for v in slot_cands.iter().map(|c| &c.geom.via) {
            let (dx, dy) = ((v.x_nm - p.x_nm).abs(), (v.y_nm - p.y_nm).abs());
            let (axial, lateral) = if p.angle_deg == 0.0 {
                (dy, dx)
            } else {
                (dx, dy)
            };
            assert!(lateral <= 100, "off-axis via at pad {}", p.id);
            assert!(axial > p.hy_nm, "via beside the leads at pad {}", p.id);
        }
    }
    let picks = assign_all(&b, &cands);
    assert_jointly_legal(&b, chosen(&cands, &picks));

    // Wider than two lead pitches: a via off a mid-row lead tip still fits, but
    // never anywhere in the row itself.
    let wide = qfn((900_000, 300_000));
    let arr = only_array(&wide, ArrayKind::Perimeter);
    for c in all_candidates(&wide, &arr).iter().flatten() {
        let p = &wide.pads[c.geom.pad_id];
        assert!(pad_to_point_dist(p, c.geom.via.x_nm, c.geom.via.y_nm) > 450_000.0);
    }
}

#[test]
fn axial_sites_follow_rotated_pads() {
    for angle in [30.0, 120.0, 225.0] {
        for half in [(100_000, 400_000), (400_000, 100_000)] {
            let b = board(
                2,
                (450_000, 200_000),
                vec![pad(1, 5_000_000, 5_000_000, half, angle)],
            );
            let arr = PadArray {
                kind: ArrayKind::Perimeter,
                pad_ids: vec![0],
                origin_nm: (5_000_000, 5_000_000),
                axis_deg: 0.0,
                pitch_nm: (400_000, 400_000),
                cells: vec![(0, 0)],
            };
            let cands = &all_candidates(&b, &arr)[0];
            assert_eq!(cands.len(), 6);
            for c in cands {
                let v = &c.geom.via;
                let gap = pad_to_point_dist(&b.pads[0], v.x_nm, v.y_nm);
                let on_axis = f64::from(c.cost) - 400_000.0;
                assert!((gap - on_axis).abs() < 200.0, "{angle}: {gap} vs {on_axis}");
            }
        }
    }
}

#[test]
fn through_via_hidden_inner_obstacle() {
    const PITCH: i64 = 1_000_000;
    let mut b = board(8, (450_000, 200_000), ball_grid(5, PITCH, 250_000));
    let arr = only_array(&b, ArrayKind::Area);
    let slot = arr.pad_ids.iter().position(|&id| id == 12).unwrap();
    let ideal_count = |b: &BoardIR| {
        let cands = &all_candidates(b, &arr)[slot];
        assert!(!cands.is_empty());
        cands
            .iter()
            .filter(|c| is_ideal(b, &c.geom, PITCH / 2))
            .count()
    };
    assert_eq!(ideal_count(&b), 4);

    let (cx, cy) = (b.pads[12].x_nm, b.pads[12].y_nm);
    for (sx, sy) in [(1, 1), (-1, 1), (-1, -1), (1, -1)] {
        let at = (cx + sx * 750_000, cy + sy * 750_000);
        b.fixed_segments
            .push(segment(1, 3, at, (at.0 + 50_000, at.1)));
    }
    assert_eq!(ideal_count(&b), 0);
    let cands = all_candidates(&b, &arr);
    let pick = assign_all(&b, &cands)[slot].unwrap();
    let site = &cands[slot][pick].geom;
    let dev = ((site.via.x_nm - cx).abs() - PITCH / 2)
        .abs()
        .max(((site.via.y_nm - cy).abs() - PITCH / 2).abs());
    assert!((40_000..=110_000).contains(&dev), "offset {dev}");
    assert_jointly_legal(&b, [site]);
}

#[test]
fn skips_plated_and_unconnected_pads_and_respects_via_in_pad() {
    let mut b = board(4, (450_000, 200_000), ball_grid(5, 1_000_000, 450_000));
    let arr = only_array(&b, ArrayKind::Area);
    // 0.9 mm balls leave no room between them; only a via in the ball can fit.
    let sites =
        |b: &BoardIR, slot, vip| pad_candidates(b, &mut DrcEngine::new(b), &arr, slot, vip).len();
    assert_eq!(sites(&b, 12, false), 0);
    assert!(sites(&b, 12, true) > 0);
    b.pads[12].drill_nm = 300_000;
    b.pads[13].net_id = 0;
    assert_eq!(sites(&b, 12, true), 0);
    assert_eq!(sites(&b, 13, true), 0);
}
