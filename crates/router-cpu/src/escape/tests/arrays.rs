use super::*;
use crate::capacity::{build_channels, Axis};
use crate::escape::assign_sites;
use crate::escape::layer_plan::plan_layers;
use crate::escape::pad_candidates;
use crate::escape::AssignInput;
use crate::escape::Candidate;
use grid_core::pad_to_point_dist;

fn all_candidates(board: &BoardIR, arr: &PadArray) -> Vec<Vec<Candidate>> {
    let mut drc = DrcEngine::new(board);
    (0..arr.pad_ids.len())
        .map(|s| pad_candidates(board, &mut drc, arr, s, false, false))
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
    let sites = |b: &BoardIR, slot, vip| {
        pad_candidates(b, &mut DrcEngine::new(b), &arr, slot, vip, false).len()
    };
    assert_eq!(sites(&b, 12, false), 0);
    assert!(sites(&b, 12, true) > 0);
    b.pads[12].drill_nm = 300_000;
    b.pads[13].net_id = 0;
    assert_eq!(sites(&b, 12, true), 0);
    assert_eq!(sites(&b, 13, true), 0);
}

/// T32
#[test]
fn depart_layers_caps_ports_per_pad() {
    let b = lane_board();
    let (all, _) = lane_ports(&b, 0, false);
    assert!(all.iter().any(|p| p.len() > 7));
    for lanes in [false, true] {
        let (ports, stats) = lane_ports(&b, 3, lanes);
        assert_eq!(stats.assigned, 64);
        assert_eq!(stats.lane_ports > 0, lanes);
        for p in &ports[..64] {
            assert!((3..=7).contains(&p.len()), "{} ports", p.len());
            let won = p.iter().filter(|p| p.access.as_ref().unwrap().assigned);
            assert!(won.count() >= 3);
        }
    }
}

#[test]
fn escape_lanes_share_channels_and_are_jointly_legal() {
    let b = lane_board();
    let (ports, stats) = lane_ports(&b, 3, true);
    let is_lane = |p: &&TapPort| p.access.as_ref().unwrap().stub_len_nm() > 700_000;
    let lanes: Vec<&TapPort> = ports.iter().flatten().filter(is_lane).collect();
    assert_eq!(lanes.len(), stats.lane_ports);

    let mut drc = DrcEngine::new(&b);
    for a in lanes.iter().map(|p| p.access.as_ref().unwrap()) {
        drc.add_via(a.geom.via.clone());
        for s in a.geom.segs.iter().chain(&a.stub) {
            drc.add_segment(s.clone());
        }
        let ends = a.stub.windows(2);
        assert!(ends.clone().count() >= 1);
        assert!(ends
            .clone()
            .all(|w| (w[0].bx_nm, w[0].by_nm) == (w[1].ax_nm, w[1].ay_nm)));
        let first = &a.stub[0];
        assert_eq!(
            (first.ax_nm, first.ay_nm),
            (a.geom.via.x_nm, a.geom.via.y_nm)
        );
    }
    assert!(drc.check_all().is_empty());

    // Horizontal runs 200 um apart on one layer are two lanes of one channel.
    let runs: Vec<(usize, i64, bool)> = (lanes.iter())
        .map(|p| &p.access.as_ref().unwrap().stub[1])
        .filter(|s| s.ay_nm == s.by_nm)
        .map(|s| (s.layer_idx, s.ay_nm, s.bx_nm > s.ax_nm))
        .collect();
    assert!(runs
        .iter()
        .any(|&(l, y, dir)| runs.contains(&(l, y + 200_000, dir))));
}

#[test]
fn layer_plan_respects_lane_capacity() {
    let b = lane_board();
    let arr = only_array(&b, ArrayKind::Area);
    let mut g = build_channels(&b, &arr, &[]);
    let mut allowed = vec![0b0011_1110u64; 64];
    allowed[27] = 0b10_0000;
    let plan = plan_layers(&mut g, &arr, &allowed, 3);
    assert!(g.channels.iter().all(|c| c.used <= c.cap));
    assert!(g.channels.iter().any(|c| c.used == 2 && c.cap == 2));
    assert_eq!(plan.ranked[27], [5]);
    assert!((0..64).all(|s| s == 27 || plan.ranked[s].len() == 3));

    // Row 3 leaves to the left: two balls share layer 1, the third moves on.
    let row3: Vec<usize> = (24..27).map(|s| plan.ranked[s][0]).collect();
    assert_eq!(row3, [1, 1, 2]);
    let c = g.nearest(Axis::H, b.pads[24].y_nm, 1).unwrap();
    assert_eq!(g.channels[c].used, 2);
}

#[test]
fn foreign_planes_on_every_inner_layer_still_leave_departures() {
    let mut b = lane_board();
    for l in 1..5 {
        b.dominant_inner_plane_net[l] = Some(64);
        b.layers[l].is_power_plane = true;
    }
    let (ports, stats) = lane_ports(&b, 3, true);
    assert!(stats.lane_ports > 0);
    assert!(
        (1..5).contains(&ports[27][0].layer),
        "{}",
        ports[27][0].layer
    );

    b.dominant_inner_plane_net[3] = None;
    let (ports, _) = lane_ports(&b, 1, false);
    assert!(ports[..63].iter().all(|p| [3, 5].contains(&p[0].layer)));
}

fn with_far_mates(mut pads: Vec<PadIR>) -> Vec<PadIR> {
    let n = pads.len();
    for i in 0..n {
        let net = pads[i].net_id;
        let mut far = pad(
            net,
            25_000_000,
            3_000_000 + i as i64 * 600_000,
            (150_000, 150_000),
            0.0,
        );
        far.reference = String::new();
        pads.push(far);
    }
    pads
}

#[test]
fn perimeter_gate_skips_clear_4sided_runs_stranded_4sided_and_keeps_2sided() {
    let cfg = Phase6Config {
        access: AccessMode::Assigned,
        ..Phase6Config::off()
    };

    // 1. Clear 4-sided QFN (0.8 mm pitch, 150 um grid): all pins have near plain taps.
    let mut clear_pads = Vec::new();
    let span = 7 * 800_000i64;
    for side in 0..4i64 {
        for i in 0..6i64 {
            let along = ORIGIN_NM + (i + 1) * 800_000;
            let across = ORIGIN_NM + if side < 2 { 0 } else { span };
            let net = clear_pads.len() as NetId + 1;
            clear_pads.push(if side % 2 == 0 {
                pad(net, along, across, (125_000, 350_000), 0.0)
            } else {
                pad(net, across, along, (125_000, 350_000), 90.0)
            });
        }
    }
    let b_clear = board(4, (450_000, 200_000), with_far_mates(clear_pads));
    assert_eq!(
        only_array(&b_clear, ArrayKind::Perimeter).populated_sides(),
        4
    );
    let g_clear = RoutingGrid::build(&b_clear, 150_000);
    let mut p_clear =
        crate::tasks::build_tap_ports(&b_clear, &g_clear, &mut DrcEngine::new(&b_clear));
    let s_clear = augment(
        &b_clear,
        &g_clear,
        &CompiledConstraints::empty(&b_clear),
        &cfg,
        &mut p_clear,
    );
    assert_eq!(s_clear.arrays, 0);
    assert_eq!(s_clear.access_pads, 0);

    // 2. Stranded 4-sided QFN (0.4 mm pitch, 0.2/0.2 mm rules => 0 mm slit): must augment.
    let mut stranded_pads = Vec::new();
    let s_span = 2 * 850_000i64 + 7 * 400_000i64;
    for side in 0..4i64 {
        for i in 0..8i64 {
            let along = ORIGIN_NM + 850_000 + i * 400_000;
            let across = ORIGIN_NM + if side < 2 { 0 } else { s_span };
            let net = stranded_pads.len() as NetId + 1;
            stranded_pads.push(if side % 2 == 0 {
                pad(net, along, across, (100_000, 400_000), 0.0)
            } else {
                pad(net, across, along, (100_000, 400_000), 90.0)
            });
        }
    }
    let mut b_str = board(4, (600_000, 300_000), with_far_mates(stranded_pads));
    b_str.rules.min_track_width_nm = 200_000;
    b_str.rules.default_track_width_nm = 200_000;
    b_str.rules.min_clearance_nm = 200_000;
    for nc in &mut b_str.netclasses {
        nc.width_nm = 200_000;
        nc.clearance_nm = 200_000;
    }
    for n in &mut b_str.nets {
        n.width_nm = 200_000;
        n.clearance_nm = 200_000;
    }
    let g_str = RoutingGrid::build(&b_str, 175_000);
    let mut p_str = crate::tasks::build_tap_ports(&b_str, &g_str, &mut DrcEngine::new(&b_str));
    let s_str = augment(
        &b_str,
        &g_str,
        &CompiledConstraints::empty(&b_str),
        &cfg,
        &mut p_str,
    );
    assert_eq!(s_str.arrays, 1);
    assert!(s_str.access_pads > 0);

    // 3. 2-sided SOIC (populated_sides() == 2) stays enabled even with clear plain taps.
    let mut soic = Vec::new();
    for j in 0..8i64 {
        for x in [ORIGIN_NM, ORIGIN_NM + 4_000_000] {
            let net = soic.len() as NetId + 1;
            soic.push(pad(
                net,
                x,
                ORIGIN_NM + j * 650_000,
                (740_000, 200_000),
                0.0,
            ));
        }
    }
    let b_soic = board(4, (450_000, 200_000), with_far_mates(soic));
    assert_eq!(
        only_array(&b_soic, ArrayKind::Perimeter).populated_sides(),
        2
    );
    let g_soic = RoutingGrid::build(&b_soic, 150_000);
    let mut p_soic = crate::tasks::build_tap_ports(&b_soic, &g_soic, &mut DrcEngine::new(&b_soic));
    let s_soic = augment(
        &b_soic,
        &g_soic,
        &CompiledConstraints::empty(&b_soic),
        &cfg,
        &mut p_soic,
    );
    assert_eq!(s_soic.arrays, 1);
}
