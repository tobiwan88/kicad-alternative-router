use super::*;
use crate::post::via_guard::{
    covered_by_existing_via, validate_candidate_copper, via_def_covers_span, CandidatePolicy,
    PadViaPolicy,
};
use grid_core::ViaIR;

fn via_span(net_id: u32, x_nm: i64, y_nm: i64, top: usize, bottom: usize) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: top,
        bottom_layer: bottom,
    }
}

fn full_cut(layer_idx: usize, x: i64, height: i64) -> SegmentIR {
    let mut s = barrier(layer_idx, x);
    s.ay_nm = 0;
    s.by_nm = height;
    s
}

fn finger_poly(x_end: i64, y0: i64, y1: i64) -> Vec<(i64, i64)> {
    vec![
        (0, 0),
        (6_000_000, 0),
        (6_000_000, y0),
        (x_end, y0),
        (x_end, y1),
        (6_000_000, y1),
        (6_000_000, 14_000_000),
        (0, 14_000_000),
    ]
}

fn buried_board() -> BoardIR {
    let mut b = fixture();
    let mut buried = b.via_defs[0].clone();
    buried.layers = b.layers[1..3].iter().map(|l| l.name.clone()).collect();
    b.via_defs.push(buried);
    b.nets[0].via_def_idx = 1;
    b
}

#[test]
fn stitch_rejects_buried_via_def() {
    let b = buried_board();
    let mut d = DrcEngine::new(&b);
    d.add_segment(full_cut(0, 7_000_000, b.bbox_nm.3));
    let c = CompiledConstraints::empty(&b);
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 0);
    assert_eq!(d.vias.iter().flatten().count(), 0);
}

#[test]
fn stitch_rejects_coincident_fixed_blind_via() {
    let mut b = fixture();
    // Barrier at x=7M clears layer 0 to ~7.21M, leaving a 240x250 um overlap tip on layer 1.
    b.planes[1].polygon_nm = finger_poly(7_450_000, 6_000_000, 6_250_000);
    let c = CompiledConstraints::empty(&b);
    let mut d_open = DrcEngine::new(&b);
    d_open.add_segment(full_cut(0, 7_000_000, b.bbox_nm.3));
    assert_eq!(stitch_orphan_islands(&b, &mut d_open, &c, 1, false), 1);

    b.fixed_vias.push(via_span(1, 7_325_000, 6_125_000, 0, 0));
    let mut d = DrcEngine::new(&b);
    d.add_segment(full_cut(0, 7_000_000, b.bbox_nm.3));
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 0);
    assert_eq!(d.vias.iter().flatten().count(), 1);
}

#[test]
fn stitch_counts_fixed_vias_in_max_vias_budget() {
    let mut b = fixture();
    b.fixed_vias.push(via_span(1, 2_000_000, 2_000_000, 0, 3));
    let mut d = DrcEngine::new(&b);
    d.add_segment(full_cut(0, 7_000_000, b.bbox_nm.3));
    let mut c = CompiledConstraints::empty(&b);
    c.net_constraints[0].max_vias = Some(1);
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 0);
    c.net_constraints[0].max_vias = Some(2);
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 1);
}

#[test]
fn stitch_respects_allow_via_in_pad() {
    let mut b = fixture();
    b.planes[0].pad_connection = ZoneConnection::Solid;
    b.pads[1].x_nm = 7_400_000;
    b.pads[1].y_nm = 7_000_000;
    b.planes[1].polygon_nm = finger_poly(7_600_000, 6_850_000, 7_150_000);
    let mut d = DrcEngine::new(&b);
    d.add_segment(full_cut(0, 7_000_000, b.bbox_nm.3));
    let c = CompiledConstraints::empty(&b);
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 0);
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, true), 1);
}

#[test]
fn via_guard_span_and_existing_via_coverage() {
    let b = buried_board();
    assert!(via_def_covers_span(&b, &via_span(1, 0, 0, 0, 3)));
    assert!(via_def_covers_span(&b, &via_span(1, 0, 0, 3, 0)));
    let buried = ViaIR {
        via_def_idx: 1,
        ..via_span(1, 0, 0, 1, 2)
    };
    let mismatch = ViaIR {
        via_def_idx: 1,
        ..via_span(1, 0, 0, 0, 3)
    };
    assert!(via_def_covers_span(&b, &buried));
    assert!(!via_def_covers_span(&b, &mismatch));

    let mut d = DrcEngine::new(&b);
    d.add_via(via_span(1, 2_000_000, 2_000_000, 0, 3));
    d.add_via(via_span(1, 8_000_000, 8_000_000, 0, 1));
    assert!(covered_by_existing_via(
        &d,
        &via_span(1, 2_000_000, 2_000_000, 0, 2)
    ));
    assert!(!covered_by_existing_via(
        &d,
        &via_span(1, 8_000_000, 8_000_000, 0, 3)
    ));
}

#[test]
fn validate_candidate_copper_enforces_policies_and_batch_span() {
    let b = fixture();
    let mut d = DrcEngine::new(&b);
    let mut c = CompiledConstraints::empty(&b);
    let allow = CandidatePolicy {
        pad_via: PadViaPolicy::Allow,
        allow_existing_via_reuse: true,
        count_fixed_vias_in_budget: true,
    };
    let narrow = via_span(1, 3_000_000, 3_000_000, 0, 1);
    let wide = via_span(1, 3_000_000, 3_000_000, 0, 3);
    let check = |d: &mut DrcEngine, c: &CompiledConstraints, v: &[ViaIR], p: CandidatePolicy| {
        validate_candidate_copper(&b, c, d, 1, &[], v, p)
    };
    assert_eq!(
        check(&mut d, &c, &[narrow.clone(), wide.clone()], allow),
        Err("drill")
    );
    assert_eq!(check(&mut d, &c, &[wide.clone(), narrow], allow), Ok(()));

    c.via_forbidden[0] = true;
    assert_eq!(check(&mut d, &c, &[wide], allow), Err("via_forbidden"));
    c.via_forbidden[0] = false;
    c.net_constraints[0].max_vias = Some(1);
    let pair = [
        via_span(1, 2_000_000, 2_000_000, 0, 3),
        via_span(1, 8_000_000, 8_000_000, 0, 3),
    ];
    assert_eq!(check(&mut d, &c, &pair, allow), Err("via_budget"));
    c.net_constraints[0].max_vias = None;

    let pad_via = [via_span(1, b.pads[1].x_nm, b.pads[1].y_nm, 0, 3)];
    assert_eq!(check(&mut d, &c, &pad_via, allow), Ok(()));
    for pad_policy in [PadViaPolicy::ForbidSmd, PadViaPolicy::ForbidOwnPad] {
        let p = CandidatePolicy {
            pad_via: pad_policy,
            ..allow
        };
        assert_eq!(check(&mut d, &c, &pad_via, p), Err("pad_overlap"));
    }
}

#[test]
fn fallback_stitch_ignores_nearby_non_covering_blind_via() {
    let mut b = fixture();
    b.planes[0].polygon_nm = vec![
        (1_000_000, 1_000_000),
        (5_000_000, 1_000_000),
        (5_000_000, 5_000_000),
        (1_000_000, 5_000_000),
    ];
    b.planes[0].bbox_nm = (1_000_000, 1_000_000, 5_000_000, 5_000_000);
    b.planes[0].area_nm2 = 16e12;
    b.pads[0].x_nm = 2_000_000;
    b.pads[0].y_nm = 2_000_000;
    let grid = grid_core::RoutingGrid::build(&b, 250_000);
    let c = CompiledConstraints::empty(&b);
    for (top, bottom) in [(0, 0), (1, 2)] {
        let mut d = DrcEngine::new(&b);
        d.add_via(via_span(1, 3_500_000, 3_500_000, top, bottom));
        assert_eq!(
            crate::post::stitch_small_outer_pours(&b, &grid, &mut d, &c, false),
            1
        );
        assert_eq!(
            crate::post::stitch_small_outer_pours(&b, &grid, &mut d, &c, false),
            0
        );
    }
}
