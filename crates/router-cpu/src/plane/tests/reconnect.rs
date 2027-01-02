use super::super::reconnect::{clears_other_thermal_pads, commit_reconnect};
use super::*;

fn split_with_slot(slot: i64) -> BoardIR {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].pad_connection = ZoneConnection::Solid;
    b.planes[0].clearance_nm = 350_000;
    let mut top = barrier(0, 7_000_000);
    top.ay_nm = 0;
    top.by_nm = 5_000_000 - slot / 2;
    let mut bottom = top.clone();
    bottom.ay_nm = top.by_nm + slot;
    bottom.by_nm = b.bbox_nm.3;
    b.fixed_segments.extend([top, bottom]);
    b
}

fn ctx<'a>(
    b: &'a BoardIR,
    cfg: &'a crate::RouterConfig,
    c: &'a CompiledConstraints,
) -> ReconnectCtx<'a> {
    ReconnectCtx {
        board: b,
        cfg,
        constraints: c,
        via_cost: 500,
        mode: GuardMode::AllFragments,
    }
}

#[test]
fn split_pour_reconnected_when_stitch_cannot_bridge() {
    let b = split_with_slot(700_000);
    let cfg = crate::RouterConfig::default();
    let c = CompiledConstraints::empty(&b);
    let mut d = DrcEngine::new(&b);
    let before = Islands::build(&b, &d, 1);
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &before).len(), 2);
    assert_eq!(
        reconnect_split_planes(&ctx(&b, &cfg, &c), &mut d, &Default::default()),
        1
    );
    let after = Islands::build(&b, &d, 1);
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &after).len(), 1);
    let added: Vec<_> = d.segs[d.fixed_seg_count..]
        .iter()
        .enumerate()
        .filter_map(|(i, s)| s.clone().map(|seg| (d.fixed_seg_count + i, seg)))
        .collect();
    assert!(!added.is_empty());
    assert!(added
        .iter()
        .all(|(i, seg)| d.is_segment_legal(seg, Some(*i))));
    assert_eq!(
        reconnect_split_planes(&ctx(&b, &cfg, &c), &mut d, &Default::default()),
        0
    );
}

#[test]
fn forbidden_layer_or_protected_net_leaves_copper_unchanged() {
    for protect in [false, true] {
        let mut b = split_with_slot(700_000);
        if protect {
            b.nets[0].name = "MCLK".into();
        }
        let mut c = CompiledConstraints::empty(&b);
        if !protect {
            c.net_constraints[0].allowed_layer_mask &= !1;
        }
        let cfg = crate::RouterConfig::default();
        let mut d = DrcEngine::new(&b);
        let orig = format!("{:?} {:?}", d.segs, d.vias);
        assert_eq!(
            reconnect_split_planes(&ctx(&b, &cfg, &c), &mut d, &Default::default()),
            0
        );
        assert_eq!(format!("{:?} {:?}", d.segs, d.vias), orig);
    }
}

#[test]
fn rejects_shortcut_across_third_thermal_pad_and_foreign_pour_split() {
    let mut b = split_with_slot(700_000);
    let mut third = b.pads[1].clone();
    third.id = b.pads.len();
    third.x_nm = 7_000_000;
    third.y_nm = 5_000_000;
    b.nets[0].pad_ids.push(third.id);
    b.pads.push(third);
    b.planes[0].pad_connection = ZoneConnection::Thermal;
    let shortcut = SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 150_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 9_000_000,
        by_nm: 5_000_000,
    };
    assert!(!clears_other_thermal_pads(&b, &shortcut, 0, 1));
    let short_to_third = SegmentIR {
        bx_nm: 7_000_000,
        ..shortcut
    };
    assert!(clears_other_thermal_pads(&b, &short_to_third, 0, 3));

    let mut full = fixture();
    full.planes[0].net_id = 1;
    full.planes[1].net_id = 2;
    full.planes[1].layer_idx = 1;
    let mut d = DrcEngine::new(&full);
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = full.bbox_nm.3;
    d.add_segment(cut);
    let orig = format!("{:?} {:?}", d.segs, d.vias);
    let map = Islands::build(&full, &d, 1);
    let bp = NetPartition::of_with_islands(&full, &d, 1, &map);
    let cross = SegmentIR {
        net_id: 1,
        layer_idx: 1,
        width_nm: 150_000,
        ax_nm: 7_000_000,
        ay_nm: 0,
        bx_nm: 7_000_000,
        by_nm: full.bbox_nm.3,
    };
    let cfg = crate::RouterConfig::default();
    let c = CompiledConstraints::empty(&full);
    assert!(commit_reconnect(
        &ctx(&full, &cfg, &c),
        &mut d,
        1,
        (0, 1),
        &bp,
        vec![cross],
        vec![]
    )
    .is_none());
    assert_eq!(format!("{:?} {:?}", d.segs, d.vias), orig);
}

#[test]
fn pending_plane_gets_a_turn_before_an_unroutable_pour_exhausts_the_budget() {
    let mut b = split_with_slot(700_000);
    // Five isolated pads on a different layer offer ten futile pairs on the first pour.
    b.nets.swap(0, 1);
    b.nets[0].id = 1;
    b.nets[1].id = 2;
    b.pads[0].net_id = 2;
    b.pads[1].net_id = 2;
    b.pads[2].net_id = 1;
    for segment in &mut b.fixed_segments {
        segment.net_id = 1;
    }
    b.planes[0].net_id = 2;
    let mut extra = b.planes[0].clone();
    extra.id = 1;
    extra.layer_idx = 1;
    extra.net_id = 1;
    b.planes.push(extra);
    for x in [2, 4, 6, 8] {
        let mut pad = b.pads[2].clone();
        pad.id = b.pads.len();
        pad.x_nm = x * 1_000_000;
        pad.layer_mask = 8;
        b.nets[0].pad_ids.push(pad.id);
        b.pads.push(pad);
    }
    let cfg = crate::RouterConfig::default();
    let mut c = CompiledConstraints::empty(&b);
    c.net_constraints[0].allowed_layer_mask = 0;
    for (pending, expected) in [(Default::default(), 0), ([1].into(), 1)] {
        let mut d = DrcEngine::new(&b);
        assert_eq!(
            reconnect_split_planes(&ctx(&b, &cfg, &c), &mut d, &pending),
            expected
        );
    }
}
