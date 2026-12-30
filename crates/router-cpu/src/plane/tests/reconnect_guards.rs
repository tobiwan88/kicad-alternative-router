use super::super::reconnect::commit_reconnect;
use super::*;

fn cfg_and_c(b: &BoardIR, allow_via_in_pad: bool) -> (crate::RouterConfig, CompiledConstraints) {
    (
        crate::RouterConfig {
            allow_via_in_pad,
            ..Default::default()
        },
        CompiledConstraints::empty(b),
    )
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
fn rejects_newly_actionable_starved_thermal_site_even_when_set_unchanged() {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].pad_connection = ZoneConnection::Thermal;
    b.planes[0].thermal_min_spokes = 2;
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    b.fixed_segments.push(cut);
    let mut d = DrcEngine::new(&b);
    let before_map = Islands::build(&b, &d, 1);
    let before_part = NetPartition::of_with_islands(&b, &d, 1, &before_map);
    assert_eq!(before_part.len(), 2);
    assert_eq!(before_map.starved_sites, [(0, 0), (0, 1)].into());

    // Direct bypass on layer 1 joins pads electrically without anchoring their thermal islands.
    let bypass = SegmentIR {
        net_id: 1,
        layer_idx: 1,
        width_nm: 150_000,
        ax_nm: b.pads[0].x_nm,
        ay_nm: b.pads[0].y_nm,
        bx_nm: b.pads[1].x_nm,
        by_nm: b.pads[1].y_nm,
    };
    let (cfg, c) = cfg_and_c(&b, false);
    let orig = format!("{:?} {:?}", d.segs, d.vias);
    assert!(commit_reconnect(
        &ctx(&b, &cfg, &c),
        &mut d,
        1,
        (0, 1),
        &before_part,
        vec![bypass],
        vec![]
    )
    .is_none());
    assert_eq!(format!("{:?} {:?}", d.segs, d.vias), orig);
}

#[test]
fn rejects_partition_improving_reconnect_that_splits_foreign_pour() {
    let mut b = fixture();
    b.planes[1].net_id = 2;
    b.planes[1].layer_idx = 1;
    b.planes[1].polygon_nm = vec![
        (6_000_000, 4_000_000),
        (8_000_000, 4_000_000),
        (8_000_000, 6_000_000),
        (6_000_000, 6_000_000),
    ];
    b.planes[1].bbox_nm = (6_000_000, 4_000_000, 8_000_000, 6_000_000);
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    b.fixed_segments.push(cut);
    let mut d = DrcEngine::new(&b);
    let before_part = NetPartition::of_with_islands(&b, &d, 1, &Islands::build(&b, &d, 1));
    assert_eq!(before_part.len(), 2);

    let via_a = grid_core::ViaIR {
        net_id: 1,
        x_nm: b.pads[0].x_nm - 1_000_000,
        y_nm: b.pads[0].y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    };
    let via_b = grid_core::ViaIR {
        x_nm: b.pads[1].x_nm,
        y_nm: b.pads[1].y_nm,
        ..via_a
    };
    let bridge = SegmentIR {
        net_id: 1,
        layer_idx: 1,
        width_nm: 150_000,
        ax_nm: via_a.x_nm,
        ay_nm: via_a.y_nm,
        bx_nm: via_b.x_nm,
        by_nm: via_b.y_nm,
    };
    let guard = PlaneGuard::capture_with(&b, &d, GuardMode::AllFragments);
    let mut tx = drc_check::edit::DrcTxn::begin(&mut d);
    tx.add_via(via_a.clone());
    tx.add_via(via_b.clone());
    tx.add_segment(bridge.clone());
    let after_map = Islands::build(&b, tx.query(), 1);
    let after_part = NetPartition::of_with_islands(&b, tx.query(), 1, &after_map);
    assert_eq!(after_part.len(), 1);
    assert!(guard
        .regression(&b, tx.query())
        .is_some_and(|r| r.starts_with("islands ")));
    drop(tx);

    let (cfg, c) = cfg_and_c(&b, true);
    let orig = format!("{:?} {:?}", d.segs, d.vias);
    assert!(commit_reconnect(
        &ctx(&b, &cfg, &c),
        &mut d,
        1,
        (0, 1),
        &before_part,
        vec![bridge],
        vec![via_a, via_b]
    )
    .is_none());
    assert_eq!(format!("{:?} {:?}", d.segs, d.vias), orig);
}
