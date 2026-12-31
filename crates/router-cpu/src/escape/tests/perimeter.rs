use super::*;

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

pub(crate) fn qfn(count: i64, gap: i64, pitch: i64, half: (i64, i64)) -> Vec<PadIR> {
    let mut pads = Vec::new();
    let span = 2 * gap + (count - 1) * pitch;
    for side in 0..4 {
        for i in 0..count {
            let along = ORIGIN_NM + gap + i * pitch;
            let across = ORIGIN_NM + if side < 2 { 0 } else { span };
            let net = pads.len() as NetId + 1;
            pads.push(if side % 2 == 0 {
                pad(net, along, across, half, 0.0)
            } else {
                pad(net, across, along, half, 90.0)
            });
        }
    }
    with_far_mates(pads)
}

fn assigned(b: &BoardIR, grid: &RoutingGrid, ports: &mut [Vec<TapPort>]) -> Phase6Stats {
    let cfg = Phase6Config {
        access: AccessMode::Assigned,
        ..Phase6Config::off()
    };
    augment(b, grid, &CompiledConstraints::empty(b), &cfg, ports)
}

#[test]
fn fallback_is_explicit_and_optional_outside_grid() {
    let board_ir = board(
        2,
        (450_000, 200_000),
        vec![pad(1, ORIGIN_NM, ORIGIN_NM, (150_000, 150_000), 0.0)],
    );
    let grid = RoutingGrid::build(&board_ir, 150_000);
    let mut outside = board_ir.pads[0].clone();
    outside.x_nm = grid.origin_x_nm - 5_000_000;
    let mut drc = DrcEngine::new(&board_ir);
    let fallback = crate::tasks::build_pad_tap_ports(&board_ir, &grid, &mut drc, &outside, true);
    assert_eq!(fallback.len(), 1);
    assert_eq!(fallback[0].shape, crate::types::TapShape::Clamped);
    assert!(
        crate::tasks::build_pad_tap_ports(&board_ir, &grid, &mut drc, &outside, false).is_empty()
    );
}

#[test]
fn clear_qfn_needs_no_dogbones_unless_a_pad_only_has_a_fallback() {
    let board_ir = board(
        4,
        (450_000, 200_000),
        qfn(6, 800_000, 800_000, (125_000, 350_000)),
    );
    assert_eq!(
        only_array(&board_ir, ArrayKind::Perimeter).populated_sides(),
        4
    );
    let grid = RoutingGrid::build(&board_ir, 150_000);
    let mut ports = crate::tasks::build_tap_ports(&board_ir, &grid, &mut DrcEngine::new(&board_ir));
    let stats = assigned(&board_ir, &grid, &mut ports);
    assert_eq!(stats.arrays, 0);
    assert_eq!(stats.access_pads, 0);
    // Isolate provenance from cell blockage and distance on an otherwise clear pad.
    let mut tap = ports[0][0].clone();
    assert_eq!(tap.shape, crate::types::TapShape::Direct);
    tap.tap_dist_nm = 0;
    ports[0] = vec![tap];
    assert_eq!(assigned(&board_ir, &grid, &mut ports).arrays, 0);
    ports[0][0].shape = crate::types::TapShape::Clamped;
    assert_eq!(assigned(&board_ir, &grid, &mut ports).arrays, 1);
}

#[test]
fn stranded_qfn_enables_dogbones() {
    let mut board_ir = board(
        4,
        (600_000, 300_000),
        qfn(8, 850_000, 400_000, (100_000, 400_000)),
    );
    board_ir.rules.min_track_width_nm = 200_000;
    board_ir.rules.default_track_width_nm = 200_000;
    board_ir.rules.min_clearance_nm = 200_000;
    for nc in &mut board_ir.netclasses {
        nc.width_nm = 200_000;
        nc.clearance_nm = 200_000;
    }
    for n in &mut board_ir.nets {
        n.width_nm = 200_000;
        n.clearance_nm = 200_000;
    }
    let grid = RoutingGrid::build(&board_ir, 175_000);
    let mut ports = crate::tasks::build_tap_ports(&board_ir, &grid, &mut DrcEngine::new(&board_ir));
    let stats = assigned(&board_ir, &grid, &mut ports);
    assert_eq!(stats.arrays, 1);
    assert!(stats.access_pads > 0);
}

#[test]
fn clear_two_sided_soic_keeps_dogbones() {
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
    let board_ir = board(4, (450_000, 200_000), with_far_mates(soic));
    assert_eq!(
        only_array(&board_ir, ArrayKind::Perimeter).populated_sides(),
        2
    );
    let grid = RoutingGrid::build(&board_ir, 150_000);
    let mut ports = crate::tasks::build_tap_ports(&board_ir, &grid, &mut DrcEngine::new(&board_ir));
    assert_eq!(assigned(&board_ir, &grid, &mut ports).arrays, 1);
}
