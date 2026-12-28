use super::build_fixed_connectivity;
use crate::tasks::build_tasks;
use grid_core::BoardIR;

fn connector() -> BoardIR {
    let dsn = r#"
    (pcb connector
      (resolution um 10)
      (structure
        (layer F.Cu (type signal))
        (layer B.Cu (type signal))
        (boundary (path pcb 0 0 0 10000 0 10000 -10000 0 -10000 0 0))
        (rule (width 120) (clearance 100)))
      (library
        (image P (pin P1 1 0 0))
        (padstack P1 (shape (rect F.Cu -175 -1250 175 1250))))
      (placement
        (component P (place J1 3000 -5000 front 0))
        (component P (place J2 3500 -5000 front 0)))
      (network (net SIG (pins J1-1 J2-1)))
      (wiring (wire (path F.Cu 120 3000 -5000 2000 -5000) (net SIG))))
    "#;
    let parsed = dsn_ses_io::parse_dsn(dsn).expect("valid connector fixture");
    let board = BoardIR::from_dsn_with_wiring(&parsed, None, None, true);
    assert_eq!(board.fixed_segments.len(), 1);
    assert_eq!(board.pads.len(), 2);
    board
}

#[test]
fn thin_pads_with_overlapping_bounds_still_need_a_route() {
    let board = connector();
    let fixed = build_fixed_connectivity(&board);
    assert!(!fixed.pads_connected(board.pads[0].net_id, 0, 1));
    let (tasks, _, _, skipped) = build_tasks(&board, &fixed, &[]);
    assert_eq!((tasks.len(), skipped), (1, 0));
}

#[test]
fn shared_layer_and_actual_copper_gap_determine_contact() {
    let mut board = connector();
    let net = board.pads[0].net_id;
    for (gap, connected) in [(0, true), (1_500, true), (1_501, false)] {
        board.pads[1].x_nm = board.pads[0].x_nm + 350_000 + gap;
        let fixed = build_fixed_connectivity(&board);
        assert_eq!(fixed.pads_connected(net, 0, 1), connected);
    }
    board.pads[1].angle_deg = 90.0;
    assert!(build_fixed_connectivity(&board).pads_connected(net, 0, 1));
    board.pads[1].layer_mask = 2;
    assert!(!build_fixed_connectivity(&board).pads_connected(net, 0, 1));
}
