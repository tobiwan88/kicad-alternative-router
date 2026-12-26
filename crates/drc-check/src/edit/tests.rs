use super::*;
use crate::{DrcEngine, ViolationKind};
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{BoardIR, DesignRules, LayerIR, NetClassIR, NetIR, StackupIR};

const MM: i64 = 1_000_000;

fn seg(net: u32, layer: usize, ax: i64, ay: i64, bx: i64, by: i64) -> SegmentIR {
    SegmentIR {
        net_id: net,
        layer_idx: layer,
        width_nm: 200_000,
        ax_nm: ax * MM,
        ay_nm: ay * MM,
        bx_nm: bx * MM,
        by_nm: by * MM,
    }
}

fn via(net: u32, x: i64, y: i64) -> ViaIR {
    ViaIR {
        net_id: net,
        x_nm: x * MM,
        y_nm: y * MM,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 2,
    }
}

fn board() -> BoardIR {
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "txn".into(),
        layers: (0..3)
            .map(|i| LayerIR {
                index: i,
                name: format!("L{i}"),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![(0, 0), (10 * MM, 0), (10 * MM, 10 * MM), (0, 10 * MM)],
        bbox_nm: (0, 0, 10 * MM, 10 * MM),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: [1, 2]
            .iter()
            .map(|&id| NetIR {
                id,
                name: format!("N{id}"),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            })
            .collect(),
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: vec!["L0".into(), "L2".into()],
        }],
        dominant_inner_plane_net: vec![None; 3],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&["L0".into(), "L1".into(), "L2".into()]),
        fixed_segments: vec![seg(1, 0, 1, 1, 3, 1)],
        fixed_vias: vec![via(1, 8, 1)],
        tuning_profiles: Default::default(),
    }
}

fn setup(board: &BoardIR) -> DrcEngine<'_> {
    let mut e = DrcEngine::new(board);
    e.add_segment(seg(1, 0, 1, 2, 4, 2)); // routed seg 1
    e.add_segment(seg(1, 0, 1, 3, 4, 3)); // routed seg 2
    e.add_segment(seg(2, 0, 6, 8, 9, 8)); // routed seg 3
    e.add_via(via(1, 2, 8)); // routed via 1
    e.add_via(via(1, 8, 6)); // routed via 2
    e
}

fn snap(e: &mut DrcEngine<'_>) -> (String, String, String) {
    (
        format!("{:?}", e.segs),
        format!("{:?}", e.vias),
        format!("{:?}", e.check_all()),
    )
}

#[test]
fn txn_restores_slot_ids() {
    let board = board();
    let mut engine = setup(&board);
    let (seg_len, via_len) = (engine.segs.len(), engine.vias.len());
    assert_eq!((seg_len, via_len), (4, 3));
    let before = snap(&mut engine);
    let probe = SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 2 * MM,
        ay_nm: 2 * MM + 350_000,
        bx_nm: 4 * MM,
        by_nm: 2 * MM + 350_000,
    };
    let probe_via = via(2, 2, 2);
    let conflict_before = engine.find_segment_conflict(&probe, None);
    assert_eq!(
        conflict_before,
        Some((Some(1), None, ViolationKind::SegmentSegmentClearance))
    );
    let via_conflict_before = engine.find_via_conflict(&probe_via, None);
    let removed_segs = (engine.segs[1].clone(), engine.segs[2].clone());
    let removed_via = engine.vias[1].clone();

    {
        let mut txn = DrcTxn::begin(&mut engine);
        let sp0 = txn.savepoint();
        assert_eq!(sp0, Savepoint(0));
        assert!(txn.remove_segment(1));
        assert!(txn.remove_segment(2));
        assert!(txn.remove_via(1));
        let a = txn.add_segment(seg(2, 0, 1, 9, 3, 9));
        let b = txn.add_segment(seg(1, 1, 1, 6, 4, 6));
        let c = txn.add_via(via(2, 5, 9));
        assert_eq!((a, b, c), (seg_len, seg_len + 1, via_len));
        assert!(txn.remove_segment(a));
        assert_eq!(txn.query().find_segment_conflict(&probe, None), None);
        txn.rollback_to(sp0);
        txn.commit();
    }

    assert_eq!((engine.segs.len(), engine.vias.len()), (seg_len, via_len));
    assert_eq!(
        format!("{:?}", engine.segs[1]),
        format!("{:?}", removed_segs.0)
    );
    assert_eq!(
        format!("{:?}", engine.segs[2]),
        format!("{:?}", removed_segs.1)
    );
    assert_eq!(
        format!("{:?}", engine.vias[1]),
        format!("{:?}", removed_via)
    );
    assert_eq!(snap(&mut engine), before);
    assert_eq!(engine.find_segment_conflict(&probe, None), conflict_before);
    assert_eq!(
        engine.find_via_conflict(&probe_via, None),
        via_conflict_before
    );
}

#[test]
fn txn_rolls_back_on_drop() {
    let board = board();

    // Early drop without commit restores the exact start state.
    let mut engine = setup(&board);
    let before = snap(&mut engine);
    let lens = (engine.segs.len(), engine.vias.len());
    {
        let mut txn = DrcTxn::begin(&mut engine);
        txn.add_segment(seg(1, 0, 1, 9, 4, 9));
        txn.add_via(via(1, 5, 9));
        assert!(txn.remove_segment(3));
        assert!(txn.remove_via(2));
    }
    assert_eq!((engine.segs.len(), engine.vias.len()), lens);
    assert_eq!(snap(&mut engine), before);

    // Commit inner (keep edits past the inner savepoint), drop outer: all undone.
    {
        let mut txn = DrcTxn::begin(&mut engine);
        txn.add_segment(seg(1, 0, 1, 9, 4, 9));
        let _inner = txn.savepoint();
        txn.add_segment(seg(2, 0, 1, 8, 3, 8));
        assert!(txn.remove_segment(1));
        drop(txn);
    }
    assert_eq!((engine.segs.len(), engine.vias.len()), lens);
    assert_eq!(snap(&mut engine), before);

    // Roll back inner, commit outer: only pre-inner edits survive.
    let keep = seg(1, 0, 1, 9, 4, 9);
    let later = seg(2, 0, 1, 8, 3, 8);
    {
        let mut txn = DrcTxn::begin(&mut engine);
        let a = txn.add_segment(keep.clone());
        assert_eq!(a, lens.0);
        let inner = txn.savepoint();
        let b = txn.add_segment(seg(1, 1, 1, 6, 4, 6));
        assert!(txn.remove_via(1));
        txn.rollback_to(inner);
        assert_eq!(txn.query().segs.len(), lens.0 + 1);
        let c = txn.add_segment(later.clone());
        assert_eq!(c, b);
        txn.commit();
    }
    assert_eq!(engine.segs.len(), lens.0 + 2);
    assert_eq!(
        format!("{:?}", engine.segs[lens.0]),
        format!("{:?}", Some(keep))
    );
    assert_eq!(
        format!("{:?}", engine.segs[lens.0 + 1]),
        format!("{:?}", Some(later))
    );
    assert_eq!(format!("{:?}", engine.vias), before.1);

    // Fixed / empty / out-of-bounds removal: false, no log entry, no mutation.
    let mut txn = DrcTxn::begin(&mut engine);
    let logged = txn.log.len();
    assert!(!txn.remove_segment(0));
    assert!(!txn.remove_via(0));
    assert!(!txn.remove_segment(999));
    assert!(!txn.remove_via(999));
    assert_eq!(txn.log.len(), logged);
    assert!(txn.query().segs[0].is_some());
    assert!(txn.query().vias[0].is_some());
    assert!(txn.remove_segment(1));
    assert!(!txn.remove_segment(1));
    assert_eq!(txn.log.len(), logged + 1);
    txn.commit();
    assert!(engine.segs[0].is_some());
    assert!(engine.vias[0].is_some());
    assert!(engine.segs[1].is_none());
}
