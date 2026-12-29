use super::*;
use crate::escape::{pad_candidates, row_jogs};

#[test]
fn staggered_via_blocks_all_axial_sites_but_leaves_one_jog() {
    let mut opposite = pad(2, 5_250_000, 5_000_000, (175_000, 1_250_000), 0.);
    opposite.layer_mask = 8;
    let mut b = board(
        4,
        (450_000, 150_000),
        vec![
            pad(1, 5_000_000, 5_000_000, (175_000, 1_250_000), 0.),
            opposite,
            pad(3, 4_500_000, 5_000_000, (175_000, 1_250_000), 0.),
        ],
    );
    b.bbox_nm.3 = 6_300_000;
    for corner in &mut b.outline_nm {
        corner.1 = corner.1.min(b.bbox_nm.3);
    }
    for net in &mut b.nets {
        net.width_nm = 120_000;
    }
    let arr = PadArray {
        kind: ArrayKind::Rows,
        pad_ids: vec![0, 2],
        origin_nm: (5_000_000, 5_000_000),
        pitch_nm: (500_000, 0),
        axis_deg: 0.,
        cells: vec![(0, 0), (-1, 0)],
    };
    let mut drc = DrcEngine::new(&b);
    let mut sites = pad_candidates(&b, &mut drc, &arr, 0, false, false);
    assert_eq!(sites.len(), 3);
    let blocker = grid_core::ViaIR {
        net_id: 2,
        x_nm: 5_250_000,
        y_nm: 3_400_000,
        ..sites[0].geom.via
    };
    row_jogs::append(&b, &mut drc, &b.pads[0], &mut sites);
    assert_eq!(sites.len(), 5);
    drc.add_via(blocker);
    let mut legal = sites.iter().filter(|c| {
        drc.is_via_legal(&c.geom.via, None)
            && c.geom.segs.iter().all(|s| drc.is_segment_legal(s, None))
    });
    let g = &legal.next().unwrap().geom;
    assert!(legal.next().is_none());
    assert_eq!(g.segs.len(), 3);
    assert!(g.via.x_nm < 5_000_000);
    drc.add_via(g.via.clone());
    for s in &g.segs {
        drc.add_segment(s.clone());
    }
    assert!(drc.check_all().is_empty());
}
