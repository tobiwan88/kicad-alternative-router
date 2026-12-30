use super::*;
use crate::escape::pad_candidates;
use grid_core::PlaneIR;

#[test]
fn outer_pour_spoke_surcharge_prefers_dogbone_away_from_neighbor_thermal_ray() {
    let mut b = super::board(
        2,
        (500_000, 250_000),
        vec![
            pad(1, 5_000_000, 5_000_000, (150_000, 350_000), 0.0),
            pad(2, 5_000_000, 6_200_000, (250_000, 250_000), 0.0),
        ],
    );
    b.planes.push(PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 2,
        layer_idx: 0,
        polygon_nm: vec![
            (1_000_000, 1_000_000),
            (9_000_000, 1_000_000),
            (9_000_000, 9_000_000),
            (1_000_000, 9_000_000),
        ],
        bbox_nm: (1_000_000, 1_000_000, 9_000_000, 9_000_000),
        area_nm2: 6.4e13,
        clearance_nm: 150_000,
        is_inner: false,
        thermal_gap_nm: 250_000,
        thermal_bridge_width_nm: 200_000,
        min_thickness_nm: 150_000,
        priority: 0,
        thermal_min_spokes: 2,
    });
    let arr = PadArray {
        kind: ArrayKind::Rows,
        origin_nm: (5_000_000, 5_000_000),
        pitch_nm: (1_200_000, 1_200_000),
        axis_deg: 0.0,
        cells: vec![(0, 0), (0, 1)],
        pad_ids: vec![0, 1],
    };
    let mut drc = DrcEngine::new(&b);
    let mut fixed = pad_candidates(&b, &mut drc, &arr, 0, false, false);
    let coords = |sites: &[crate::escape::Candidate]| {
        let mut points: Vec<_> = sites
            .iter()
            .map(|s| (s.geom.via.x_nm, s.geom.via.y_nm))
            .collect();
        points.sort_unstable();
        points
    };
    let original = coords(&fixed);
    let cost: u64 = fixed.iter().map(|s| u64::from(s.cost)).sum();
    crate::escape::thermal_cost::rerank(&b, &b.pads[0], &mut fixed);
    assert_eq!(coords(&fixed), original);
    assert!(fixed.iter().map(|s| u64::from(s.cost)).sum::<u64>() > cost);
    assert!(fixed.windows(2).all(|p| p[0].cost <= p[1].cost));
    let cands = pad_candidates(&b, &mut drc, &arr, 0, false, true);
    assert!(!cands.is_empty());
    assert!(
        cands[0].geom.via.y_nm < 5_000_000,
        "cheapest escape must go -Y away from neighbor GND thermal spokes, got {:?}",
        cands[0].geom.via
    );
}
