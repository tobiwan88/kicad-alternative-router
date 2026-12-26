use super::*;
use crate::escape::tests::{ball_grid, board, only_array, segment};
use grid_core::package::ArrayKind;
use grid_core::{BoardIR, ViaIR};

const MM: i64 = 1_000_000;

/// One via per ball, half a pitch down and right of it.
fn ideal_vias(b: &BoardIR, pitch: i64) -> Vec<ViaIR> {
    b.pads
        .iter()
        .map(|p| ViaIR {
            net_id: p.net_id,
            x_nm: p.x_nm + pitch / 2,
            y_nm: p.y_nm + pitch / 2,
            diameter_nm: b.via_defs[0].diameter_nm,
            drill_nm: b.via_defs[0].drill_nm,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: b.num_layers() - 1,
        })
        .collect()
}

fn caps(g: &ChannelGraph, layer: usize) -> Vec<u8> {
    let on_layer = g.channels.iter().filter(|c| c.layer == layer);
    on_layer.map(|c| c.cap).collect()
}

/// T32
#[test]
fn one_mm_bga_has_two_lanes_per_channel() {
    let b = board(4, (450_000, 200_000), ball_grid(6, MM, 250_000));
    let arr = only_array(&b, ArrayKind::Area);
    let g = build_channels(&b, &arr, &ideal_vias(&b, MM));
    for layer in 1..4 {
        assert_eq!(caps(&g, layer), [2; 12]);
    }
    assert_eq!(
        caps(&g, 0),
        [0; 12],
        "balls fill the channels on their layer"
    );

    let c = g.nearest(Axis::H, b.pads[12].y_nm, 1).unwrap();
    let lanes: Vec<i64> = g.lanes(&g.channels[c]).collect();
    let y = b.pads[12].y_nm;
    assert_eq!(lanes, [y - 100_000, y + 100_000]);
}

#[test]
fn capacity_follows_via_size_and_static_copper() {
    let grid = || ball_grid(6, MM, 250_000);
    let inner = |b: &BoardIR| {
        let arr = only_array(b, ArrayKind::Area);
        build_channels(b, &arr, &ideal_vias(b, MM))
    };
    // Gaps between via edges: 0.7 mm holds three lanes, 0.69 mm only two.
    for (dia, cap) in [(300_000, 3), (310_000, 2), (700_000, 1), (710_000, 0)] {
        assert_eq!(caps(&inner(&board(4, (dia, 100_000), grid())), 1)[0], cap);
    }

    let mut b = board(4, (450_000, 200_000), grid());
    let y = b.pads[12].y_nm - 100_000;
    let on = |g: &ChannelGraph, layer| {
        let at = g.nearest(Axis::H, y + 100_000, layer).unwrap();
        (g.channels[at].cap, i64::from(g.channels[at].line))
    };
    // A short track only blocks the lanes it touches; one along the row takes a lane.
    b.fixed_segments
        .push(segment(1, 1, (6 * MM, y), (7 * MM, y)));
    b.fixed_segments
        .push(segment(1, 2, (4 * MM, y), (11 * MM, y)));
    let g = inner(&b);
    assert_eq!(on(&g, 1).0, 2);
    let (cap, line) = on(&g, 2);
    assert_eq!(cap, 1);
    assert!(line >= y + 200_000);
}

#[test]
fn one_jogged_via_does_not_close_a_channel() {
    let b = board(4, (450_000, 200_000), ball_grid(6, MM, 250_000));
    let arr = only_array(&b, ArrayKind::Area);
    let mut vias = ideal_vias(&b, MM);
    vias[14].y_nm -= 100_000;
    let g = build_channels(&b, &arr, &vias);
    assert_eq!(caps(&g, 1), [2; 12]);
}
