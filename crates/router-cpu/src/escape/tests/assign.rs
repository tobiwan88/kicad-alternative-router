use super::*;
use crate::escape::assign_sites;
use crate::escape::augment_tap_ports;
use crate::escape::AssignInput;
use crate::escape::AugmentCtx;
use crate::escape::Candidate;
use crate::phase6::AccessMode;
use crate::phase6::Phase6Config;
use crate::types::TapPort;
use grid_core::CompiledConstraints;
use grid_core::CompiledDiffPair;
use grid_core::RoutingGrid;
use grid_core::ViaIR;

const VIA: (i64, i64) = (450_000, 200_000);

/// Via-only candidate, so conflicts depend on nothing but the site position.
fn site(b: &BoardIR, pad_id: usize, at: (i64, i64), cost: u32) -> Candidate {
    Candidate {
        geom: AccessGeom {
            pad_id,
            segs: vec![],
            via: ViaIR {
                net_id: b.pads[pad_id].net_id,
                x_nm: at.0,
                y_nm: at.1,
                diameter_nm: VIA.0,
                drill_nm: VIA.1,
                via_def_idx: 0,
                top_layer: 0,
                bottom_layer: 3,
            },
        },
        cost,
        quadrant: 0,
    }
}

/// Three pads in a row and three free via sites well below them.
fn row_board() -> (BoardIR, [(i64, i64); 3]) {
    let pads = (0..3)
        .map(|i| {
            pad(
                i + 1,
                5_000_000 + i64::from(i) * 1_000_000,
                5_000_000,
                (200_000, 200_000),
                0.0,
            )
        })
        .collect();
    let sites = [5_000_000, 6_000_000, 7_000_000].map(|x| (x, 7_000_000));
    (board(4, VIA, pads), sites)
}

fn assign(b: &BoardIR, cands: &[Vec<Candidate>], groups: &[[usize; 2]]) -> Vec<Option<usize>> {
    assign_sites(&AssignInput {
        cands,
        groups,
        board: b,
    })
}

#[test]
fn pair_escape_atomic() {
    let (b, s) = row_board();
    let mut cands = vec![
        vec![site(&b, 0, s[0], 1), site(&b, 0, s[1], 2)],
        vec![],
        vec![site(&b, 2, s[0], 1)],
    ];
    assert_eq!(assign(&b, &cands, &[[0, 1]]), [None, None, Some(0)]);
    assert_eq!(assign(&b, &cands, &[]), [Some(1), None, Some(0)]);

    // Both halves fit only when P leaves the site that N needs.
    cands[1] = vec![site(&b, 1, s[0], 1)];
    cands[2] = vec![];
    assert_eq!(assign(&b, &cands, &[[0, 1]]), [Some(1), Some(0), None]);

    // N's only site collides with both of P's: the whole pair is dropped.
    cands[1] = vec![site(&b, 1, (5_500_000, 7_000_000), 1)];
    assert_eq!(assign(&b, &cands, &[[0, 1]]), [None, None, None]);
}

#[test]
fn augmenting_chain_moves_earlier_picks() {
    let (b, s) = row_board();
    let cands = vec![
        vec![site(&b, 0, s[0], 1), site(&b, 0, s[1], 2)],
        vec![site(&b, 1, s[1], 1), site(&b, 1, s[2], 2)],
        vec![site(&b, 2, s[0], 1), site(&b, 2, s[1], 2)],
    ];
    let picks = assign(&b, &cands, &[]);
    assert!(picks.iter().all(Option::is_some), "{picks:?}");
    assert_eq!(picks[1], Some(1));

    // Three pads for two sites: one stays open and the others are untouched.
    let two: Vec<_> = (0..3)
        .map(|p| vec![site(&b, p, s[0], 1), site(&b, p, s[1], 2)])
        .collect();
    assert_eq!(assign(&b, &two, &[]), [Some(0), Some(1), None]);
}

#[test]
fn static_copper_makes_a_site_unusable() {
    let (mut b, s) = row_board();
    b.fixed_segments
        .push(segment(2, 1, s[0], (s[0].0 - 1_000_000, s[0].1)));
    let cands = vec![vec![site(&b, 0, s[0], 1), site(&b, 0, s[1], 2)]];
    assert_eq!(assign(&b, &cands, &[]), [Some(1)]);
}

/// 5x5 balls whose nets each also own a far pad, so that every ball is routable.
fn bga_with_partners() -> BoardIR {
    let mut pads = ball_grid(5, 1_000_000, 250_000);
    for i in 0..25 {
        let mut far = pad(
            i + 1,
            14_000_000,
            5_000_000 + i64::from(i) * 500_000,
            (150_000, 150_000),
            0.0,
        );
        far.reference = String::new();
        pads.push(far);
    }
    board(4, VIA, pads)
}

fn augment(
    b: &BoardIR,
    constraints: &CompiledConstraints,
    access: AccessMode,
) -> (Vec<Vec<TapPort>>, crate::phase6::Phase6Stats) {
    let grid = RoutingGrid::build(b, 125_000);
    let cfg = Phase6Config {
        access,
        ..Default::default()
    };
    let ctx = AugmentCtx {
        board: b,
        grid: &grid,
        constraints,
        cfg: &cfg,
        via_cost: 80,
        allow_via_in_pad: false,
    };
    let mut ports = vec![vec![TapPort::plain(1, 1, 0, 7)]; b.pads.len()];
    let stats = augment_tap_ports(&ctx, &mut DrcEngine::new(b), &mut ports);
    assert!(ports
        .iter()
        .all(|p| p[0].access.is_none() && p[0].tap_dist_nm == 7));
    (ports, stats)
}

#[test]
fn access_modes_add_the_documented_ports() {
    let b = bga_with_partners();
    let mut constraints = CompiledConstraints::empty(&b);
    let (ports, stats) = augment(&b, &constraints, AccessMode::Off);
    assert!(ports.iter().all(|p| p.len() == 1));
    assert_eq!(stats.arrays, 0);

    let (ports, stats) = augment(&b, &constraints, AccessMode::Ports);
    assert_eq!(
        (stats.arrays, stats.access_pads, stats.assigned),
        (1, 25, 0)
    );
    assert!(ports[25..].iter().all(|p| p.len() == 1));

    constraints.net_constraints[3].max_vias = Some(0);
    let (assigned, stats) = augment(&b, &constraints, AccessMode::Assigned);
    assert_eq!(
        (stats.access_pads, stats.assigned, stats.unassigned),
        (24, 24, 0)
    );
    assert_eq!(assigned[3].len(), 1);

    let via_nm = 80 * 125_000 / 10;
    for (mode, all) in [
        (AccessMode::Ports, &ports),
        (AccessMode::Assigned, &assigned),
    ] {
        for p in all[..25].iter().flatten() {
            let Some(a) = &p.access else { continue };
            assert_ne!(p.layer, 0);
            let s = &a.geom.segs[0];
            let dogbone = ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
            let (gx, gy) = (p.gx as i64 * 125_000, p.gy as i64 * 125_000);
            let stub = ((gx - a.geom.via.x_nm) as f64).hypot((gy - a.geom.via.y_nm) as f64);
            assert_eq!(a.stub.is_some(), stub > 0.0);
            let surcharged = mode == AccessMode::Assigned && !a.assigned;
            let want = dogbone + stub + (via_nm * if surcharged { 2 } else { 1 }) as f64;
            assert!((p.tap_dist_nm as f64 - want).abs() <= 2.0);
        }
    }
    for pad_ports in &assigned[..25] {
        let mut cells: Vec<_> = pad_ports.iter().map(|p| (p.gx, p.gy, p.layer)).collect();
        cells.sort_unstable();
        cells.dedup();
        assert_eq!(cells.len(), pad_ports.len(), "shared landing cell");
    }
}

#[test]
fn diff_pair_with_one_blocked_ball_gets_no_site() {
    let mut b = bga_with_partners();
    let mut constraints = CompiledConstraints::empty(&b);
    constraints.diff_pairs.push(CompiledDiffPair {
        name: "D".into(),
        pos_net: 12,
        neg_net: 13,
        width_nm: WIDTH_NM,
        gap_nm: 100_000,
        max_skew_nm: 0,
        allowed_layer_mask: u64::MAX,
        preferred_layer_mask: u64::MAX,
    });
    let winners = |b: &BoardIR| {
        let (ports, stats) = augment(b, &constraints, AccessMode::Assigned);
        let won = |i: usize| {
            ports[i]
                .iter()
                .any(|p| p.access.as_ref().is_some_and(|a| a.assigned))
        };
        (won(11), won(12), stats.assigned)
    };
    assert_eq!(winners(&b), (true, true, 25));
    b.pads[12].drill_nm = 1;
    assert_eq!(winners(&b), (false, false, 23));
}

fn augment_ports(
    b: &BoardIR,
    constraints: &CompiledConstraints,
    access: AccessMode,
    mut ports: Vec<Vec<TapPort>>,
) -> (Vec<Vec<TapPort>>, crate::phase6::Phase6Stats) {
    let grid = RoutingGrid::build(b, 125_000);
    let cfg = Phase6Config {
        access,
        ..Default::default()
    };
    let ctx = AugmentCtx {
        board: b,
        grid: &grid,
        constraints,
        cfg: &cfg,
        via_cost: 80,
        allow_via_in_pad: false,
    };
    let stats = augment_tap_ports(&ctx, &mut DrcEngine::new(b), &mut ports);
    (ports, stats)
}

fn access_cols(ports: &[TapPort]) -> Vec<(usize, usize)> {
    let mut cols: Vec<(usize, usize)> = ports
        .iter()
        .filter(|p| p.access.is_some())
        .map(|p| (p.gx, p.gy))
        .collect();
    cols.sort_unstable();
    cols.dedup();
    cols
}

#[test]
fn access_landing_never_shares_plain_port_column() {
    let b = bga_with_partners();
    let constraints = CompiledConstraints::empty(&b);
    let initial = vec![vec![TapPort::plain(1, 1, 0, 7)]; b.pads.len()];
    let (ports, _) = augment_ports(&b, &constraints, AccessMode::Ports, initial);
    let cols = access_cols(&ports[0]);
    assert!(!cols.is_empty());
    let mut initial = vec![vec![TapPort::plain(1, 1, 0, 7)]; b.pads.len()];
    initial[0] = cols
        .iter()
        .map(|&(gx, gy)| TapPort::plain(gx, gy, 0, 7))
        .collect();
    let (ports, _) = augment_ports(&b, &constraints, AccessMode::Ports, initial);
    assert!(
        ports[0].iter().any(|p| p.access.is_some()),
        "alternative landings remain"
    );
    for p in ports[0].iter().filter(|p| p.access.is_some()) {
        assert!(
            !cols.contains(&(p.gx, p.gy)),
            "access landing shares plain column {:?}",
            (p.gx, p.gy)
        );
    }
}

#[test]
fn pair_winner_without_landings_cancels_partner() {
    let b = bga_with_partners();
    let mut constraints = CompiledConstraints::empty(&b);
    constraints.diff_pairs.push(CompiledDiffPair {
        name: "D".into(),
        pos_net: 12,
        neg_net: 13,
        width_nm: WIDTH_NM,
        gap_nm: 100_000,
        max_skew_nm: 0,
        allowed_layer_mask: u64::MAX,
        preferred_layer_mask: u64::MAX,
    });
    let initial = vec![vec![TapPort::plain(1, 1, 0, 7)]; b.pads.len()];
    let (ports, _) = augment_ports(&b, &constraints, AccessMode::Ports, initial);
    let cols = access_cols(&ports[12]);
    assert!(!cols.is_empty(), "neg ball has landings to block");
    let mut blocked: Vec<(usize, usize)> = Vec::new();
    for &(gx, gy) in &cols {
        for dy in -2..=2 {
            for dx in -2..=2 {
                let (x, y) = (gx as i64 + dx, gy as i64 + dy);
                if x >= 0 && y >= 0 {
                    blocked.push((x as usize, y as usize));
                }
            }
        }
    }
    blocked.sort_unstable();
    blocked.dedup();
    let mut initial = vec![vec![TapPort::plain(1, 1, 0, 7)]; b.pads.len()];
    initial[12] = blocked
        .iter()
        .map(|&(gx, gy)| TapPort::plain(gx, gy, 0, 7))
        .collect();
    let (ports, _) = augment_ports(&b, &constraints, AccessMode::Assigned, initial);
    let won = |i: usize| {
        ports[i]
            .iter()
            .any(|p| p.access.as_ref().is_some_and(|a| a.assigned))
    };
    assert!(!won(12), "neg winner lost every usable landing");
    assert!(!won(11), "pair atomicity drops the partner winner too");
    assert!(
        ports[11].iter().any(|p| p.access.is_some()),
        "partner keeps its unassigned ports"
    );
}
