use super::*;
use crate::escape::access_at;
use crate::escape::mark_dead_access;
use crate::escape::plane_drop_path;
use crate::escape::port_cost;
use crate::escape::reserve_sites;
use crate::escape::splice_access;
use crate::escape::SiteShield;
use crate::phase6::AccessMode;
use crate::phase6::Phase6Config;
use crate::pipeline::halos::add_path_occ_halo;
use crate::pipeline::halos::remove_path_occ_halo;
use crate::pipeline::repair::{pass1::attempt_round, Ctx};
use crate::search::{astar_shielded, HardBlockedOpts};
use crate::transaction::CopperState;
use crate::types::profile_index;
use crate::types::AStarScratch;
use crate::types::GridPath;
use crate::types::HaloStampScratch;
use crate::types::TapPort;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;

struct Fixture {
    board: BoardIR,
    grid: RoutingGrid,
    ports: Vec<Vec<TapPort>>,
}

/// Two 4x4 arrays whose equally numbered balls share a net: pads `i`, `16 + i`.
fn fixture() -> Fixture {
    let mut pads = ball_grid(4, 1_000_000, 250_000);
    let mut other = pads.clone();
    for p in &mut other {
        p.x_nm += 8_000_000;
        p.reference = "U2".into();
    }
    pads.extend(other);
    let board = board(4, (450_000, 200_000), pads);
    let grid = RoutingGrid::build(&board, 125_000);
    let cfg = Phase6Config {
        access: AccessMode::Assigned,
        ..Phase6Config::off()
    };
    let mut ports = vec![vec![]; board.pads.len()];
    let none = CompiledConstraints::empty(&board);
    let stats = augment(&board, &grid, &none, &cfg, &mut ports);
    assert_eq!((stats.arrays, stats.assigned), (2, 32));
    Fixture { board, grid, ports }
}

impl Fixture {
    fn winner(&self, pad_id: usize, layer: usize) -> &TapPort {
        let won = |p: &&TapPort| p.layer == layer && p.access.as_ref().unwrap().assigned;
        self.ports[pad_id].iter().find(won).unwrap()
    }

    /// Straight-then-diagonal grid path between the two landing cells.
    fn landing_path(&self, src: usize, dst: usize, layer: usize) -> GridPath {
        let (a, b) = (self.winner(src, layer), self.winner(dst, layer));
        let (mut x, mut y) = (a.gx, a.gy);
        let mut path = vec![(x, y, layer)];
        let toward = |v: usize, t: usize| if v < t { v + 1 } else { v - usize::from(v > t) };
        while (x, y) != (b.gx, b.gy) {
            (x, y) = (toward(x, b.gx), toward(y, b.gy));
            path.push((x, y, layer));
        }
        path
    }
}

#[test]
fn access_splice_occupancy_symmetric() {
    let mut f = fixture();
    let t = task(&f.board, 5, TaskGoal::Pad(21));
    let raw = f.landing_path(5, 21, 2);
    let path = splice_access(raw.clone(), &f.board, &t, &f.ports);
    let (first, last) = (raw[0], raw[raw.len() - 1]);
    assert_eq!(path[..2], [(first.0, first.1, 0), first]);
    assert_eq!(path[path.len() - 2..], [last, (last.0, last.1, 0)]);
    assert_eq!(path[1..path.len() - 1], raw);
    assert_eq!(splice_access(path.clone(), &f.board, &t, &f.ports), path);

    let col = f.grid.col_idx(first.0, first.1);
    let mut halo = HaloStampScratch::new(f.grid.total_cells(), f.grid.width * f.grid.height);
    let pi = profile_index(&f.grid, t.net_id);
    // A neighbour's overlapping path makes the baseline non-trivial.
    let other = splice_access(
        f.landing_path(6, 22, 2),
        &f.board,
        &task(&f.board, 6, TaskGoal::Pad(22)),
        &f.ports,
    );
    add_path_occ_halo(&mut f.grid, &mut halo, pi, &other);
    let baseline = (f.grid.occ_count.clone(), f.grid.via_occ_count.clone());
    let snapshot = |g: &RoutingGrid| (g.occ_count.clone(), g.via_occ_count.clone());

    add_path_occ_halo(&mut f.grid, &mut halo, pi, &path);
    assert_eq!(f.grid.via_occ_count[col], baseline.1[col] + 1);
    for l in 0..f.grid.layers {
        assert!(f.grid.occ_count[f.grid.cell_idx(first.0, first.1, l)] > 0);
    }
    remove_path_occ_halo(&mut f.grid, &mut halo, pi, &path);
    assert!(snapshot(&f.grid) == baseline);
    remove_path_occ_halo(&mut f.grid, &mut halo, pi, &other);
    assert!(f.grid.occ_count.iter().all(|&c| c == 0));
    assert!(f.grid.via_occ_count.iter().all(|&c| c == 0));
}

#[test]
fn access_at_matches_both_spliced_ends_only() {
    let f = fixture();
    let t = task(&f.board, 5, TaskGoal::Pad(21));
    let raw = f.landing_path(5, 21, 2);
    let mut path = splice_access(raw.clone(), &f.board, &t, &f.ports);
    let hit = |pad: usize, end: &[(usize, usize, usize)]| {
        access_at(&f.board.pads[pad], &f.ports[pad], end).map(|(a, n)| (a.geom.pad_id, n))
    };
    assert_eq!(hit(5, &path), Some((5, 1)));
    path.reverse();
    assert_eq!(hit(21, &path), Some((21, 1)));
    assert_eq!(hit(5, &path), None);
    assert_eq!(hit(5, &raw), None);
    assert_eq!(hit(5, &path[..1]), None);

    // Ends that are not access landings stay as they are.
    let on_pad = vec![(40, 40, 0), (41, 40, 0)];
    assert_eq!(
        splice_access(on_pad.clone(), &f.board, &t, &f.ports),
        on_pad
    );
    assert!(splice_access(vec![], &f.board, &t, &f.ports).is_empty());
}

#[test]
fn port_cost_is_legacy_for_plain_and_congestion_aware_for_access() {
    let mut f = fixture();
    let access = f.winner(5, 2).clone();
    let plain = TapPort {
        access: None,
        ..access.clone()
    };
    let base = (access.tap_dist_nm / 12_500) as u32;
    assert_eq!(port_cost(&f.grid, &access, 2.0), base);
    let col = f.grid.col_idx(access.gx, access.gy);
    f.grid.via_occ_count[col] = 3;
    assert_eq!(port_cost(&f.grid, &plain, 2.0), base);
    assert_eq!(port_cost(&f.grid, &access, 2.0), base * 7);
    assert_eq!(port_cost(&f.grid, &access, f32::MAX), u32::MAX);
}

#[test]
fn reservation_raises_history_around_assigned_sites_once() {
    let mut f = fixture();
    let p = f.winner(5, 2).clone();
    let one = vec![f.ports[5].clone()];
    let via = &p.access.as_ref().unwrap().geom.via;
    let (cx, cy) = f.grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
    let (col, cell) = (f.grid.col_idx(cx, cy), f.grid.cell_idx(cx, cy, 2));
    let before = (f.grid.via_hist_cost.clone(), f.grid.hist_cost.clone());
    reserve_sites(&mut f.grid, &one, 0);
    assert!(before == (f.grid.via_hist_cost.clone(), f.grid.hist_cost.clone()));
    reserve_sites(&mut f.grid, &one, 300);
    assert_eq!(f.grid.via_hist_cost[col], before.0[col] + 300);
    assert_eq!(f.grid.hist_cost[cell], before.1[cell] + 75);
    let raised = f
        .grid
        .via_hist_cost
        .iter()
        .zip(&before.0)
        .filter(|(a, b)| a > b);
    let pi = profile_index(&f.grid, via.net_id);
    assert_eq!(raised.count(), f.grid.profile_via_halo_stamps[pi].len());
    reserve_sites(&mut f.grid, &one, u32::MAX);
    assert_eq!(f.grid.via_hist_cost[col], u32::MAX);
}

#[test]
fn live_copper_kills_only_colliding_accesses() {
    let f = fixture();
    let t = task(&f.board, 5, TaskGoal::Pad(21));
    let mut sc = AStarScratch::new(f.grid.total_cells(), f.grid.width * f.grid.height);
    let mut drc = DrcEngine::new(&f.board);
    mark_dead_access(&f.grid, &mut drc, &t, &f.ports, &mut sc);
    assert!(sc.dead_access.is_empty());

    // A foreign track on layer 1 through the goal's site kills it on every layer.
    let p = f.winner(21, 2);
    let via = &p.access.as_ref().unwrap().geom.via;
    let at = (via.x_nm, via.y_nm);
    drc.add_segment(segment(1, 1, at, (at.0 + 100_000, at.1)));
    mark_dead_access(&f.grid, &mut drc, &t, &f.ports, &mut sc);
    for l in 1..4 {
        let w = f.winner(21, l);
        assert!(sc.dead_access.contains(&f.grid.cell_idx(w.gx, w.gy, l)));
    }
    let cell = |p: &TapPort| f.grid.cell_idx(p.gx, p.gy, p.layer);
    assert!(f.ports[21]
        .iter()
        .any(|p| !sc.dead_access.contains(&cell(p))));
    assert!(f.ports[5]
        .iter()
        .all(|p| !sc.dead_access.contains(&cell(p))));
}

#[test]
fn plane_drop_uses_cheapest_usable_access_inside_the_plane() {
    let mut f = fixture();
    let t = task(&f.board, 5, TaskGoal::PlaneDrop { layer_idx: 2 });
    assert_eq!(plane_drop_path(&f.grid, &t, &f.ports, |_| true), None);
    let plane = 2 * f.grid.width * f.grid.height;
    f.grid.plane_net[plane..plane + f.grid.width * f.grid.height].fill(t.net_id);
    let w = f.winner(5, 2);
    let path = plane_drop_path(&f.grid, &t, &f.ports, |_| true).unwrap();
    assert_eq!(path, [(w.gx, w.gy, 0), (w.gx, w.gy, 2)]);
    assert_eq!(splice_access(path.clone(), &f.board, &t, &f.ports), path);
    let other = plane_drop_path(&f.grid, &t, &f.ports, |p| (p.gx, p.gy) != (w.gx, w.gy));
    assert!(other.is_some_and(|o| o != path));
    assert_eq!(plane_drop_path(&f.grid, &t, &f.ports, |_| false), None);
}

/// Cheapest layer-2 path past `via` from one side of it to the other.
fn path_past(f: &Fixture, via: (i64, i64), t: &RouteTask, shield: &SiteShield) -> GridPath {
    let (cx, cy) = f.grid.nm_to_cell_clamped(via.0, via.1);
    let mut ports = vec![vec![]; f.board.pads.len()];
    ports[t.src_pad_id] = vec![TapPort::plain(cx - 12, cy, 2, 0)];
    ports[21] = vec![TapPort::plain(cx + 12, cy, 2, 0)];
    let mut sc = AStarScratch::new(f.grid.total_cells(), f.grid.width * f.grid.height);
    let (dgen, bgen) = (sc.next_dyn_gen(), sc.next_ban_gen());
    let opts = HardBlockedOpts {
        enable_crosstalk_halo: false,
        extra_starts: &[],
        remaining_vias: None,
    };
    astar_shielded(
        &f.board,
        &f.grid,
        t,
        &ports,
        &mut sc,
        &CompiledConstraints::empty(&f.board),
        dgen,
        bgen,
        10_000,
        4,
        5_000_000,
        0,
        None,
        0,
        None,
        opts,
        shield.active(),
    )
    .unwrap()
}

/// T33
#[test]
fn site_shield_diverts_foreign_nets_until_the_ball_commits() {
    let mut f = fixture();
    let site = f.winner(5, 2).access.clone().unwrap().geom.via.clone();
    let at = (site.x_nm, site.y_nm);
    let foreign = task(&f.board, 6, TaskGoal::Pad(21));
    let mut tasks = vec![task(&f.board, 5, TaskGoal::Pad(21))];
    let mut state = CopperState::default();
    state.committed.push(None);
    let pending =
        |cost| SiteShield::for_pending(&f.board, &f.grid, &f.ports, &tasks, &[None], cost);
    assert!(pending(0).active().is_none());
    let mut shield = pending(200);

    let grid = RoutingGrid::build(&f.board, 125_000);
    let gap = |path: &GridPath| {
        let dist = |&(x, y, _): &(usize, usize, usize)| {
            let (xn, yn) = grid.cell_to_nm(x, y);
            ((xn - at.0) as f64).hypot((yn - at.1) as f64)
        };
        path.iter().map(dist).fold(f64::INFINITY, f64::min)
    };
    let keep = (site.diameter_nm / 2 + 100_000 + WIDTH_NM / 2) as f64;
    assert!(gap(&path_past(&f, at, &foreign, &pending(0))) < keep);
    assert!(gap(&path_past(&f, at, &foreign, &shield)) >= keep);
    let own = path_past(&f, at, &task(&f.board, 5, TaskGoal::Pad(21)), &shield);
    assert!(gap(&own) < keep, "the owner may use its own site");

    let constraints = CompiledConstraints::empty(&f.board);
    let mut drc = DrcEngine::new(&f.board);
    let mut sc = AStarScratch::new(f.grid.total_cells(), f.grid.width * f.grid.height);
    let mut ctx = Ctx {
        board: &f.board,
        grid: &mut f.grid,
        drc: &mut drc,
        tasks: &mut tasks,
        tap_ports: &f.ports,
        cfg: &Default::default(),
        constraints: &constraints,
        scratch: &mut sc,
        via_cost: 80,
        p6_stats: &mut Default::default(),
    };
    let now = std::time::Instant::now();
    let (left, progress) = attempt_round(
        &mut ctx,
        &mut state,
        &mut shield,
        vec![0],
        0,
        4,
        0,
        0,
        99,
        99.0,
        now,
    );
    assert!(left.is_empty() && progress);
    assert!(shield.active().is_none(), "commit lifts the shield");
    assert!(gap(&path_past(&f, at, &foreign, &shield)) < keep);
}

#[test]
fn released_site_hands_shared_cells_to_pending_neighbours() {
    let f = fixture();
    let tasks: Vec<RouteTask> = (0..16)
        .map(|b| task(&f.board, b, TaskGoal::Pad(16 + b)))
        .collect();
    let shield_of =
        |tasks: &[RouteTask]| SiteShield::for_pending(&f.board, &f.grid, &f.ports, tasks, &[], 7);
    let mut shield = shield_of(&tasks);
    for t in &tasks[..8] {
        shield.release_task(t);
    }
    let fresh = shield_of(&tasks[8..]);
    for col in 0..f.grid.width * f.grid.height {
        assert_eq!(shield.wire_cost(col, 0), fresh.wire_cost(col, 0));
        assert_eq!(shield.via_cost(col, 0), fresh.via_cost(col, 0));
    }
}
