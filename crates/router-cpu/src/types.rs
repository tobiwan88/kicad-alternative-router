use crate::escape::AccessPort;
use grid_core::NetId;
use grid_core::RoutingGrid;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::collections::HashMap;
use std::collections::HashSet;
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TapShape {
    Direct,
    Clamped,
    Axial,
}

#[derive(Debug, Clone)]
pub(crate) struct TapPort {
    pub(crate) gx: usize,
    pub(crate) gy: usize,
    pub(crate) layer: usize,
    pub(crate) tap_dist_nm: i64,
    pub(crate) access: Option<Arc<AccessPort>>,
    pub(crate) shape: TapShape,
}

impl TapPort {
    pub(crate) fn plain(gx: usize, gy: usize, layer: usize, tap_dist_nm: i64) -> Self {
        Self {
            gx,
            gy,
            layer,
            tap_dist_nm,
            access: None,
            shape: TapShape::Direct,
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) enum TaskGoal {
    Pad(usize),
    PlaneDrop { layer_idx: usize },
}

#[derive(Debug, Clone)]
pub(crate) struct RouteTask {
    pub(crate) id: usize,
    pub(crate) net_id: NetId,
    pub(crate) class_id: usize,
    pub(crate) width_nm: i64,
    pub(crate) via_dia_nm: i64,
    pub(crate) via_drill_nm: i64,
    pub(crate) via_def_idx: usize,
    pub(crate) src_pad_id: usize,
    pub(crate) goal: TaskGoal,
    pub(crate) est_dist_nm: i64,
    pub(crate) bbox_nm: (i64, i64, i64, i64),
}

pub(crate) type GridPath = Vec<(usize, usize, usize)>;

#[derive(Debug, Clone)]
pub(crate) struct CommittedTask {
    pub(crate) seg_ids: Vec<usize>,
    pub(crate) via_ids: Vec<usize>,
    pub(crate) grid_path: GridPath,
}

#[derive(Copy, Clone, Eq, PartialEq)]
pub(crate) struct HeapEntry {
    pub(crate) f: u32,
    pub(crate) g: u32,
    pub(crate) idx: usize,
    pub(crate) dir: u8,
}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub(crate) struct AStarScratch {
    pub(crate) g_score: Vec<u32>,
    pub(crate) parent: Vec<u32>,
    pub(crate) seen_gen: Vec<u32>,
    pub(crate) closed_gen: Vec<u32>,
    pub(crate) gen: u32,
    pub(crate) heap: BinaryHeap<HeapEntry>,
    pub(crate) exact_stamps: bool,
    pub(crate) strict_boundary: bool,
    pub(crate) release_start: bool,
    pub(crate) dyn_stamp: Vec<u32>,
    pub(crate) dyn_via_stamp: Vec<u32>,
    pub(crate) dyn_gen: u32,
    pub(crate) goal_stamp: Vec<u32>,
    pub(crate) goal_gen: u32,
    pub(crate) ban_stamp: Vec<u32>,
    pub(crate) ban_via_stamp: Vec<u32>,
    pub(crate) ban_gen: u32,
    /// Extra goal cells stamped by `astar_hard_blocked` in addition to tap ports
    /// (Steiner same-net goal tapping / connectivity rescue). Cleared by callers.
    pub(crate) steiner_goals: Vec<usize>,
    /// Pad ids whose tap ports / connected copper form the goal component in
    /// `final_connectivity_rescue` (component B). Empty for ordinary tasks,
    /// where the goal component is just the destination pad. Cleared by callers.
    pub(crate) steiner_goal_pads: Vec<usize>,
    pub(crate) dead_access: HashSet<usize>,
    pub(crate) goal_extra: HashMap<usize, u32>,
}

impl AStarScratch {
    pub(crate) fn new(total_cells: usize, plane_cells: usize) -> Self {
        Self {
            g_score: vec![u32::MAX; total_cells],
            parent: vec![u32::MAX; total_cells],
            seen_gen: vec![0; total_cells],
            closed_gen: vec![0; total_cells],
            gen: 0,
            heap: BinaryHeap::with_capacity(4096),
            exact_stamps: false,
            strict_boundary: false,
            release_start: false,
            dyn_stamp: vec![0; total_cells],
            dyn_via_stamp: vec![0; plane_cells],
            dyn_gen: 0,
            goal_stamp: vec![0; total_cells],
            goal_gen: 0,
            ban_stamp: vec![0; total_cells],
            ban_via_stamp: vec![0; plane_cells],
            ban_gen: 0,
            steiner_goals: Vec::new(),
            steiner_goal_pads: Vec::new(),
            dead_access: HashSet::new(),
            goal_extra: HashMap::new(),
        }
    }

    pub(crate) fn next_gen(&mut self) -> u32 {
        self.gen = self.gen.wrapping_add(1).max(1);
        if self.gen == 1 {
            self.seen_gen.fill(0);
            self.closed_gen.fill(0);
        }
        self.heap.clear();
        self.gen
    }

    pub(crate) fn next_goal_gen(&mut self) -> u32 {
        self.goal_gen = self.goal_gen.wrapping_add(1).max(1);
        if self.goal_gen == 1 {
            self.goal_stamp.fill(0);
        }
        self.goal_gen
    }

    pub(crate) fn next_dyn_gen(&mut self) -> u32 {
        self.dyn_gen = self.dyn_gen.wrapping_add(1).max(1);
        if self.dyn_gen == 1 {
            self.dyn_stamp.fill(0);
            self.dyn_via_stamp.fill(0);
        }
        self.dyn_gen
    }

    pub(crate) fn next_ban_gen(&mut self) -> u32 {
        self.ban_gen = self.ban_gen.wrapping_add(1).max(1);
        if self.ban_gen == 1 {
            self.ban_stamp.fill(0);
            self.ban_via_stamp.fill(0);
        }
        self.ban_gen
    }
}

/// Epoch-stamped dedup scratch for clearance-true PathFinder halo occupancy.
pub(crate) struct HaloStampScratch {
    pub(crate) wire_seen: Vec<u32>,
    pub(crate) via_seen: Vec<u32>,
    pub(crate) gen: u32,
}

impl HaloStampScratch {
    pub(crate) fn new(total_cells: usize, plane_cells: usize) -> Self {
        Self {
            wire_seen: vec![0; total_cells],
            via_seen: vec![0; plane_cells],
            gen: 0,
        }
    }
    pub(crate) fn next_gen(&mut self) -> u32 {
        if self.gen == u32::MAX {
            self.wire_seen.fill(0);
            self.via_seen.fill(0);
            self.gen = 0;
        }
        self.gen += 1;
        self.gen
    }
}

#[inline]
pub(crate) fn profile_index(grid: &RoutingGrid, net_id: NetId) -> usize {
    if grid.net_to_profile.is_empty() || net_id == 0 {
        0
    } else {
        grid.net_to_profile[(net_id as usize - 1).min(grid.net_to_profile.len() - 1)]
    }
}

thread_local! {
    static TLS_SCRATCH: RefCell<Option<(usize, usize, AStarScratch)>> = const { RefCell::new(None) };
}

pub(crate) fn with_tls_scratch<R>(
    total_cells: usize,
    plane_cells: usize,
    f: impl FnOnce(&mut AStarScratch) -> R,
) -> R {
    TLS_SCRATCH.with(|cell| {
        let mut guard = cell.borrow_mut();
        let need_new = match guard.as_ref() {
            Some((tc, pc, _)) => *tc != total_cells || *pc != plane_cells,
            None => true,
        };
        if need_new {
            *guard = Some((
                total_cells,
                plane_cells,
                AStarScratch::new(total_cells, plane_cells),
            ));
        }
        let (_, _, scratch) = guard.as_mut().unwrap();
        f(scratch)
    })
}

pub(crate) struct Dsu {
    pub(crate) parent: Vec<usize>,
}

impl Dsu {
    pub(crate) fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }
    pub(crate) fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }
    pub(crate) fn union(&mut self, a: usize, b: usize) -> bool {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return false;
        }
        self.parent[rb] = ra;
        true
    }
}
