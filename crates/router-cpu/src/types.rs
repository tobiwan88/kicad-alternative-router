mod astar;
use crate::escape::AccessPort;
pub(crate) use astar::{with_tls_scratch, AStarScratch};
use grid_core::NetId;
use grid_core::RoutingGrid;
use std::cmp::Ordering;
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
