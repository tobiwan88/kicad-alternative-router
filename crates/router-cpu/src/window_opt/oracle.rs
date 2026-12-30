use crate::geometry::connectivity::net_pad_components;
use crate::post::{compute_thermal_and_split_risk, is_via_in_smd_pad};
use drc_check::DrcEngine;
use grid_core::geom::point_in_polygon;
use grid_core::{BoardIR, CompiledConstraints, NetId, SegmentIR, ViaIR};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct OracleScore {
    pub hard_drc: usize,
    pub open_components: usize,
    pub thermal_spoke_risk: usize,
    pub inner_plane_cuts_um: u64,
    pub small_smd_vip: usize,
    pub acute_corners: usize,
    pub signal_vias: usize,
    pub total_wl_um: u64,
}

impl OracleScore {
    pub fn is_strictly_better(&self, other: &Self) -> bool {
        self < other
    }

    pub fn accepts(&self, best: &Self, forbid_new_smd_vip: bool) -> bool {
        (!forbid_new_smd_vip || self.small_smd_vip <= best.small_smd_vip)
            && self.is_strictly_better(best)
    }
}

fn seg_len_um(s: &SegmentIR) -> u64 {
    (((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64) / 1_000.0) as u64
}

fn inner_plane_cuts_um(board: &BoardIR, segs: &[SegmentIR]) -> u64 {
    let mut total = 0u64;
    for p in &board.planes {
        if !p.is_inner {
            continue;
        }
        for s in segs {
            if s.layer_idx != p.layer_idx || s.net_id == p.net_id {
                continue;
            }
            let mx = (s.ax_nm + s.bx_nm) / 2;
            let my = (s.ay_nm + s.by_nm) / 2;
            if mx >= p.bbox_nm.0
                && mx <= p.bbox_nm.2
                && my >= p.bbox_nm.1
                && my <= p.bbox_nm.3
                && point_in_polygon(mx, my, &p.polygon_nm)
            {
                total += seg_len_um(s);
            }
        }
    }
    total
}

type EndKey = (NetId, usize, i64, i64);

fn acute_corners(segs: &[SegmentIR]) -> usize {
    let mut ends: HashMap<EndKey, Vec<(i64, i64)>> = HashMap::new();
    for s in segs {
        ends.entry((s.net_id, s.layer_idx, s.ax_nm, s.ay_nm))
            .or_default()
            .push((s.bx_nm, s.by_nm));
        ends.entry((s.net_id, s.layer_idx, s.bx_nm, s.by_nm))
            .or_default()
            .push((s.ax_nm, s.ay_nm));
    }
    let mut count = 0usize;
    for ((_, _, x, y), nb) in &ends {
        let mut uniq: Vec<(i64, i64)> = nb.clone();
        uniq.sort_unstable();
        uniq.dedup();
        if uniq.len() != 2 {
            continue;
        }
        let (v1, v2) = (
            (uniq[0].0 - *x, uniq[0].1 - *y),
            (uniq[1].0 - *x, uniq[1].1 - *y),
        );
        let l1 = (v1.0 as f64).hypot(v1.1 as f64);
        let l2 = (v2.0 as f64).hypot(v2.1 as f64);
        if l1 <= 0.0 || l2 <= 0.0 {
            continue;
        }
        let cos = ((v1.0 * v2.0 + v1.1 * v2.1) as f64 / (l1 * l2)).clamp(-1.0, 1.0);
        if cos.acos().to_degrees() < 85.0 {
            count += 1;
        }
    }
    count
}

pub fn evaluate_board_oracle(
    board: &BoardIR,
    drc: &mut DrcEngine,
    _constraints: &CompiledConstraints,
) -> OracleScore {
    let hard_drc = drc.check_all().len();
    let segs: Vec<SegmentIR> = drc.segs.iter().flatten().cloned().collect();
    let vias: Vec<ViaIR> = drc.vias.iter().flatten().cloned().collect();
    let mut open_components = 0usize;
    for net in &board.nets {
        let comps = net_pad_components(board, drc, net.id);
        open_components += comps.len().saturating_sub(1);
    }
    let mut score = local_score(board, &segs, &vias, open_components);
    score.hard_drc = hard_drc;
    score.thermal_spoke_risk = compute_thermal_and_split_risk(board, &segs, &vias);
    score
}
fn local_score(
    board: &BoardIR,
    segs: &[SegmentIR],
    vias: &[ViaIR],
    open_components: usize,
) -> OracleScore {
    let signal_vias = vias
        .iter()
        .filter(|v| {
            v.net_id != 0
                && (v.net_id as usize) <= board.nets.len()
                && !matches!(
                    grid_core::net_tag(&board.nets[(v.net_id - 1) as usize].name),
                    "ground" | "power"
                )
        })
        .count();
    OracleScore {
        hard_drc: 0,
        open_components,
        thermal_spoke_risk: 0,
        inner_plane_cuts_um: inner_plane_cuts_um(board, segs),
        small_smd_vip: vias
            .iter()
            .filter(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
            .count(),
        acute_corners: acute_corners(segs),
        signal_vias,
        total_wl_um: segs.iter().map(seg_len_um).sum(),
    }
}

use crate::geometry::connectivity::{ContactMode, NetPartition};
use std::{cell::RefCell, collections::HashSet};

struct NetScore {
    exact: NetPartition,
    score: OracleScore,
}
impl NetScore {
    fn new(board: &BoardIR, drc: &DrcEngine, id: NetId) -> Self {
        let segs: Vec<_> = drc
            .segs
            .iter()
            .flatten()
            .filter(|s| s.net_id == id)
            .cloned()
            .collect();
        let vias: Vec<_> = drc
            .vias
            .iter()
            .flatten()
            .filter(|v| v.net_id == id)
            .cloned()
            .collect();
        // Keep the public oracle's connectivity metric independent of the exact safety gate.
        let open = net_pad_components(board, drc, id).len().saturating_sub(1);
        Self {
            exact: NetPartition::of(board, drc, id, ContactMode::Exact),
            score: local_score(board, &segs, &vias, open),
        }
    }
}

pub(crate) struct WindowOracle {
    nets: RefCell<HashMap<NetId, NetScore>>,
    forbid_new_smd_vip: bool,
}
impl WindowOracle {
    #[cfg(test)]
    pub fn new(board: &BoardIR, drc: &DrcEngine) -> Self {
        Self::new_with(board, drc, false)
    }

    pub fn new_with(board: &BoardIR, drc: &DrcEngine, forbid_new_smd_vip: bool) -> Self {
        Self {
            nets: RefCell::new(
                board
                    .nets
                    .iter()
                    .map(|n| (n.id, NetScore::new(board, drc, n.id)))
                    .collect(),
            ),
            forbid_new_smd_vip,
        }
    }

    pub fn accept(
        &self,
        board: &BoardIR,
        drc: &mut DrcEngine,
        touched: HashSet<NetId>,
        hot: Option<NetId>,
        best: &mut OracleScore,
    ) -> bool {
        let mut cache = self.nets.borrow_mut();
        let mut score = *best;
        let mut updates = Vec::new();
        for id in touched {
            let Some(old) = cache.get(&id) else {
                return false;
            };
            let new = NetScore::new(board, drc, id);
            let bad = if Some(id) == hot {
                !new.exact.preserves(&old.exact) || new.exact.len() >= old.exact.len()
            } else if hot.is_some() {
                new.exact != old.exact
            } else {
                !new.exact.preserves(&old.exact) || new.exact.len() > old.exact.len()
            };
            if bad {
                return false;
            }
            macro_rules! replace {
                ($($field:ident),*) => {
                    $(score.$field = score.$field - old.score.$field + new.score.$field;)*
                };
            }
            replace!(
                open_components,
                inner_plane_cuts_um,
                small_smd_vip,
                acute_corners,
                signal_vias,
                total_wl_um
            );
            updates.push((id, new));
        }
        // Thermal spokes and DRC depend on interactions between different nets.
        score.hard_drc = drc.check_all().len();
        let segs: Vec<_> = drc.segs.iter().flatten().cloned().collect();
        let vias: Vec<_> = drc.vias.iter().flatten().cloned().collect();
        score.thermal_spoke_risk = compute_thermal_and_split_risk(board, &segs, &vias);
        #[cfg(test)]
        assert_eq!(
            score,
            evaluate_board_oracle(board, drc, &CompiledConstraints::empty(board))
        );
        if !score.accepts(best, self.forbid_new_smd_vip) {
            return false;
        }
        cache.extend(updates);
        *best = score;
        true
    }
}
