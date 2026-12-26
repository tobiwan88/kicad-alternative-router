use super::access::pad_on_layer;
use super::AugmentCtx;
use super::Candidate;
use crate::capacity::build_channels;
use crate::capacity::Axis;
use crate::capacity::ChannelGraph;
use grid_core::package::PadArray;
use grid_core::PadIR;
use grid_core::ViaIR;
use std::cmp::Reverse;
use std::collections::BTreeMap;

/// States kept per ball; only boards with many layers reach it.
const BEAM: usize = 512;
/// Dominates every layer preference, so lanes are filled before balls go without.
const UNPLANNED_COST: u32 = 100_000;

/// Departure layers per array slot, best first.
#[derive(Debug, Clone, Default)]
pub(crate) struct LayerPlan {
    pub(crate) ranked: Vec<Vec<usize>>,
}

/// Balls that leave the array through the same end of the same channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct EscapeLine {
    axis: Axis,
    row: i32,
    high_end: bool,
}

struct Node {
    used: Vec<u8>,
    cost: u32,
    parent: usize,
    /// Index into the line's layers.
    pick: Option<usize>,
}

/// Rings between a ball and its nearest array edge, and the line it leaves by.
pub(super) fn nearest_exit(arr: &PadArray, slot: usize) -> (i32, i32, Axis, bool) {
    let (cx, cy) = arr.cells[slot];
    let mx = arr.cells.iter().map(|c| c.0).max().unwrap_or(0);
    let my = arr.cells.iter().map(|c| c.1).max().unwrap_or(0);
    [
        (cx, cy, Axis::H, false),
        (mx - cx, cy, Axis::H, true),
        (cy, cx, Axis::V, false),
        (my - cy, cx, Axis::V, true),
    ]
    .into_iter()
    .min_by_key(|e| e.0)
    .unwrap_or((0, 0, Axis::H, false))
}

fn layers_of(mask: u64) -> impl Iterator<Item = usize> {
    (0..64).filter(move |l| mask & (1u64 << l) != 0)
}

/// Picks a layer for each ball of a line, outermost first. `masks` holds the
/// layers each ball may use and `caps` the free lanes of each of `layers`.
/// Returns the picks and the lanes used per layer.
fn plan_line(masks: &[u64], layers: &[usize], caps: &[u8]) -> (Vec<Option<usize>>, Vec<u8>) {
    let mut steps = vec![vec![Node {
        used: vec![0; layers.len()],
        cost: 0,
        parent: 0,
        pick: None,
    }]];
    for (i, mask) in masks.iter().enumerate() {
        // Outer balls weigh more, which leaves the deeper layers to inner balls.
        let weight = (masks.len() - i) as u32;
        let mut next: BTreeMap<Vec<u8>, Node> = BTreeMap::new();
        for (parent, node) in steps[i].iter().enumerate() {
            let legal = (0..layers.len())
                .filter(|&k| mask & (1u64 << layers[k]) != 0 && node.used[k] < caps[k]);
            for pick in legal.map(Some).chain([None]) {
                let mut used = node.used.clone();
                let step = match pick {
                    Some(k) => {
                        used[k] += 1;
                        k as u32 * weight
                    }
                    None => UNPLANNED_COST,
                };
                let cost = node.cost.saturating_add(step);
                if next.get(&used).is_none_or(|n| cost < n.cost) {
                    let node = Node {
                        used: used.clone(),
                        cost,
                        parent,
                        pick,
                    };
                    next.insert(used, node);
                }
            }
        }
        let mut nodes: Vec<Node> = next.into_values().collect();
        nodes.sort_by_key(|n| n.cost);
        nodes.truncate(BEAM);
        steps.push(nodes);
    }
    // Nodes are sorted by cost, so the first one of the last step is the optimum.
    let used = steps[masks.len()][0].used.clone();
    let mut picks = vec![None; masks.len()];
    let mut at = 0;
    for i in (0..masks.len()).rev() {
        let node = &steps[i + 1][at];
        (picks[i], at) = (node.pick, node.parent);
    }
    (picks, used)
}

/// Ranks up to `k` departure layers for every slot of `arr`. `allowed` holds the
/// layer mask of each slot; an empty mask takes no lane. Balls are planned per
/// escape line so that no channel end carries more than `Channel::cap` tracks.
pub(crate) fn plan_layers(
    g: &mut ChannelGraph,
    arr: &PadArray,
    allowed: &[u64],
    k: usize,
) -> LayerPlan {
    let mut lines: BTreeMap<EscapeLine, Vec<(i32, usize)>> = BTreeMap::new();
    for slot in 0..arr.cells.len() {
        let (ring, row, axis, high_end) = nearest_exit(arr, slot);
        let line = EscapeLine {
            axis,
            row,
            high_end,
        };
        lines.entry(line).or_default().push((ring, slot));
    }
    let mut ranked = vec![Vec::new(); arr.cells.len()];
    for (line, mut balls) in lines {
        balls.retain(|&(_, slot)| allowed[slot] != 0);
        balls.sort_unstable();
        let masks: Vec<u64> = balls.iter().map(|&(_, slot)| allowed[slot]).collect();
        let layers: Vec<usize> = layers_of(masks.iter().fold(0, |a, m| a | m)).collect();
        let across =
            line.axis.split(arr.origin_nm).1 + i64::from(line.row) * g.row_pitch(line.axis);
        let channels: Vec<Option<usize>> = layers
            .iter()
            .map(|&l| g.nearest(line.axis, across, l))
            .collect();
        let caps: Vec<u8> = channels
            .iter()
            .map(|c| c.map_or(0, |c| g.channels[c].cap))
            .collect();
        let (picks, used) = plan_line(&masks, &layers, &caps);
        for (&c, &n) in channels.iter().zip(&used) {
            if let Some(c) = c {
                g.channels[c].used = g.channels[c].used.max(n);
            }
        }
        for ((&(_, slot), &mask), &pick) in balls.iter().zip(&masks).zip(&picks) {
            let mut order: Vec<usize> = (0..layers.len())
                .filter(|&i| mask & (1u64 << layers[i]) != 0)
                .collect();
            order.sort_by_key(|&i| (Some(i) != pick, Reverse(caps[i] - used[i]), i));
            ranked[slot] = order.into_iter().take(k).map(|i| layers[i]).collect();
        }
    }
    LayerPlan { ranked }
}

/// Layers on which `via` can leave the pad. Layers that mostly are another net's
/// plane only count where a stackup has no better inner layer.
fn routing_layers(ctx: &AugmentCtx<'_>, via: &ViaIR, pad: &PadIR) -> u64 {
    let usable =
        (0..ctx.grid.layers).filter(|&l| !pad_on_layer(pad, l) && ctx.layer_usable(via, l));
    let (mut all, mut open) = (0u64, 0u64);
    for l in usable {
        all |= 1 << l;
        let plane = ctx.board.dominant_inner_plane_net[l];
        if plane.is_none_or(|net| net == via.net_id) {
            open |= 1 << l;
        }
    }
    let outer = 1u64 | 1 << (ctx.grid.layers - 1);
    if open & !outer != 0 {
        open
    } else {
        all
    }
}

/// Departure layers of every array slot, slots numbered across all arrays.
pub(super) struct EscapePlan<'a> {
    arrays: Vec<(&'a PadArray, ChannelGraph)>,
    layers: Vec<Vec<usize>>,
}

impl<'a> EscapePlan<'a> {
    pub(super) fn build(
        ctx: &AugmentCtx<'_>,
        arrays: &'a [PadArray],
        slots: &[&PadIR],
        cands: &[Vec<Candidate>],
        winners: &[Option<usize>],
    ) -> Self {
        let all: Vec<usize> = (0..ctx.grid.layers).collect();
        if ctx.cfg.depart_layers == 0 && !ctx.cfg.lanes {
            return Self {
                arrays: Vec::new(),
                layers: vec![all; slots.len()],
            };
        }
        let mut out = Self {
            arrays: Vec::new(),
            layers: Vec::with_capacity(slots.len()),
        };
        for arr in arrays {
            let base = out.layers.len();
            let vias: Vec<Option<&ViaIR>> = (base..base + arr.pad_ids.len())
                .map(|s| cands[s].get(winners[s].unwrap_or(0)).map(|c| &c.geom.via))
                .collect();
            let sites: Vec<ViaIR> = (0..arr.pad_ids.len())
                .filter_map(|s| winners[base + s].and(vias[s]).cloned())
                .collect();
            let mut graph = build_channels(ctx.board, arr, &sites);
            let goal_planes: Vec<Option<usize>> = vias
                .iter()
                .map(|v| v.and_then(|v| ctx.goal_plane(v)))
                .collect();
            // Balls that drop into a plane need no lane.
            let allowed: Vec<u64> = (vias.iter().zip(&goal_planes).enumerate())
                .map(|(s, (via, plane))| match (via, plane) {
                    (Some(via), None) => routing_layers(ctx, via, slots[base + s]),
                    _ => 0,
                })
                .collect();
            // Rank every layer: a planned one may turn out to have no landing cell.
            let plan = plan_layers(&mut graph, arr, &allowed, all.len());
            for (plane, ranked) in goal_planes.into_iter().zip(plan.ranked) {
                let mut order: Vec<usize> = plane.into_iter().chain(ranked).collect();
                let left: Vec<usize> = (all.iter().copied())
                    .filter(|l| !order.contains(l))
                    .collect();
                order.extend(left);
                out.layers.push(order);
            }
            out.arrays.push((arr, graph));
        }
        out
    }

    pub(super) fn layers(&self, slot: usize) -> &[usize] {
        &self.layers[slot]
    }

    /// Each array with its channels and the number of its first slot.
    pub(super) fn arrays(&self) -> impl Iterator<Item = (&PadArray, &ChannelGraph, usize)> {
        self.arrays.iter().scan(0, |next, (arr, graph)| {
            let base = *next;
            *next += arr.pad_ids.len();
            Some((*arr, graph, base))
        })
    }
}
