use super::Axis;
use super::Channel;
use super::ChannelGraph;
use grid_core::package::ArrayKind;
use grid_core::package::PadArray;
use grid_core::BoardIR;
use grid_core::PadIR;
use grid_core::ViaIR;
use std::collections::HashMap;

/// Track and via rules shared by most nets of the array.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct LaneRule {
    width: i64,
    clr: i64,
    hole_clr: i64,
    /// Distance a lane centre keeps from the array's own via sites.
    site_keep: i64,
}

impl LaneRule {
    fn new(width: i64, clr: i64, hole_clr: i64) -> Self {
        Self {
            width,
            clr,
            hole_clr,
            site_keep: 0,
        }
    }

    fn of_array(board: &BoardIR, arr: &PadArray) -> Self {
        let mut votes: HashMap<Self, usize> = HashMap::new();
        for net_id in arr.pad_ids.iter().map(|&id| board.pads[id].net_id) {
            if net_id == 0 {
                continue;
            }
            let net = board.net(net_id);
            let clr = board.pair_clearance_nm(net_id, net_id);
            let mut rule = Self::new(net.width_nm, clr, board.hole_clearance_for_net(net_id));
            let last = board.via_defs.len().saturating_sub(1);
            if let Some(def) = board.via_defs.get(net.via_def_idx.min(last)) {
                rule.site_keep = rule.keep_from(def.diameter_nm, def.drill_nm);
            }
            *votes.entry(rule).or_default() += 1;
        }
        let common = votes.into_iter().max_by_key(|&(rule, n)| (n, rule));
        let r = &board.rules;
        let fallback = Self::new(
            r.default_track_width_nm,
            r.min_clearance_nm,
            r.min_hole_clearance_nm,
        );
        common.map_or(fallback, |(rule, _)| rule)
    }

    /// Distance a lane centre keeps from the centre of a via.
    fn keep_from(&self, diameter_nm: i64, drill_nm: i64) -> i64 {
        (diameter_nm / 2 + self.clr).max(drill_nm / 2 + self.hole_clr) + self.width / 2
    }

    fn lanes_in(&self, (lo, hi): (i64, i64)) -> i64 {
        if hi < lo {
            0
        } else {
            (hi - lo) / (self.width + self.clr).max(1) + 1
        }
    }
}

/// Static copper on one layer: extent, and the margin a lane centre keeps from it.
struct Obstacle {
    lo: (i64, i64),
    hi: (i64, i64),
    keep: i64,
}

fn pad_obstacle(pad: &PadIR, rule: &LaneRule, pad_to_track_clr_nm: i64) -> Obstacle {
    let (s, c) = pad.angle_deg.to_radians().sin_cos();
    let (hx, hy) = (pad.hx_nm as f64, pad.hy_nm as f64);
    let ex = ((hx * c).abs() + (hy * s).abs()).ceil() as i64;
    let ey = ((hx * s).abs() + (hy * c).abs()).ceil() as i64;
    Obstacle {
        lo: (pad.x_nm - ex, pad.y_nm - ey),
        hi: (pad.x_nm + ex, pad.y_nm + ey),
        keep: rule
            .clr
            .max(pad.local_clearance_nm)
            .max(pad_to_track_clr_nm)
            + rule.width / 2,
    }
}

fn layer_obstacles(
    board: &BoardIR,
    layer: usize,
    vias: &[ViaIR],
    rule: &LaneRule,
) -> Vec<Obstacle> {
    let pad_clr = board.rules.type_rules.pad_to_track_clearance_nm;
    let mut out: Vec<Obstacle> = board
        .pads
        .iter()
        .filter(|p| p.layer_mask & (1u64 << layer) != 0)
        .map(|p| pad_obstacle(p, rule, pad_clr))
        .collect();
    let segs = board.fixed_segments.iter().filter(|s| s.layer_idx == layer);
    out.extend(segs.map(|s| Obstacle {
        lo: (s.ax_nm.min(s.bx_nm), s.ay_nm.min(s.by_nm)),
        hi: (s.ax_nm.max(s.bx_nm), s.ay_nm.max(s.by_nm)),
        keep: s.width_nm / 2 + rule.clr + rule.width / 2,
    }));
    out.extend(board.fixed_vias.iter().chain(vias).map(|v| Obstacle {
        lo: (v.x_nm, v.y_nm),
        hi: (v.x_nm, v.y_nm),
        keep: rule.keep_from(v.diameter_nm, v.drill_nm),
    }));
    out
}

/// Obstacle grown by its margin, as seen from a channel.
struct Block {
    along: (i64, i64),
    across: (i64, i64),
}

fn blocks_in(axis: Axis, corridor: (i64, i64), obs: &[Obstacle]) -> Vec<Block> {
    obs.iter()
        .map(|o| (axis.split(o.lo), axis.split(o.hi), o.keep))
        .map(|(lo, hi, keep)| Block {
            along: (lo.0 - keep, hi.0 + keep),
            across: (lo.1 - keep, hi.1 + keep),
        })
        .filter(|b| b.across.1 > corridor.0 && b.across.0 < corridor.1)
        .collect()
}

/// Widest part of `corridor` left once every blocked interval is taken out.
fn widest_free(corridor: (i64, i64), mut blocked: Vec<(i64, i64)>) -> (i64, i64) {
    blocked.sort_unstable();
    let mut best = (0, -1);
    let mut lo = corridor.0;
    blocked.push((corridor.1, corridor.1));
    for (b_lo, b_hi) in blocked {
        let free = (lo, b_lo.min(corridor.1));
        if free.1 - free.0 > best.1 - best.0 {
            best = free;
        }
        lo = lo.max(b_hi);
    }
    best
}

/// Capacity and centre of the corridor `(lo, hi)` across `axis` at its typical
/// cross-section, one per pitch along `span`. A single jogged via or stray track
/// blocks the few lanes that meet it, not the whole channel.
fn typical_section(
    rule: &LaneRule,
    corridor: (i64, i64),
    span: (i64, i64),
    pitch: i64,
    blocks: &[Block],
) -> (i64, i64) {
    let mut sections: Vec<(i64, i64)> = (0..(span.1 - span.0) / pitch)
        .map(|k| (span.0 + k * pitch, span.0 + (k + 1) * pitch))
        .map(|(lo, hi)| {
            let hits = blocks.iter().filter(|b| b.along.1 > lo && b.along.0 < hi);
            let free = widest_free(corridor, hits.map(|b| b.across).collect());
            (rule.lanes_in(free), (free.0 + free.1) / 2)
        })
        .collect();
    sections.sort_unstable();
    let mid = sections.len().saturating_sub(1) / 2;
    let empty = (0, (corridor.0 + corridor.1) / 2);
    sections
        .get(mid)
        .filter(|s| s.0 > 0)
        .copied()
        .unwrap_or(empty)
}

/// Lane capacity of every via-row and via-column channel of an area array, on
/// every layer. `vias` are the escape vias of the array; the ideal sites between
/// the balls bound a channel even where a via is missing. Perimeter arrays have
/// no via rows and get no channels.
pub(crate) fn build_channels(board: &BoardIR, arr: &PadArray, vias: &[ViaIR]) -> ChannelGraph {
    let (px, py) = arr.pitch_nm;
    let (ox, oy) = arr.origin_nm;
    let nx = 1 + arr.cells.iter().map(|c| c.0).max().unwrap_or(0).max(0);
    let ny = 1 + arr.cells.iter().map(|c| c.1).max().unwrap_or(0).max(0);
    let rule = LaneRule::of_array(board, arr);
    let mut g = ChannelGraph {
        channels: Vec::new(),
        bounds_nm: (
            ox - px,
            oy - py,
            ox + i64::from(nx) * px,
            oy + i64::from(ny) * py,
        ),
        pitch_nm: arr.pitch_nm,
        lane_pitch_nm: rule.width + rule.clr,
    };
    if arr.kind != ArrayKind::Area || px <= 0 || py <= 0 {
        return g;
    }
    let obstacles: Vec<Vec<Obstacle>> = (0..board.num_layers())
        .map(|l| layer_obstacles(board, l, vias, &rule))
        .collect();
    for (axis, rows) in [(Axis::H, ny), (Axis::V, nx)] {
        let (along_pitch, pitch) = axis.split(g.pitch_nm);
        let (along0, across0) = axis.split(arr.origin_nm);
        let count = axis.split((i64::from(nx), i64::from(ny))).0;
        // Sections span one ball each; the margin around the array holds no channel.
        let start = along0 - along_pitch / 2;
        let span = (start, start + count * along_pitch);
        for row in 0..i64::from(rows) {
            let ball_row = across0 + row * pitch;
            let half = pitch / 2 - rule.site_keep;
            let corridor = (ball_row - half, ball_row + half);
            for (layer, obs) in obstacles.iter().enumerate() {
                let blocks = blocks_in(axis, corridor, obs);
                let (cap, centre) = typical_section(&rule, corridor, span, along_pitch, &blocks);
                if let Ok(line) = i32::try_from(centre) {
                    g.channels.push(Channel {
                        axis,
                        line,
                        layer,
                        cap: u8::try_from(cap).unwrap_or(u8::MAX),
                        used: 0,
                    });
                }
            }
        }
    }
    g
}
