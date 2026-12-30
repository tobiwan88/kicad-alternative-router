use super::mask::AvoidZone;
use crate::{
    geometry::connectivity::NetPartition,
    types::{RouteTask, TaskGoal},
};
use grid_core::{BoardIR, NetId};
use std::collections::{BTreeMap, HashMap};

pub(super) struct TargetDiag {
    pub dir: String,
    pub seeds: usize,
    pub trials: usize,
    pub t_max_v: usize,
    counts: BTreeMap<String, usize>,
}

impl TargetDiag {
    pub(super) fn new(dir: String, seeds: usize) -> Self {
        Self {
            dir,
            seeds,
            trials: 0,
            t_max_v: 0,
            counts: BTreeMap::new(),
        }
    }

    pub(super) fn inc(&mut self, key: impl Into<String>) {
        *self.counts.entry(key.into()).or_default() += 1;
    }

    pub(super) fn format_failed(&self) -> String {
        let details: Vec<String> = self
            .counts
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect();
        let mut s = format!(
            "evict_failed dir={} seeds={} trials={} [{}]",
            self.dir,
            self.seeds,
            self.trials,
            details.join(",")
        );
        if self.t_max_v > 0 {
            s.push_str(&format!(" t_v={}", self.t_max_v));
        }
        s
    }
}

pub(super) fn roi_err_tag(prefix: &str, tag: &str) -> String {
    let kind = match tag {
        "grid_limit" => "grid",
        "bounds" => "bounds",
        "no_ports" => "ports",
        _ => "search",
    };
    format!("{prefix}_{kind}")
}

pub(super) fn avoid_zones_for_pads(b: &BoardIR, pad_ids: &[usize]) -> Vec<AvoidZone> {
    pad_ids
        .iter()
        .map(|&pid| {
            let p = &b.pads[pid];
            AvoidZone {
                x_nm: p.x_nm,
                y_nm: p.y_nm,
                radius_nm: (p.bound_r_nm + 450_000).clamp(550_000, 1_100_000),
                layer_mask: p.layer_mask,
            }
        })
        .collect()
}

pub(super) fn record_recovered(
    tasks: &[RouteTask],
    n: NetId,
    after: &NetPartition,
    out: &mut Vec<usize>,
) {
    for (tid, t) in tasks.iter().enumerate() {
        let TaskGoal::Pad(dst) = t.goal else { continue };
        if t.net_id == n
            && after
                .groups()
                .iter()
                .any(|g| g.contains(&t.src_pad_id) && g.contains(&dst))
        {
            out.push(tid);
        }
    }
}

pub(super) fn closest_same_group_pair(
    b: &BoardIR,
    cur: &NetPartition,
    target_group: &HashMap<usize, usize>,
) -> Option<(u128, usize, usize)> {
    let groups = cur.groups();
    let mut best: Option<(u128, usize, usize)> = None;
    for (gi, ga) in groups.iter().enumerate() {
        for gb in &groups[gi + 1..] {
            for &pa in ga {
                let Some(&tg) = target_group.get(&pa) else {
                    continue;
                };
                for &pb in gb {
                    if target_group.get(&pb) != Some(&tg) {
                        continue;
                    }
                    let (a, z) = (&b.pads[pa], &b.pads[pb]);
                    let d2 = (a.x_nm.abs_diff(z.x_nm) as u128).pow(2)
                        + (a.y_nm.abs_diff(z.y_nm) as u128).pow(2);
                    if best.is_none_or(|(bd, ..)| d2 < bd) {
                        best = Some((d2, pa, pb));
                    }
                }
            }
        }
    }
    best
}
