use crate::transaction::owners::owners_of;
use crate::transaction::owners::OwnerSet;
use crate::transaction::CopperState;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum EvictPlan {
    /// Both ends already have a legal access; evicting anything is pointless.
    EndsLive,
    Blocked(Vec<usize>),
    Hopeless,
}

/// Owners of the copper an access port's geometry hits; `None` for plain ports.
pub(crate) fn port_owners(
    drc: &mut DrcEngine,
    st: &CopperState,
    port: &TapPort,
) -> Option<OwnerSet> {
    let ap = port.access.as_ref()?;
    let segs: Vec<_> = ap.geom.segs.iter().chain(&ap.stub).cloned().collect();
    Some(owners_of(
        drc,
        st,
        &segs,
        std::slice::from_ref(&ap.geom.via),
    ))
}

/// Distinct blocker sets of one end; empty when every access is static-blocked.
fn end_candidate_sets(
    drc: &mut DrcEngine,
    st: &CopperState,
    end_ports: &[TapPort],
    exclude: usize,
) -> Vec<Vec<usize>> {
    if end_ports.iter().all(|p| p.access.is_none()) {
        return vec![Vec::new()];
    }
    let mut sets: Vec<Vec<usize>> = Vec::new();
    for port in end_ports {
        if let Some(OwnerSet::Tasks(mut ids)) = port_owners(drc, st, port) {
            ids.retain(|&tid| tid != exclude);
            if !sets.contains(&ids) {
                sets.push(ids);
            }
        }
    }
    sets
}

fn rank_key(set: &[usize], tasks: &[RouteTask]) -> (usize, i64, usize, Vec<usize>) {
    let sum_est: i64 = set
        .iter()
        .map(|&b| tasks.get(b).map_or(0, |t| t.est_dist_nm))
        .sum();
    let non_plane = set
        .iter()
        .filter(|&&b| {
            !matches!(
                tasks.get(b).map(|t| &t.goal),
                Some(TaskGoal::PlaneDrop { .. })
            )
        })
        .count();
    (set.len(), sum_est, non_plane, set.to_vec())
}

pub(crate) fn min_access_blockers(
    drc: &mut DrcEngine,
    st: &CopperState,
    tasks: &[RouteTask],
    ports: &[Vec<TapPort>],
    tid: usize,
    max: usize,
) -> EvictPlan {
    let Some(task) = tasks.get(tid) else {
        return EvictPlan::Hopeless;
    };
    let end_ports = |pid: usize| ports.get(pid).map_or(&[][..], Vec::as_slice);
    let src_sets = end_candidate_sets(drc, st, end_ports(task.src_pad_id), tid);
    let dst_sets = match task.goal {
        TaskGoal::Pad(pid) => end_candidate_sets(drc, st, end_ports(pid), tid),
        TaskGoal::PlaneDrop { .. } => vec![Vec::new()],
    };
    let is_live = |sets: &[Vec<usize>]| sets.iter().any(Vec::is_empty);
    if is_live(&src_sets) && is_live(&dst_sets) {
        return EvictPlan::EndsLive;
    }

    let mut unions: Vec<Vec<usize>> = Vec::new();
    for a in &src_sets {
        for b in &dst_sets {
            let mut union: Vec<usize> = a.iter().chain(b.iter()).copied().collect();
            union.sort_unstable();
            union.dedup();
            if union.len() <= max && !unions.contains(&union) {
                unions.push(union);
            }
        }
    }
    unions
        .into_iter()
        .min_by_key(|set| rank_key(set, tasks))
        .map_or(EvictPlan::Hopeless, EvictPlan::Blocked)
}

/// Tap ports in which the accesses that evicting `evicted` opens cost nothing to
/// use. Ends that already have a live access keep their ports unchanged.
pub(crate) fn prefer_freed_ports(
    drc: &mut DrcEngine,
    st: &CopperState,
    ports: &[Vec<TapPort>],
    task: &RouteTask,
    evicted: &[usize],
) -> Vec<Vec<TapPort>> {
    let mut out = ports.to_vec();
    let goal_pad = match task.goal {
        TaskGoal::Pad(dst) => Some(dst),
        TaskGoal::PlaneDrop { .. } => None,
    };
    for pad_id in std::iter::once(task.src_pad_id).chain(goal_pad) {
        let Some(pad_ports) = out.get_mut(pad_id) else {
            continue;
        };
        let owners: Vec<_> = pad_ports.iter().map(|p| port_owners(drc, st, p)).collect();
        if owners.contains(&Some(OwnerSet::Tasks(Vec::new()))) {
            continue;
        }
        for (port, owner) in pad_ports.iter_mut().zip(owners) {
            if matches!(owner, Some(OwnerSet::Tasks(ids)) if ids.iter().all(|t| evicted.contains(t)))
            {
                port.tap_dist_nm = 0;
            }
        }
    }
    out
}
