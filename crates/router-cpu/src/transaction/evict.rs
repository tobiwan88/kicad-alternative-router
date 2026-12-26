use crate::transaction::owners::owners_of;
use crate::transaction::owners::OwnerSet;
use crate::transaction::CopperState;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;

fn end_candidate_sets(
    drc: &mut DrcEngine,
    st: &CopperState,
    end_ports: &[TapPort],
    exclude: usize,
) -> Option<Vec<Vec<usize>>> {
    let access: Vec<&TapPort> = end_ports.iter().filter(|p| p.access.is_some()).collect();
    if access.is_empty() {
        return Some(vec![Vec::new()]);
    }
    let mut sets: Vec<Vec<usize>> = Vec::new();
    for port in access {
        let ap = port.access.as_ref()?;
        let mut cand_segs = ap.geom.segs.clone();
        if let Some(stub) = &ap.stub {
            cand_segs.push(stub.clone());
        }
        let cand_vias = vec![ap.geom.via.clone()];
        match owners_of(drc, st, &cand_segs, &cand_vias) {
            OwnerSet::Static => continue,
            OwnerSet::Tasks(mut ids) => {
                ids.retain(|&tid| tid != exclude);
                ids.sort_unstable();
                ids.dedup();
                if !sets.contains(&ids) {
                    sets.push(ids);
                }
            }
        }
    }
    if sets.is_empty() {
        None
    } else {
        Some(sets)
    }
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
) -> Option<Vec<usize>> {
    let task = tasks.get(tid)?;
    let src_ports: &[TapPort] = ports.get(task.src_pad_id).map_or(&[], |v| v.as_slice());
    let src_sets = end_candidate_sets(drc, st, src_ports, tid)?;
    let dst_sets = match &task.goal {
        TaskGoal::Pad(pid) => {
            let dst_ports: &[TapPort] = ports.get(*pid).map_or(&[], |v| v.as_slice());
            end_candidate_sets(drc, st, dst_ports, tid)?
        }
        TaskGoal::PlaneDrop { .. } => vec![Vec::new()],
    };

    let mut unions: Vec<Vec<usize>> = Vec::new();
    for a in &src_sets {
        for b in &dst_sets {
            let mut union: Vec<usize> = a.iter().chain(b.iter()).copied().collect();
            union.sort_unstable();
            union.dedup();
            if !union.is_empty() && union.len() <= max && !unions.contains(&union) {
                unions.push(union);
            }
        }
    }
    unions.into_iter().min_by_key(|set| rank_key(set, tasks))
}
