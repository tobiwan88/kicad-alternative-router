use super::{
    escape_diag::avoid_zones_for_pads,
    escape_step::{route_pair_step, Step},
    escape_tx::{reconnect_evicted, EvictedNet},
    roi::{RepairPair, TargetGrids},
    route::LocalRouteCtx,
};
use crate::{
    geometry::connectivity::NetPartition,
    plane::PlaneGuard,
    types::{AStarScratch, RouteTask},
};
use drc_check::edit::DrcTxn;

pub(super) struct TrialSpec<'a> {
    pub t_task: &'a RouteTask,
    pub endpoints: [usize; 2],
    pub anchor_pad: usize,
    pub dst_pad: usize,
    pub before: &'a NetPartition,
    pub evicted: &'a [EvictedNet],
    pub grids: Option<&'a TargetGrids>,
    pub pg: &'a PlaneGuard,
}

// A second pass on identical copper can only help if another branch goes first.
fn restore_branches<T>(
    branches: &[T],
    failed: usize,
    repeated: bool,
    restore: impl FnMut(&T) -> bool,
) -> bool {
    if repeated && failed == 0 {
        return false;
    }
    let (prefix, rest) = branches.split_at(if repeated { failed } else { 0 });
    rest.iter().chain(prefix).all(restore)
}

pub(super) fn try_joint_trial(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &TrialSpec<'_>,
    t_max_v: &mut usize,
    main_sc: &mut Option<AStarScratch>,
) -> Result<(NetPartition, &'static str), String> {
    let b = ctx.board;
    let anchor_xy = (b.pads[s.anchor_pad].x_nm, b.pads[s.anchor_pad].y_nm);
    let sp_ev = tx.savepoint();
    let base_step = Step {
        task: s.t_task,
        dst: s.dst_pad,
        before: s.before,
        avoid: &[],
        pair: RepairPair::Target(s.grids),
    };
    let start = (tx.query().segs.len(), tx.query().vias.len());
    let (t_res, tv) = route_pair_step(ctx, tx, &base_step, main_sc);
    *t_max_v = (*t_max_v).max(tv);
    let after = t_res?;
    // Only the target appends copper between the eviction savepoint and this snapshot.
    let original = ctx.cfg.phase6.qfn_repair.then(|| {
        let d = tx.query();
        (d.segs[start.0..].to_vec(), d.vias[start.1..].to_vec())
    });
    let r1 = s.evicted.iter().enumerate().find_map(|(i, ev)| {
        reconnect_evicted(ctx, tx, ev, anchor_xy, &[], main_sc)
            .err()
            .map(|err| (i, err))
    });
    let (failed, (mut last_err, fail_pads)) = match r1 {
        None => match s.pg.regression(b, tx.query()) {
            None => return Ok((after, "connected")),
            Some(r) => return Err(format!("plane:{r}")),
        },
        Some(err) => err,
    };
    if let Some((b_src, b_dst)) = fail_pads {
        tx.rollback_to(sp_ev);
        let avoid_b = avoid_zones_for_pads(&[b_src, b_dst]);
        let st = Step {
            avoid: &avoid_b,
            ..base_step
        };
        if let Ok(a) = route_pair_step(ctx, tx, &st, main_sc).0 {
            let repeated = original.as_ref().is_some_and(|(segs, vias)| {
                let d = tx.query();
                d.segs[start.0..] == segs[..] && d.vias[start.1..] == vias[..]
            });
            let restored = restore_branches(s.evicted, failed, repeated, |ev| {
                reconnect_evicted(ctx, tx, ev, anchor_xy, &[], main_sc).is_ok()
            });
            if restored {
                let tag = if repeated {
                    "failed_first connected"
                } else {
                    "avoid_b connected"
                };
                match s.pg.regression(b, tx.query()) {
                    None => return Ok((a, tag)),
                    Some(r) => last_err = format!("plane:{r}"),
                }
            } else if repeated {
                last_err.push_str(if failed == 0 {
                    ":skip_same"
                } else {
                    ":failed_first"
                });
            }
        }
    }
    tx.rollback_to(sp_ev);
    let t_pads: &[usize] = if s.evicted.len() > 1 {
        &s.endpoints
    } else {
        std::slice::from_ref(&s.anchor_pad)
    };
    let avoid_t = avoid_zones_for_pads(t_pads);
    if s.evicted
        .iter()
        .all(|ev| reconnect_evicted(ctx, tx, ev, anchor_xy, &avoid_t, main_sc).is_ok())
    {
        if let Ok(a) = route_pair_step(ctx, tx, &base_step, main_sc).0 {
            match s.pg.regression(b, tx.query()) {
                None => return Ok((a, "swap_order connected")),
                Some(r) => last_err = format!("plane:{r}"),
            }
        }
    }
    Err(last_err)
}

#[cfg(test)]
mod tests {
    use super::restore_branches;

    #[test]
    fn unchanged_target_gives_the_blocked_branch_first_choice() {
        let branches = ["flexible", "constrained"];
        let attempt = |repeated, failed| {
            let mut tried = Vec::new();
            let restored = restore_branches(&branches, failed, repeated, |&name| {
                tried.push(name);
                name == "flexible" || tried.len() == 1
            });
            (restored, tried)
        };
        assert_eq!(attempt(false, 1), (false, branches.to_vec()));
        assert_eq!(attempt(true, 1), (true, vec!["constrained", "flexible"]));
        assert_eq!(attempt(true, 0), (false, vec![]));
        assert_eq!(attempt(false, 0), (false, branches.to_vec()));
    }

    #[test]
    fn a_reordered_attempt_must_still_restore_the_other_branch() {
        let mut tried = Vec::new();
        let ok = restore_branches(&[1, 2], 1, true, |&id| {
            tried.push(id);
            id == 2
        });
        assert!(!ok);
        assert_eq!(tried, [2, 1]);
    }
}
