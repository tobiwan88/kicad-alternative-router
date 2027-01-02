use super::reconnect::{commit_reconnect, ReconnectCtx};
use super::PlaneGuard;
use crate::{
    geometry::connectivity::NetPartition,
    pipeline::retry::horizontal,
    shove::{try_shove, via, Copper, ShoveEnv, ShoveLimits},
    types::RouteTask,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{pad_to_point_dist, NetId, PadIR, SegmentIR};
use std::collections::HashSet;

// Leave the long axis of the lead before turning 45 degrees toward a broad pad.
fn jog(src: &PadIR, dst: &PadIR, width: i64, offset: i64) -> Option<Vec<SegmentIR>> {
    let horiz = horizontal(src)?;
    if src.layer_mask & dst.layer_mask == 0 || offset == 0 {
        return None;
    }
    let orient = |x, y| if horiz { (x, y) } else { (y, x) };
    let (a, b) = orient(src.x_nm, src.y_nm);
    let far = orient(dst.x_nm, dst.y_nm).0;
    let lead = src.hx_nm.max(src.hy_nm).checked_add(width / 3)?;
    if a.abs_diff(far) <= lead.checked_add(offset.abs())? as u64 {
        return None;
    }
    let dir = if far > a { 1 } else { -1 };
    let turn = a.checked_add(dir * lead)?;
    let lane = b.checked_add(offset)?;
    let end = orient(far, lane);
    if pad_to_point_dist(dst, end.0, end.1) > 0.0 {
        return None;
    }
    let points = [
        orient(a, b),
        orient(turn, b),
        orient(turn + dir * offset.abs(), lane),
        end,
    ];
    Some(
        points
            .windows(2)
            .map(|p| SegmentIR {
                net_id: src.net_id,
                layer_idx: src.layer_mask.trailing_zeros() as usize,
                width_nm: width,
                ax_nm: p[0].0,
                ay_nm: p[0].1,
                bx_nm: p[1].0,
                by_nm: p[1].1,
            })
            .collect(),
    )
}

fn oscillator(name: &str) -> bool {
    name.split(|c: char| !c.is_ascii_alphanumeric())
        .any(|token| token.eq_ignore_ascii_case("XIN") || token.eq_ignore_ascii_case("XOUT"))
}

fn blocker_contacts(
    ctx: &ReconnectCtx<'_>,
    d: &mut DrcEngine,
    path: &[SegmentIR],
    protected: &HashSet<NetId>,
) -> Option<Vec<SegmentIR>> {
    let mut blocker = None;
    for s in path {
        for (seg, via, _) in d.find_all_segment_conflicts(s, None) {
            let id = via?;
            if seg.is_some() || id < d.fixed_via_count || blocker.is_some_and(|i| i != id) {
                return None;
            }
            blocker = Some(id);
        }
    }
    let id = blocker?;
    let v = d.vias[id].as_ref()?;
    let n = v.net_id;
    if n == 0
        || protected.contains(&n)
        || ctx.board.planes.iter().any(|z| z.net_id == n)
        || oscillator(&ctx.board.net(n).name)
        || ctx
            .constraints
            .for_net(n)
            .is_none_or(|nc| nc.width_nm_override.is_some() || nc.clearance_nm_override.is_some())
    {
        return None;
    }
    let ends = via::attached(d, v).ok()?;
    (ends.len() == 2).then(|| via::untracked_contacts(d, v, &ends).cloned().collect())
}

pub(super) fn try_exit(
    ctx: &ReconnectCtx<'_>,
    d: &mut DrcEngine,
    task: &RouteTask,
    dst: usize,
    before: &NetPartition,
    protected: &HashSet<NetId>,
) -> bool {
    let b = ctx.board;
    let src = task.src_pad_id;
    if !before.groups().iter().any(|g| g.as_slice() == [src]) {
        return false;
    }
    let env = ShoveEnv {
        board: b,
        constraints: ctx.constraints,
        protected_nets: protected,
        allow_via_in_pad: false,
    };
    let limits = ShoveLimits {
        depth: 1,
        max_moved: 3,
        max_disp_nm: 100_000,
        alternate_bend: true,
        ..Default::default()
    };
    let mut guard = None;
    for step in [1, -1, 2, -2, 3, -3, 4, -4, 5, -5] {
        let w = task.width_nm;
        let Some(path) = jog(&b.pads[src], &b.pads[dst], w, (w / 5) * step) else {
            continue;
        };
        let Some(contacts) = blocker_contacts(ctx, d, &path, protected) else {
            continue;
        };
        let pg = guard.get_or_insert_with(|| PlaneGuard::capture_with(b, d, ctx.mode));
        let mut tx = DrcTxn::begin(d);
        let intruder: Vec<_> = path.iter().cloned().map(Copper::Segment).collect();
        let Ok(stats) = try_shove(&mut tx, &env, &intruder, &limits) else {
            continue;
        };
        let Some(id) = stats.single_moved_via() else {
            continue;
        };
        let Some(next) = tx.query().vias[id].as_ref() else {
            continue;
        };
        if stats.moved_segs != 2
            || contacts.iter().any(|s| via::gap_nm(next, s) > 0.0)
            || !pg.preserved(b, tx.query())
        {
            continue;
        }
        if commit_reconnect(
            ctx,
            tx.query(),
            task.net_id,
            (src, dst),
            before,
            path,
            vec![],
        )
        .is_some()
        {
            tx.commit();
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests;
