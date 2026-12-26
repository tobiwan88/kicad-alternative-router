use super::*;
use crate::transaction::RouteTxn;

pub(crate) fn try_shove_route_txn(
    txn: &mut RouteTxn,
    env: &ShoveEnv,
    intruder: &[Copper],
    lim: &ShoveLimits,
) -> Result<ShoveStats, ShoveFail> {
    let sp = txn.savepoint();
    let stats = try_shove(txn.drc_txn(), env, intruder, lim)?;
    for (old, prior, new) in &stats.segments {
        if txn.remap_segment(*old, prior, new).is_none() {
            txn.rollback_to(sp);
            return Err(ShoveFail::Fixed);
        }
    }
    for &(old, new) in &stats.vias {
        if txn.remap_via(old, new).is_none() {
            txn.rollback_to(sp);
            return Err(ShoveFail::Fixed);
        }
    }
    Ok(stats)
}
