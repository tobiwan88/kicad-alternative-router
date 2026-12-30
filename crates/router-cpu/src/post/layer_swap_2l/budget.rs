use super::stats::net_stats;
use drc_check::DrcEngine;
use grid_core::NetId;
use std::collections::HashMap;

pub(super) struct Budget {
    pub attempts: usize,
    original_nm: HashMap<NetId, f64>,
}

impl Budget {
    pub fn new(drc: &DrcEngine) -> Self {
        let mut original_nm = HashMap::new();
        for s in drc.segs[drc.fixed_seg_count..].iter().flatten() {
            *original_nm.entry(s.net_id).or_default() +=
                ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
        }
        Self {
            attempts: 32,
            original_nm,
        }
    }

    fn within_limits(
        &self,
        lengths: impl Iterator<Item = (NetId, f64)>,
        extra: f64,
        saved: usize,
    ) -> bool {
        extra <= 2_000_000.0 * saved as f64
            && lengths.into_iter().all(|(net, length)| {
                length <= self.original_nm.get(&net).copied().unwrap_or_default() * 1.05
            })
    }

    pub fn accepts(&self, drc: &DrcEngine, nets: &[NetId], extra: f64, saved: usize) -> bool {
        self.within_limits(nets.iter().map(|&n| (n, net_stats(drc, n).1)), extra, saved)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn growth_never_compounds_or_borrows_from_another_net() {
        let budget = Budget {
            attempts: 2,
            original_nm: HashMap::from([(1, 100.), (2, 100.)]),
        };
        assert!(budget.within_limits([(1, 104.)].into_iter(), 4., 1));
        assert!(!budget.within_limits([(1, 108.)].into_iter(), 4., 1));
        assert!(!budget.within_limits([(1, 108.), (2, 92.)].into_iter(), 0., 1));
        assert!(!budget.within_limits([(1, 105.)].into_iter(), 2_000_001., 1));
    }
}
