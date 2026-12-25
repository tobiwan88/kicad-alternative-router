use grid_core::ImpedanceSolution;
use grid_core::SegmentIR;

/// Net-specific impedance verification: matching-width copper on `layer_idx`
/// belonging only to one of `sol.net_ids` (routed or preserved fixed copper).
/// Empty `net_ids` never verifies.
pub(crate) fn sol_copper_matches(
    sol: &ImpedanceSolution,
    layer_idx: usize,
    final_segs: &[SegmentIR],
    fixed_segs: &[SegmentIR],
) -> bool {
    if sol.net_ids.is_empty() {
        return false;
    }
    final_segs.iter().chain(fixed_segs.iter()).any(|s| {
        sol.net_ids.contains(&s.net_id)
            && s.layer_idx == layer_idx
            && (s.width_nm - sol.width_nm).abs() <= 10_000
    })
}
