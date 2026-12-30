use super::*;

fn split_with_slot(slot: i64) -> BoardIR {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].thermal_min_spokes = 4;
    b.planes[0].clearance_nm = 350_000;
    let mut top = barrier(0, 7_000_000);
    top.ay_nm = 0;
    top.by_nm = 5_000_000 - slot / 2;
    let mut bottom = top.clone();
    bottom.ay_nm = top.by_nm + slot;
    bottom.by_nm = b.bbox_nm.3;
    b.fixed_segments.extend([top, bottom]);
    b
}

#[test]
fn legal_trace_fits_slot_too_narrow_for_zone_fill() {
    let b = split_with_slot(700_000);
    let c = CompiledConstraints::empty(&b);
    let mut d = DrcEngine::new(&b);
    assert!(Islands::build(&b, &d, 1).starved_sites.contains(&(0, 0)));
    assert_eq!(
        super::super::bridge::bridge_isolated(&b, &mut d, &c, GuardMode::AllFragments),
        1
    );
    assert_eq!(d.segs.len(), 3);
    assert!(d.vias.is_empty());
    assert!(Islands::build(&b, &d, 1).starved_sites.is_empty());
    let s = d.segs[2].clone().unwrap();
    assert_eq!((s.net_id, s.layer_idx), (1, 0));
    assert!(d.is_segment_legal(&s, Some(2)));
    assert_eq!(
        super::super::bridge::bridge_isolated(&b, &mut d, &c, GuardMode::AllFragments),
        0
    );
}

#[test]
fn closed_slot_or_forbidden_layer_preserves_fixed_barrier() {
    for slot in [0, 700_000] {
        let b = split_with_slot(slot);
        let mut c = CompiledConstraints::empty(&b);
        if slot > 0 {
            c.net_constraints[0].allowed_layer_mask &= !1;
        }
        let mut d = DrcEngine::new(&b);
        let original = format!("{:?}", d.segs);
        assert!(Islands::build(&b, &d, 1).starved_sites.contains(&(0, 0)));
        assert_eq!(
            super::super::bridge::bridge_isolated(&b, &mut d, &c, GuardMode::AllFragments),
            0
        );
        assert_eq!(format!("{:?}", d.segs), original);
    }
}
