use super::super::joint;
use super::anchor::{critical_fixture, isolated_pth};
use super::*;

fn blocked_anchor(b: &BoardIR, x_nm: i64) -> (DrcEngine<'_>, grid_core::ViaIR, usize) {
    let mut d = isolated_pth(b);
    let mut via = d.vias[0].clone().unwrap();
    via.x_nm = x_nm;
    assert!(d.is_via_legal(&via, None));
    let mut blocker = barrier(3, x_nm + 300_000);
    blocker.ay_nm = 2_000_000;
    blocker.by_nm = 12_000_000;
    assert!(d.is_segment_legal(&blocker, None));
    let id = d.add_segment(blocker);
    assert_eq!(d.find_via_conflict(&via, None).unwrap().0, Some(id));
    (d, via, id)
}

#[test]
fn joint_detour_and_via_clear_isolated_thermal() {
    use crate::plane::joint::attempt;
    let b = critical_fixture();
    let (mut d, via, id) = blocked_anchor(&b, 3_000_000);
    let guard = PlaneGuard::capture(&b, &d);
    let c = CompiledConstraints::empty(&b);
    assert_eq!(attempt(&b, &mut d, &c, &guard, (0, 0), &via, id), Ok(()));
    assert!(Islands::build(&b, &d, 1).starved_sites.is_empty());
    assert_eq!(d.vias.iter().flatten().count(), 2);
    assert!(d.is_via_legal(&via, Some(1)));
    assert!(d.segs.iter().flatten().filter(|s| s.layer_idx == 3).count() > 1);
    assert!(guard.preserved(&b, &d));
}

#[test]
fn joint_rejection_restores_trace_via_and_spatial_index() {
    use crate::plane::joint::attempt;
    let b = critical_fixture();
    // A via on the right can clear the blocker but cannot anchor the left island.
    for (x, forbidden) in [(11_000_000, false), (3_000_000, true)] {
        let (mut d, via, id) = blocked_anchor(&b, x);
        let mut c = CompiledConstraints::empty(&b);
        if forbidden {
            c.net_constraints[1].allowed_layer_mask &= !(1 << 3);
        }
        let guard = PlaneGuard::capture(&b, &d);
        let before = format!("{:?} {:?}", d.segs, d.vias);
        assert!(attempt(&b, &mut d, &c, &guard, (0, 0), &via, id).is_err());
        assert_eq!(format!("{:?} {:?}", d.segs, d.vias), before);
        assert_eq!(d.find_via_conflict(&via, None).unwrap().0, Some(id));
        assert_eq!(Islands::build(&b, &d, 1).starved_sites, [(0, 0)].into());
    }
}

#[test]
fn partial_via_cannot_be_reused_as_new_through_drill() {
    let b = critical_fixture();
    let mut d = isolated_pth(&b);
    let mut v = d.vias[0].clone().unwrap();
    let mut blind = v.clone();
    blind.x_nm = 3_000_000;
    blind.bottom_layer = 1;
    v.x_nm = blind.x_nm + 1_000;
    d.add_via(blind);
    assert!(crate::plane::anchor::coincident(&d, &v));
    v.x_nm += 1;
    assert!(!crate::plane::anchor::coincident(&d, &v));
    assert!(!d.is_via_legal(&v, None));
}

#[test]
fn single_blocker_excludes_two_traces() {
    let b = critical_fixture();
    let (mut d, v, id) = blocked_anchor(&b, 3_000_000);
    assert_eq!(joint::single_blocker(&mut d, &v), Some(id));
    d.add_segment(barrier(3, v.x_nm - 300_000));
    assert_eq!(joint::single_blocker(&mut d, &v), None);
}

#[test]
fn diagonal_detour_preserves_endpoints_and_moves_away() {
    let mut s = barrier(3, 2_000_000);
    s.ay_nm = 2_000_000;
    s.bx_nm = 8_000_000;
    s.by_nm = 8_000_000;
    let parts =
        crate::plane::relief::detour(&s, (5_000_000, 5_200_000), 250_000, 150_000, 0).unwrap();
    assert_eq!((parts[0].ax_nm, parts[0].ay_nm), (s.ax_nm, s.ay_nm));
    assert_eq!((parts[4].bx_nm, parts[4].by_nm), (s.bx_nm, s.by_nm));
    assert!(parts[2].ax_nm > parts[2].ay_nm);
    assert!(parts
        .windows(2)
        .all(|p| (p[0].bx_nm, p[0].by_nm) == (p[1].ax_nm, p[1].ay_nm)));
}

#[test]
fn short_diagonal_can_turn_at_an_endpoint_without_zero_length_stubs() {
    use crate::plane::relief::detour;
    let mut s = barrier(3, 0);
    s.ay_nm = 0;
    s.bx_nm = 900_000;
    s.by_nm = 900_000;
    let center = (50_000, 670_000);
    let distance = |lead| {
        let path = detour(&s, center, 350_000, 175_000, lead).unwrap();
        assert!(path
            .iter()
            .all(|p| (p.ax_nm, p.ay_nm) != (p.bx_nm, p.by_nm)));
        path.iter()
            .map(|p| {
                grid_core::geom::dist_pt_seg(center.0, center.1, p.ax_nm, p.ay_nm, p.bx_nm, p.by_nm)
            })
            .fold(f64::INFINITY, f64::min)
    };
    assert!(distance(100_000) < 600_000.0);
    assert!(distance(0) > 650_000.0);
}

#[test]
fn refinement_keeps_island_membership_and_single_blocker() {
    let b = critical_fixture();
    let (mut d, v, id) = blocked_anchor(&b, 3_000_000);
    let map = Islands::build(&b, &d, 1);
    let refined = joint::refine(&b, &mut d, &map, &v, id);
    assert!(refined.x_nm < v.x_nm);
    assert!(map
        .pours
        .iter()
        .all(|(_, r)| r.at(v.x_nm, v.y_nm) == r.at(refined.x_nm, refined.y_nm)));
    assert_eq!(joint::single_blocker(&mut d, &refined), Some(id));
}

#[test]
fn obstruction_audit_separates_new_via_from_existing_copper() {
    let b = critical_fixture();
    let mut d = isolated_pth(&b);
    let mut via = d.vias[0].clone().unwrap();
    via.x_nm = 3_000_000;
    let before = d.vias.len();
    let check = |d: &mut DrcEngine<'_>, x| joint::clearing_obstruction(d, &via, &[barrier(3, x)]);
    assert_eq!(check(&mut d, 3_000_000), None);
    assert_eq!(check(&mut d, 10_000_000), Some("anchor_net_via"));
    let mut pad_hit = barrier(0, b.pads[0].x_nm);
    pad_hit.by_nm = b.pads[0].y_nm;
    assert_eq!(
        joint::clearing_obstruction(&mut d, &via, &[pad_hit, barrier(3, 10_000_000)]),
        Some("multiple_obstacles")
    );
    assert_eq!(d.vias.len(), before);
}

#[test]
fn inferred_pair_blocks_unilateral_displacement_without_compiled_rules() {
    let mut b = critical_fixture();
    b.nets[0].name = "/DATA_N".into();
    b.nets[1].name = "/DATA_P".into();
    let mut extra = b.pads[2].clone();
    extra.id = b.pads.len();
    extra.x_nm += 2_000_000;
    b.nets[1].pad_ids.push(extra.id);
    b.pads.push(extra);
    let (mut d, via, id) = blocked_anchor(&b, 3_000_000);
    let c = CompiledConstraints::empty(&b);
    assert!(c.diff_pairs.is_empty());
    let guard = PlaneGuard::capture(&b, &d);
    assert_eq!(
        joint::attempt(&b, &mut d, &c, &guard, (0, 0), &via, id),
        Err("protected")
    );
    assert_eq!(joint::single_blocker(&mut d, &via), Some(id));
}
