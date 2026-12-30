use super::*;

fn run_anchor(b: &BoardIR, d: &mut DrcEngine, c: &CompiledConstraints) -> usize {
    anchor_isolated(b, d, c, GuardMode::AllFragments, None)
}

pub(super) fn isolated_pth(b: &BoardIR) -> DrcEngine<'_> {
    let mut d = DrcEngine::new(b);
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    d.add_segment(cut);
    // The right island reaches the inner plane; the left only via the tested pad.
    d.add_via(grid_core::ViaIR {
        net_id: 1,
        x_nm: 10_000_000,
        y_nm: 7_000_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    d
}

pub(super) fn critical_fixture() -> BoardIR {
    let mut b = fixture();
    b.planes[0].thermal_min_spokes = 4;
    b
}

#[test]
fn connected_pth_still_needs_an_independent_anchor() {
    let b = critical_fixture();
    let mut d = isolated_pth(&b);
    let c = CompiledConstraints::empty(&b);
    let before = Islands::build(&b, &d, 1);
    let pads = NetPartition::of_with_islands(&b, &d, 1, &before);
    assert_eq!(pads.len(), 1);
    assert_eq!(before.starved_sites, [(0, 0)].into());
    assert_eq!(run_anchor(&b, &mut d, &c), 1);
    let after = Islands::build(&b, &d, 1);
    assert!(after.starved_sites.is_empty());
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &after), pads);
    assert_eq!(d.vias.iter().flatten().count(), 2);
    let via = d.vias[1].clone().unwrap();
    assert_eq!(via.net_id, 1);
    assert!(via.x_nm < 7_000_000);
    assert!(d.is_via_legal(&via, Some(1)));
    assert_eq!(run_anchor(&b, &mut d, &c), 0);
}

#[test]
fn forbidden_or_exhausted_vias_leave_isolated_site_unchanged() {
    let b = critical_fixture();
    let mut d = isolated_pth(&b);
    for forbidden in [true, false] {
        let mut c = CompiledConstraints::empty(&b);
        c.via_forbidden = vec![forbidden, false];
        if !forbidden {
            c.net_constraints[0].max_vias = Some(1);
        }
        assert_eq!(run_anchor(&b, &mut d, &c), 0);
        assert_eq!(d.vias.iter().flatten().count(), 1);
        assert_eq!(d.vias[0].as_ref().unwrap().x_nm, 10_000_000);
        assert_eq!(Islands::build(&b, &d, 1).starved_sites, [(0, 0)].into());
    }
}

#[test]
fn buried_via_cannot_anchor_outer_copper() {
    let mut b = critical_fixture();
    let mut buried = b.via_defs[0].clone();
    buried.layers = b.layers[1..3].iter().map(|l| l.name.clone()).collect();
    b.via_defs.push(buried);
    b.nets[0].via_def_idx = 1;
    let mut d = isolated_pth(&b);
    assert_eq!(run_anchor(&b, &mut d, &CompiledConstraints::empty(&b)), 0);
    assert_eq!(d.vias.iter().flatten().count(), 1);
    assert_eq!(Islands::build(&b, &d, 1).starved_sites, [(0, 0)].into());
}

#[test]
fn surface_pad_does_not_consume_anchor_budget() {
    let mut b = critical_fixture();
    b.pads[0].is_through_hole = false;
    b.pads[0].layer_mask = 1;
    b.pads[0].drill_nm = 0;
    let mut d = isolated_pth(&b);
    assert!(Islands::build(&b, &d, 1).starved_sites.contains(&(0, 0)));
    assert_eq!(run_anchor(&b, &mut d, &CompiledConstraints::empty(&b)), 0);
    assert_eq!(d.vias.iter().flatten().count(), 1);
}

#[test]
fn spare_spokes_preserve_via_budget() {
    let b = fixture();
    let mut d = isolated_pth(&b);
    assert_eq!(run_anchor(&b, &mut d, &CompiledConstraints::empty(&b)), 0);
    assert_eq!(d.vias.len(), 1);
}

#[test]
fn ineffective_anchor_rolls_back() {
    let b = critical_fixture();
    let mut d = isolated_pth(&b);
    let mut via = d.vias[0].clone().unwrap();
    via.y_nm += 1_000_000;
    assert!(d.is_via_legal(&via, None));
    let before = PlaneGuard::capture(&b, &d);
    assert!(!crate::plane::anchor::try_anchor(
        &b,
        &mut d,
        &before,
        (0, 0),
        via.clone()
    ));
    assert_eq!(d.vias.len(), 1);
    assert!(d.is_via_legal(&via, None));
    assert_eq!(Islands::build(&b, &d, 1).starved_sites, [(0, 0)].into());
}

#[test]
fn same_net_via_must_clear_thermal_spokes() {
    let b = critical_fixture();
    let d = isolated_pth(&b);
    let map = Islands::build(&b, &d, 1);
    let ray = &map.envelopes[0];
    let mut via = d.vias[0].clone().unwrap();
    via.x_nm = ray.bx_nm;
    via.y_nm = ray.by_nm;
    assert!(map.overlaps_spoke(&via));
    assert!(!map.overlaps_spoke(d.vias[0].as_ref().unwrap()));
}

#[test]
fn diagnostic_distinguishes_movable_trace_from_pad() {
    let b = critical_fixture();
    let mut d = isolated_pth(&b);
    let map = Islands::build(&b, &d, 1);
    let mut via = d.vias[0].clone().unwrap();
    via.x_nm = 7_000_000;
    assert_eq!(
        crate::plane::anchor::rejection(&b, &mut d, &map, &via),
        "segment_0"
    );
    via.x_nm = b.pads[0].x_nm;
    via.y_nm = b.pads[0].y_nm;
    assert!(crate::plane::anchor::rejection(&b, &mut d, &map, &via)
        .split('+')
        .any(|r| r == "own_pad"));
}

#[test]
fn inferred_clock_plane_cannot_receive_an_anchor() {
    let mut b = critical_fixture();
    b.nets[0].name = "MCLK".into();
    let mut d = isolated_pth(&b);
    assert_eq!(run_anchor(&b, &mut d, &CompiledConstraints::empty(&b)), 0);
    assert_eq!(d.vias.len(), 1);
}
