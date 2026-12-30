use super::*;

fn setup() -> BoardIR {
    let mut b = fixture();
    b.planes.truncate(1);
    b.pads[2].layer_mask = 1;
    b.pads[2].x_nm = 5_000_000;
    b.pads[2].y_nm = 5_650_000;
    let trace = |x| SegmentIR {
        ay_nm: 3_000_000,
        by_nm: 7_000_000,
        ..barrier(0, x)
    };
    b.fixed_segments.push(trace(5_650_000));
    b
}

#[test]
fn detour_restores_outer_spoke_without_moving_locked_copper() {
    let b = setup();
    let mut d = DrcEngine::new(&b);
    assert!(!Islands::build(&b, &d, 1).starved_sites.contains(&(0, 0)));
    d.add_segment(SegmentIR {
        ax_nm: 4_350_000,
        bx_nm: 4_350_000,
        ..b.fixed_segments[0].clone()
    });
    let c = CompiledConstraints::empty(&b);
    assert!(Islands::build(&b, &d, 1).starved_sites.contains(&(0, 0)));
    assert_eq!(
        repair(
            &b,
            &mut d,
            &c,
            GuardMode::AllFragments,
            &mut Default::default()
        ),
        1
    );
    assert!(Islands::build(&b, &d, 1).starved_sites.is_empty());
    assert_eq!(d.segs[0].as_ref().unwrap().ax_nm, 5_650_000);
    assert_eq!(
        repair(
            &b,
            &mut d,
            &c,
            GuardMode::AllFragments,
            &mut Default::default()
        ),
        0
    );
}

#[test]
fn constrained_blocker_is_untouched() {
    let b = setup();
    let mut d = DrcEngine::new(&b);
    let id = d.add_segment(SegmentIR {
        ax_nm: 4_350_000,
        bx_nm: 4_350_000,
        ..b.fixed_segments[0].clone()
    });
    let mut c = CompiledConstraints::empty(&b);
    c.net_constraints[1].width_nm_override = Some(150_000);
    assert_eq!(
        repair(
            &b,
            &mut d,
            &c,
            GuardMode::AllFragments,
            &mut Default::default()
        ),
        0
    );
    assert_eq!(d.segs[id].as_ref().unwrap().ax_nm, 4_350_000);
    assert!(Islands::build(&b, &d, 1).starved_sites.contains(&(0, 0)));
}
