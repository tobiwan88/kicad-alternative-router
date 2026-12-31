use super::try_commit_geometry;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{BoardIR, DesignRules, LayerIR, NetClassIR, NetIR, TypeRules, ViaIR};

fn board_with_via_rules(same_hh: i64, diff_hh: i64) -> BoardIR {
    BoardIR {
        name: "commit_hh".into(),
        layers: vec![
            LayerIR {
                index: 0,
                name: "F.Cu".into(),
                is_power_plane: false,
            },
            LayerIR {
                index: 1,
                name: "B.Cu".into(),
                is_power_plane: false,
            },
        ],
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules {
            min_clearance_nm: 100_000,
            min_hole_clearance_nm: 100_000,
            inner_pth_hole_clearance_nm: 100_000,
            min_hole_to_hole_nm: 200_000,
            type_rules: TypeRules {
                via_same_net_hole_to_hole_nm: same_hh,
                via_diff_net_hole_to_hole_nm: diff_hh,
                ..Default::default()
            },
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 150_000,
            clearance_nm: 100_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "A".into(),
                class_id: 0,
                width_nm: 150_000,
                clearance_nm: 100_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
            NetIR {
                id: 2,
                name: "B".into(),
                class_id: 0,
                width_nm: 150_000,
                clearance_nm: 100_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
        ],
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".into(), "B.Cu".into()],
        }],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: grid_core::StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
        pad_zone_connections: vec![],
        pad_thermals: Default::default(),
    }
}

fn via(net_id: u32, x_nm: i64) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm: 5_000_000,
        diameter_nm: 500_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

#[test]
fn try_commit_geometry_enforces_typed_candidate_via_hole_to_hole() {
    let b = board_with_via_rules(350_000, 500_000);
    let mut drc = DrcEngine::new(&b);
    // Same-net: 600 um center => 300 um drill gap (< 350 um typed same-net rule).
    assert!(!try_commit_geometry(
        &mut drc,
        &[],
        &[via(1, 3_000_000), via(1, 3_600_000)]
    ));
    // Same-net: 700 um center => 400 um drill gap (>= 350 um).
    assert!(try_commit_geometry(
        &mut drc,
        &[],
        &[via(1, 3_000_000), via(1, 3_700_000)]
    ));
    // Diff-net: 750 um center => 450 um drill gap (< 500 um typed diff-net rule).
    assert!(!try_commit_geometry(
        &mut drc,
        &[],
        &[via(1, 3_000_000), via(2, 3_750_000)]
    ));
    // Diff-net: 850 um center => 550 um drill gap (>= 500 um).
    assert!(try_commit_geometry(
        &mut drc,
        &[],
        &[via(1, 3_000_000), via(2, 3_850_000)]
    ));
}

#[test]
fn try_commit_geometry_mixed_size_vias_and_inner_global_hole_clearance() {
    let mut b = board_with_via_rules(0, 0);
    b.rules.min_hole_clearance_nm = 200_000;
    let mut drc = DrcEngine::new(&b);
    let big = ViaIR {
        net_id: 1,
        x_nm: 3_000_000,
        y_nm: 5_000_000,
        diameter_nm: 1_000_000,
        drill_nm: 600_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    };
    let small_ok = ViaIR {
        net_id: 2,
        x_nm: 3_900_000,
        y_nm: 5_000_000,
        diameter_nm: 500_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    };
    let small_bad = ViaIR {
        x_nm: 3_800_000,
        ..small_ok.clone()
    };
    // Exact reach = max(300+250, 150+500) + 200 = 850 um (old max(dr)+max(vr)+hc = 1000 um).
    assert!(try_commit_geometry(&mut drc, &[], &[big.clone(), small_ok]));
    assert!(!try_commit_geometry(&mut drc, &[], &[big, small_bad]));

    // 3L board with unconditional inner hole clearance 400 um rejects candidate via pair at 350 um gap.
    let mut b3 = board_with_via_rules(0, 0);
    b3.layers.insert(
        1,
        LayerIR {
            index: 1,
            name: "In1.Cu".into(),
            is_power_plane: false,
        },
    );
    b3.layers[2].index = 2;
    b3.dominant_inner_plane_net.push(None);
    b3.rules.type_rules.via_via_inner_nm = 400_000;
    let mut drc3 = DrcEngine::new(&b3);
    let mut v1 = via(1, 3_000_000);
    let mut v2 = via(2, 3_750_000);
    v1.bottom_layer = 2;
    v2.bottom_layer = 2;
    // dr(150) + vr(250) + 400 = 800 um required; 750 um must fail!
    assert!(!try_commit_geometry(&mut drc3, &[], &[v1, v2]));
}
