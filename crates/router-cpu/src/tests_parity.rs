use crate::config::{BackendMode, RouterConfig};
use crate::phase6::Phase6Config;
use crate::portfolio::route_board;
use dsn_ses_io::parse_dsn;
use grid_core::BoardIR;

fn fnv1a_step(mut hash: u64, val: u64) -> u64 {
    for b in val.to_le_bytes() {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

fn parity_board() -> BoardIR {
    let dsn = r#"
    (pcb parity_4l
      (resolution um 10)
      (structure
        (layer F.Cu (type signal))
        (layer In1.Cu (type power))
        (layer In2.Cu (type power))
        (layer B.Cu (type signal))
        (boundary (path pcb 0 0 0 30000 0 30000 -20000 0 -20000 0 0))
        (rule (width 200) (clearance 150))
      )
      (library
        (image P (pin P1 1 0 0))
        (padstack P1 (shape (circle F.Cu 600)))
        (padstack V1 (shape (circle F.Cu 500)) (shape (circle B.Cu 500)) (hole 250))
      )
      (placement
        (component P (place A1 3000 -4000 front 0))
        (component P (place A2 25000 -16000 front 0))
        (component P (place B1 3000 -16000 front 0))
        (component P (place B2 25000 -4000 front 0))
        (component P (place C1 14000 -3000 front 0))
        (component P (place C2 14000 -17000 front 0))
        (component P (place D1 6000 -10000 front 0))
        (component P (place D2 22000 -10000 front 0))
        (component P (place G1 3000 -10000 front 0))
        (component P (place G2 27000 -10000 front 0))
      )
      (network
        (net SIG_A (pins A1-1 A2-1))
        (net SIG_B (pins B1-1 B2-1))
        (net SIG_C (pins C1-1 C2-1))
        (net SIG_D (pins D1-1 D2-1))
        (net GND (pins G1-1 G2-1))
      )
    )
    "#;
    let parsed = parse_dsn(dsn).expect("valid parity DSN");
    BoardIR::from_dsn_with_wiring(&parsed, None, None, true)
}

fn dense_parity_board() -> BoardIR {
    let mut placements = String::new();
    let mut nets_dsn = String::new();
    for i in 0..8 {
        let ly = -3000 - i * 2500;
        let ry = -3000 - (7 - i) * 2500;
        placements.push_str(&format!(
            "(component P (place L{i} 3000 {ly} front 0))\n(component P (place R{i} 27000 {ry} front 0))\n"
        ));
        nets_dsn.push_str(&format!("(net SIG_{i} (pins L{i}-1 R{i}-1))\n"));
    }
    for i in 0..4 {
        let x = 9000 + i * 4000;
        placements.push_str(&format!(
            "(component P (place T{i} {x} -3000 front 0))\n(component P (place B{i} {x} -21000 front 0))\n"
        ));
        nets_dsn.push_str(&format!("(net VERT_{i} (pins T{i}-1 B{i}-1))\n"));
    }
    let dsn = format!(
        r#"
    (pcb dense_parity_4l
      (resolution um 10)
      (structure
        (layer F.Cu (type signal))
        (layer In1.Cu (type power))
        (layer In2.Cu (type power))
        (layer B.Cu (type signal))
        (boundary (path pcb 0 0 0 30000 0 30000 -24000 0 -24000 0 0))
        (rule (width 200) (clearance 150))
      )
      (library
        (image P (pin P1 1 0 0))
        (padstack P1 (shape (circle F.Cu 600)))
        (padstack V1 (shape (circle F.Cu 500)) (shape (circle B.Cu 500)) (hole 250))
      )
      (placement
{placements}      )
      (network
{nets_dsn}      )
    )
    "#
    );
    let parsed = parse_dsn(&dsn).expect("valid dense parity DSN");
    BoardIR::from_dsn_with_wiring(&parsed, None, None, true)
}

#[test]
fn flags_off_parity() {
    check_parity(
        parity_board(),
        Phase6Config::off(),
        (32, 8, 0xc431_9fff_887e_9a2e, 0x0109_4eba_1b56_4184),
    );
}

#[test]
fn default_phase6_parity() {
    check_parity(
        parity_board(),
        Phase6Config::default(),
        (32, 8, 0xc431_9fff_887e_9a2e, 0x0109_4eba_1b56_4184),
    );
}

#[test]
fn flags_off_parity_dense() {
    check_parity(
        dense_parity_board(),
        Phase6Config::off(),
        (83, 19, 0x4324_f8ef_b98f_ad51, 0x41bd_d10c_d7f4_19b8),
    );
}

#[test]
fn exact_stamps_parity_dense() {
    check_parity(
        dense_parity_board(),
        Phase6Config {
            exact_stamps: true,
            ..Phase6Config::off()
        },
        (83, 19, 0x9792_de52_021f_4c8d, 0x0192_bcc1_e728_dcb8),
    );
}

fn check_parity(board: BoardIR, phase6: Phase6Config, expected: (usize, usize, u64, u64)) {
    let cfg = RouterConfig {
        threads: 1,
        portfolio_size: 1,
        backend: BackendMode::Cpu,
        phase6,
        ..Default::default()
    };
    let res = route_board(&board, &cfg);

    let mut segs: Vec<(u32, usize, i64, i64, i64, i64, i64)> = res
        .segments
        .iter()
        .map(|s| {
            (
                s.net_id,
                s.layer_idx,
                s.ax_nm,
                s.ay_nm,
                s.bx_nm,
                s.by_nm,
                s.width_nm,
            )
        })
        .collect();
    segs.sort_unstable();

    let mut vias: Vec<(u32, i64, i64, i64, i64)> = res
        .vias
        .iter()
        .map(|v| (v.net_id, v.x_nm, v.y_nm, v.diameter_nm, v.drill_nm))
        .collect();
    vias.sort_unstable();

    let mut seg_hash = 0xcbf2_9ce4_8422_2325_u64;
    for &(n, l, ax, ay, bx, by, w) in &segs {
        for v in [
            u64::from(n),
            l as u64,
            ax as u64,
            ay as u64,
            bx as u64,
            by as u64,
            w as u64,
        ] {
            seg_hash = fnv1a_step(seg_hash, v);
        }
    }

    let mut via_hash = 0xcbf2_9ce4_8422_2325_u64;
    for &(n, x, y, d, dr) in &vias {
        for v in [u64::from(n), x as u64, y as u64, d as u64, dr as u64] {
            via_hash = fnv1a_step(via_hash, v);
        }
    }

    assert_eq!((segs.len(), vias.len(), seg_hash, via_hash), expected);
    assert_eq!(res.metrics.internal_drc_violations, 0);
    assert_eq!(res.metrics.unrouted_tasks, 0);
}

fn mask_run(board: &BoardIR, enabled: bool, rounds: usize) -> crate::RouteMetrics {
    let cfg = RouterConfig {
        threads: 1,
        portfolio_size: 1,
        backend: BackendMode::Cpu,
        phase6: Phase6Config {
            fixed_rounds: Some(rounds),
            final_masks: enabled,
            ..Phase6Config::off()
        },
        ..Default::default()
    };
    route_board(board, &cfg).metrics
}

#[test]
fn final_masks_respect_short_round_limits() {
    let board = dense_parity_board();
    let pending = |enabled, rounds| mask_run(&board, enabled, rounds).phase6.final_mask_pending;
    assert_eq!(pending(false, 1), 0);
    assert_eq!(pending(true, 0), 0);
    assert!(pending(true, 1) > 0);
}

#[test]
fn final_masks_reach_pending_tasks_before_a_stall_exit() {
    use crate::escape::tests::{ball_grid, board};

    let mut pads = ball_grid(2, 2_000_000, 200_000);
    pads.truncate(2);
    pads[1].net_id = pads[0].net_id;
    let mut board = board(2, (500_000, 250_000), pads);
    let (_, bottom, _, top) = board.bbox_nm;
    let (a, b) = (5_800_000, 6_200_000);
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: u64::MAX,
        block_tracks: true,
        block_vias: true,
        polygon_nm: vec![(a, bottom), (b, bottom), (b, top), (a, top)],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (a, bottom, b, top),
        is_board_cutout: false,
        clearance_nm: 0,
    });
    let metrics = mask_run(&board, true, 18);
    assert_eq!(metrics.repair_rounds, 13);
    assert_eq!(metrics.phase6.final_mask_pending, 1);
    assert_eq!(metrics.internal_drc_violations, 0);
}
