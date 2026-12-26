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
    let board = parity_board();
    let cfg = RouterConfig {
        threads: 1,
        portfolio_size: 1,
        backend: BackendMode::Cpu,
        phase6: Phase6Config::default(),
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

    assert_eq!(segs.len(), 32);
    assert_eq!(vias.len(), 8);
    assert_eq!(seg_hash, 0xc431_9fff_887e_9a2e);
    assert_eq!(via_hash, 0x0109_4eba_1b56_4184);
    assert_eq!(res.metrics.internal_drc_violations, 0);
    assert_eq!(res.metrics.unrouted_tasks, 0);
}

#[test]
fn flags_off_parity_dense() {
    let board = dense_parity_board();
    let cfg = RouterConfig {
        threads: 1,
        portfolio_size: 1,
        backend: BackendMode::Cpu,
        phase6: Phase6Config::default(),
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
    assert_eq!(segs.len(), 83);
    assert_eq!(vias.len(), 19);
    assert_eq!(seg_hash, 0x4324_f8ef_b98f_ad51);
    assert_eq!(via_hash, 0x41bd_d10c_d7f4_19b8);
    assert_eq!(res.metrics.internal_drc_violations, 0);
    assert_eq!(res.metrics.unrouted_tasks, 0);
}
