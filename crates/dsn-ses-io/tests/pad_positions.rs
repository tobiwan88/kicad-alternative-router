use dsn_ses_io::dsn::{parse_dsn, transform_image_point};
use serde::Deserialize;
use std::collections::HashMap;
use std::path::Path;

#[derive(Debug, Deserialize)]
struct BoardMeta {
    pads: Vec<MetaPad>,
}

#[derive(Debug, Deserialize)]
struct MetaPad {
    #[serde(rename = "ref")]
    reference: String,
    pad_num: String,
    x_nm: i64,
    y_nm: i64,
}

fn check_board(name: &str, dir: &str) {
    let dsn_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(dir)
        .join("unrouted.dsn");
    let meta_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(dir)
        .join("board_meta.json");
    if !dsn_path.exists() || !meta_path.exists() {
        eprintln!(
            "skipping {name}: missing fixtures at {}",
            dsn_path.display()
        );
        return;
    }

    let dsn_text = std::fs::read_to_string(&dsn_path).unwrap();
    let dsn = parse_dsn(&dsn_text).unwrap();
    let meta: BoardMeta =
        serde_json::from_str(&std::fs::read_to_string(&meta_path).unwrap()).unwrap();

    // Build DSN pad coordinate map: (ref, pin_num) -> list of (x_nm, y_nm)
    let mut dsn_pads: HashMap<(String, String), Vec<(i64, i64)>> = HashMap::new();
    for pl in &dsn.placements {
        let img = dsn.images.get(&pl.component).unwrap_or_else(|| {
            panic!(
                "{name}: missing image `{}` for {}",
                pl.component, pl.reference
            )
        });
        for pin in &img.pins {
            let (bx, by) = transform_image_point(pin.x_nm, pin.y_nm, pl);
            // KiCad disambiguates duplicate pad names with `@1`, `@2`, etc.
            let base_pin = pin.pin_num.split('@').next().unwrap_or(&pin.pin_num);
            dsn_pads
                .entry((pl.reference.clone(), base_pin.to_string()))
                .or_default()
                .push((bx, by));
        }
    }

    let mut checked = 0usize;
    let mut max_err = 0i64;
    let mut worst = String::new();
    let mut missing = 0usize;
    for mp in &meta.pads {
        if mp.pad_num.is_empty() {
            continue;
        }
        let key = (mp.reference.clone(), mp.pad_num.clone());
        let Some(cands) = dsn_pads.get(&key) else {
            missing += 1;
            eprintln!("  [{name}] missing pad {}:{}", mp.reference, mp.pad_num);
            continue;
        };
        let err = cands
            .iter()
            .map(|&(dx, dy)| (dx - mp.x_nm).abs().max((dy - mp.y_nm).abs()))
            .min()
            .unwrap();
        if err > max_err {
            max_err = err;
            worst = format!(
                "{}:{} dsn={:?} meta=({}, {})",
                mp.reference, mp.pad_num, cands, mp.x_nm, mp.y_nm
            );
        }
        checked += 1;
    }
    println!("[{name}] checked={checked} missing={missing} max_err={max_err} nm worst=({worst})");
    assert_eq!(missing, 0, "{name}: {missing} pads missing from DSN");
    assert!(
        max_err < 10_000,
        "{name}: pad position error {max_err} nm >= 10_000 nm ({worst})"
    );
}

#[test]
fn gate_4a_pad_positions_match_kicad() {
    check_board("tier1_2layer", "benchmarks/corpus/tier1_2layer");
    check_board("crabby_face", "benchmarks/local_boards/crabby_face");
    check_board("bunny_mainboard", "benchmarks/local_boards/bunny_mainboard");
    check_board("crabby_1s", "benchmarks/local_boards/crabby_1s");
}
