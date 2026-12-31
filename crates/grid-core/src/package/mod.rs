//! Pad-array lattice detection for BGA-style area arrays and QFN-style
//! perimeter rows. Any failed fit yields no array (safe legacy fallback).
//! `pitch_nm`/`origin_nm` are board-axis (x, y) values with cells as
//! `(ix, iy)` from the board-minimum corner; `pad_ids[i]` sits at `cells[i]`.

mod lattice;
mod perimeter;
mod rows;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_perimeter;
#[cfg(test)]
mod tests_rows;

use crate::ir::BoardIR;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArrayKind {
    Area,
    Perimeter,
    Rows,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PadArray {
    pub kind: ArrayKind,
    pub pad_ids: Vec<usize>,
    pub origin_nm: (i64, i64),
    pub axis_deg: f64,
    pub pitch_nm: (i64, i64),
    pub cells: Vec<(i32, i32)>,
}

impl PadArray {
    /// Number of distinct boundary edges containing strictly non-corner cells.
    /// Distinguishes 2-sided SOIC/TSSOP (`2`) from 3-/4-sided QFN/QFP/LGA (`3..=4`).
    pub fn populated_sides(&self) -> usize {
        if self.cells.is_empty() {
            return 0;
        }
        let max_x = self.cells.iter().map(|c| c.0).max().unwrap_or(0);
        let max_y = self.cells.iter().map(|c| c.1).max().unwrap_or(0);
        let top = max_x >= 2
            && self
                .cells
                .iter()
                .any(|&(x, y)| y == 0 && x > 0 && x < max_x);
        let bot = max_x >= 2
            && self
                .cells
                .iter()
                .any(|&(x, y)| y == max_y && x > 0 && x < max_x);
        let left = max_y >= 2
            && self
                .cells
                .iter()
                .any(|&(x, y)| x == 0 && y > 0 && y < max_y);
        let right = max_y >= 2
            && self
                .cells
                .iter()
                .any(|&(x, y)| x == max_x && y > 0 && y < max_y);
        usize::from(top) + usize::from(bot) + usize::from(left) + usize::from(right)
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct PadPt {
    pub id: usize,
    pub x: f64,
    pub y: f64,
    pub angle: f64,
    pub layer_mask: u64,
    pub through: bool,
    pub size_nm: (i64, i64),
}

pub fn detect_arrays(board: &BoardIR) -> Vec<PadArray> {
    // Consecutive runs of identical non-empty reference (PadIR has no
    // footprint UUID). Wildcard refs (REF**) merge distinct parts: unsafe.
    let mut runs: Vec<(String, Vec<PadPt>)> = Vec::new();
    for p in &board.pads {
        if p.reference.is_empty() {
            runs.push((String::new(), Vec::new()));
            continue;
        }
        let pt = PadPt {
            id: p.id,
            x: p.x_nm as f64,
            y: p.y_nm as f64,
            angle: p.angle_deg,
            layer_mask: p.layer_mask,
            through: p.is_through_hole,
            size_nm: (2 * p.hx_nm, 2 * p.hy_nm),
        };
        match runs.last_mut() {
            Some((r, pts)) if *r == p.reference => pts.push(pt),
            _ => runs.push((p.reference.clone(), vec![pt])),
        }
    }
    let mut out = Vec::new();
    for (reference, pts) in &runs {
        if reference.contains('*') || pts.len() < 12 {
            continue;
        }
        let mut by_side: BTreeMap<u64, Vec<PadPt>> = BTreeMap::new();
        for pt in pts {
            if pt.through || pt.layer_mask.count_ones() != 1 {
                continue;
            }
            by_side.entry(pt.layer_mask).or_default().push(*pt);
        }
        for (_, group) in by_side {
            if let Some(a) = lattice::fit_area(&group) {
                out.push(a);
            } else if let Some(a) = perimeter::fit_perimeter(&group) {
                out.push(a);
            } else if let Some(a) = rows::fit_rows(&group) {
                out.push(a);
            }
        }
    }
    out
}
