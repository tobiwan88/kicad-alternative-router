use super::AccessGeom;
use super::Candidate;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use std::cmp::Reverse;
use std::collections::BTreeSet;
use std::collections::HashMap;

const MAX_CHAIN_DEPTH: usize = 3;
const MAX_PAIR_OPTIONS: usize = 16;
/// Coarser than placement jitter, finer than any supported pitch.
const RING_UNIT_NM: i64 = 200_000;

pub(crate) struct AssignInput<'a> {
    /// Per slot, cheapest first.
    pub(crate) cands: &'a [Vec<Candidate>],
    /// Slot pairs that receive two sites or none.
    pub(crate) groups: &'a [[usize; 2]],
    pub(crate) board: &'a BoardIR,
}

/// One site per slot of a unit: `(slot, candidate index)`.
type SiteChoice = Vec<(usize, usize)>;

/// A slot or an atomic slot pair, with its usable choices in preference order.
struct Unit {
    choices: Vec<SiteChoice>,
    rank: (usize, Reverse<i64>, usize),
}

struct Placed {
    choice: usize,
    seg_ids: Vec<usize>,
    via_ids: Vec<usize>,
}

struct Assigner<'a> {
    cands: &'a [Vec<Candidate>],
    units: Vec<Unit>,
    placed: Vec<Option<Placed>>,
    drc: DrcEngine<'a>,
    seg_unit: HashMap<usize, usize>,
    via_unit: HashMap<usize, usize>,
}

/// Units whose copper conflicts with `geom`; `None` when static copper does.
fn conflicting_units(
    drc: &mut DrcEngine,
    geom: &AccessGeom,
    seg_unit: &HashMap<usize, usize>,
    via_unit: &HashMap<usize, usize>,
) -> Option<BTreeSet<usize>> {
    let mut hits = drc.find_all_via_conflicts(&geom.via, None);
    for s in &geom.segs {
        hits.extend(drc.find_all_segment_conflicts(s, None));
    }
    hits.iter()
        .map(|(sid, vid, _)| match (sid, vid) {
            (Some(s), _) => seg_unit.get(s).copied(),
            (None, Some(v)) => via_unit.get(v).copied(),
            (None, None) => None,
        })
        .collect()
}

fn sites_compatible(drc: &mut DrcEngine, a: &AccessGeom, b: &AccessGeom) -> bool {
    let vid = drc.add_via(a.via.clone());
    let sids: Vec<usize> = a.segs.iter().map(|s| drc.add_segment(s.clone())).collect();
    let ok = drc.is_via_legal(&b.via, None) && b.segs.iter().all(|s| drc.is_segment_legal(s, None));
    sids.into_iter().for_each(|sid| drc.remove_segment(sid));
    drc.remove_via(vid);
    ok
}

fn pair_choices(
    drc: &mut DrcEngine,
    cands: &[Vec<Candidate>],
    a: usize,
    b: usize,
) -> Vec<SiteChoice> {
    let mut combos: Vec<(u64, usize, usize)> = Vec::new();
    for (ia, ca) in cands[a].iter().enumerate() {
        for (ib, cb) in cands[b].iter().enumerate() {
            combos.push((u64::from(ca.cost) + u64::from(cb.cost), ia, ib));
        }
    }
    combos.sort_unstable();
    combos
        .into_iter()
        .filter(|&(_, ia, ib)| sites_compatible(drc, &cands[a][ia].geom, &cands[b][ib].geom))
        .take(MAX_PAIR_OPTIONS)
        .map(|(_, ia, ib)| vec![(a, ia), (b, ib)])
        .collect()
}

/// Distance of each slot's pad from the edge of its own part, in ring units.
fn ring_depths(input: &AssignInput<'_>) -> Vec<i64> {
    let pad_of = |c: &Vec<Candidate>| c.first().and_then(|c| input.board.pads.get(c.geom.pad_id));
    let mut bounds: HashMap<(&str, u64), (i64, i64, i64, i64)> = HashMap::new();
    for p in input.cands.iter().filter_map(pad_of) {
        let b = bounds
            .entry((p.reference.as_str(), p.layer_mask))
            .or_insert((p.x_nm, p.y_nm, p.x_nm, p.y_nm));
        *b = (
            b.0.min(p.x_nm),
            b.1.min(p.y_nm),
            b.2.max(p.x_nm),
            b.3.max(p.y_nm),
        );
    }
    let depth = |c: &Vec<Candidate>| {
        let p = pad_of(c)?;
        let b = bounds.get(&(p.reference.as_str(), p.layer_mask))?;
        let edge = (p.x_nm - b.0)
            .min(b.2 - p.x_nm)
            .min(p.y_nm - b.1)
            .min(b.3 - p.y_nm);
        Some((edge + RING_UNIT_NM / 2) / RING_UNIT_NM)
    };
    input.cands.iter().map(|c| depth(c).unwrap_or(0)).collect()
}

fn build_units(input: &AssignInput<'_>, drc: &mut DrcEngine) -> Vec<Unit> {
    let cands = input.cands;
    let depths = ring_depths(input);
    let pad_id = |s: usize| cands[s].first().map_or(usize::MAX, |c| c.geom.pad_id);
    let mut grouped = vec![false; cands.len()];
    let mut units = Vec::new();
    for &[a, b] in input.groups {
        if a == b || a.max(b) >= cands.len() || grouped[a] || grouped[b] {
            continue;
        }
        (grouped[a], grouped[b]) = (true, true);
        units.push(Unit {
            choices: pair_choices(drc, cands, a, b),
            rank: (
                cands[a].len().min(cands[b].len()),
                Reverse(depths[a].max(depths[b])),
                pad_id(a).min(pad_id(b)),
            ),
        });
    }
    for s in (0..cands.len()).filter(|&s| !grouped[s]) {
        units.push(Unit {
            choices: (0..cands[s].len()).map(|i| vec![(s, i)]).collect(),
            rank: (cands[s].len(), Reverse(depths[s]), pad_id(s)),
        });
    }
    units.sort_by_key(|u| u.rank);
    units
}

impl Assigner<'_> {
    fn put(&mut self, unit: usize, choice: usize) {
        let mut placed = Placed {
            choice,
            seg_ids: Vec::new(),
            via_ids: Vec::new(),
        };
        for &(slot, i) in &self.units[unit].choices[choice] {
            let geom = &self.cands[slot][i].geom;
            for s in &geom.segs {
                let sid = self.drc.add_segment(s.clone());
                self.seg_unit.insert(sid, unit);
                placed.seg_ids.push(sid);
            }
            let vid = self.drc.add_via(geom.via.clone());
            self.via_unit.insert(vid, unit);
            placed.via_ids.push(vid);
        }
        self.placed[unit] = Some(placed);
    }

    fn take(&mut self, unit: usize) -> Option<usize> {
        let placed = self.placed[unit].take()?;
        for sid in placed.seg_ids {
            self.drc.remove_segment(sid);
            self.seg_unit.remove(&sid);
        }
        for vid in placed.via_ids {
            self.drc.remove_via(vid);
            self.via_unit.remove(&vid);
        }
        Some(placed.choice)
    }

    fn blockers(&mut self, unit: usize, choice: usize) -> Option<BTreeSet<usize>> {
        let mut out = BTreeSet::new();
        for &(slot, i) in &self.units[unit].choices[choice] {
            let geom = &self.cands[slot][i].geom;
            out.extend(conflicting_units(
                &mut self.drc,
                geom,
                &self.seg_unit,
                &self.via_unit,
            )?);
        }
        Some(out)
    }

    /// Places `unit`, displacing at most `budget` others in one chain. On
    /// failure every placement is as it was. `chain` holds units that must stay.
    fn place(&mut self, unit: usize, budget: usize, chain: &mut Vec<usize>) -> bool {
        let mut displaceable: Vec<(usize, usize)> = Vec::new();
        for choice in 0..self.units[unit].choices.len() {
            let Some(blockers) = self.blockers(unit, choice) else {
                continue;
            };
            match (blockers.first(), blockers.len()) {
                (None, _) => {
                    self.put(unit, choice);
                    return true;
                }
                (Some(&b), 1) if !chain.contains(&b) => displaceable.push((choice, b)),
                _ => {}
            }
        }
        if budget == 0 {
            return false;
        }
        for (choice, blocker) in displaceable {
            let Some(previous) = self.take(blocker) else {
                continue;
            };
            self.put(unit, choice);
            chain.push(unit);
            let moved = self.place(blocker, budget - 1, chain);
            chain.pop();
            if moved {
                return true;
            }
            self.take(unit);
            self.put(blocker, previous);
        }
        false
    }
}

/// Picks at most one candidate per slot such that all picks are pairwise legal.
pub(crate) fn assign_sites(input: &AssignInput<'_>) -> Vec<Option<usize>> {
    let mut drc = DrcEngine::new(input.board);
    let units = build_units(input, &mut drc);
    let mut asg = Assigner {
        cands: input.cands,
        placed: units.iter().map(|_| None).collect(),
        units,
        drc,
        seg_unit: HashMap::new(),
        via_unit: HashMap::new(),
    };
    for unit in 0..asg.units.len() {
        asg.place(unit, MAX_CHAIN_DEPTH, &mut Vec::new());
    }
    let mut out = vec![None; input.cands.len()];
    for (unit, placed) in asg.units.iter().zip(&asg.placed) {
        if let Some(p) = placed {
            for &(slot, i) in &unit.choices[p.choice] {
                out[slot] = Some(i);
            }
        }
    }
    out
}
