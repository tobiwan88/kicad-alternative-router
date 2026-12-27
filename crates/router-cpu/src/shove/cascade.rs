use super::*;
use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::post::is_via_in_smd_pad;
use crate::window_opt::metal_dispatch::within_via_budget;
use drc_check::DrcEngine;
use std::collections::BTreeMap;
use ShoveFail::*;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Id {
    Via(usize),
    Segment(usize),
}
use Id::*;

impl Id {
    fn get(self, d: &DrcEngine) -> Result<Copper, ShoveFail> {
        match self {
            Via(i) => d.vias[i].clone().map(Copper::Via),
            Segment(i) => d.segs[i].clone().map(Copper::Segment),
        }
        .ok_or(Fixed)
    }
}

struct Search<'a> {
    env: &'a ShoveEnv<'a>,
    limits: &'a ShoveLimits,
    intruder: &'a [Copper],
    stats: ShoveStats,
    moved: BTreeMap<Id, u16>,
    before: BTreeMap<NetId, NetPartition>,
}

type Pending = BTreeMap<Id, (u16, Vec<Copper>)>;

impl Search<'_> {
    fn charge(&mut self) -> Result<(), ShoveFail> {
        if self.stats.queries >= self.limits.max_queries {
            return Err(Budget);
        }
        self.stats.queries += 1;
        Ok(())
    }

    fn allowed(&self, c: &Copper) -> bool {
        let rules = self.env.constraints;
        let b = self.env.board;
        match c {
            Copper::Segment(s) => {
                s.layer_idx < b.num_layers() && rules.is_layer_allowed(s.net_id, s.layer_idx)
            }
            Copper::Via(v) => {
                let nl = b.num_layers();
                nl > 0
                    && rules.is_via_allowed(v.net_id)
                    && v.top_layer < nl
                    && !b.rules.dru_disallowed_via_nets.contains(&v.net_id)
                    && (v.top_layer.min(v.bottom_layer).min(nl - 1)
                        ..=v.top_layer.max(v.bottom_layer).min(nl - 1))
                        .all(|l| rules.is_layer_allowed(v.net_id, l))
                    && (self.env.allow_via_in_pad
                        || !is_via_in_smd_pad(b, v.x_nm, v.y_nm, v.diameter_nm))
            }
        }
    }

    fn scan(&mut self, d: &mut DrcEngine) -> Result<Pending, ShoveFail> {
        let mut pending = Pending::new();
        let mut sources: Vec<_> = self.intruder.iter().cloned().map(|c| (0, c)).collect();
        for (&id, &depth) in &self.moved {
            sources.push((depth, id.get(d)?))
        }
        for (depth, c) in sources {
            if c.net() == 0 || !self.allowed(&c) {
                return Err(Fixed);
            }
            self.charge()?;
            let hits = match &c {
                Copper::Segment(s) => d.find_all_segment_conflicts(s, None),
                Copper::Via(v) => d.find_all_via_conflicts(v, None),
            };
            for (s, v, _) in hits {
                let id = match (s, v) {
                    (Some(i), _) if i >= d.fixed_seg_count => Segment(i),
                    (_, Some(i)) if i >= d.fixed_via_count => Via(i),
                    _ => return Err(Fixed),
                };
                if self.moved.contains_key(&id) {
                    return Err(Displacement);
                }
                let net = id.get(d)?.net();
                if net == 0 {
                    return Err(Fixed);
                }
                if self.env.protected_nets.contains(&net) {
                    return Err(Protected);
                }
                let entry = pending.entry(id).or_insert_with(|| (depth + 1, Vec::new()));
                entry.0 = entry.0.min(depth + 1);
                entry.1.push(c.clone());
            }
        }
        Ok(pending)
    }

    fn replace(
        &mut self,
        t: &mut DrcTxn,
        id: usize,
        s: SegmentIR,
        pieces: Vec<SegmentIR>,
        depth: u16,
    ) {
        t.remove_segment(id);
        let ids = pieces
            .into_iter()
            .map(|p| {
                let new = t.add_segment(p);
                self.moved.insert(Segment(new), depth);
                new
            })
            .collect();
        self.stats.segments.push((id, s, ids));
        self.stats.moved_segs += 1;
    }

    fn push_via(
        &mut self,
        t: &mut DrcTxn,
        id: usize,
        v: &ViaIR,
        causes: &[Copper],
        depth: u16,
    ) -> Result<Pending, ShoveFail> {
        let ends = via::attached(t.query(), v)?;
        if ends
            .iter()
            .any(|(i, _, _)| self.moved.contains_key(&Segment(*i)))
        {
            return Err(Displacement);
        }
        if self.count() + 1 + ends.len() > self.limits.max_moved as usize {
            return Err(Budget);
        }
        let sp = t.savepoint();
        let old = self.moved.clone();
        let n = self.stats.moved_segs;
        let mut failure = Displacement;
        let sites = via::candidates(v, causes, self.env.board, self.limits.max_disp_nm);
        let fallback = self.limits.alternate_bend && !ends.is_empty();
        let bends = std::iter::once(false).chain(fallback.then_some(true));
        for (next, axial_first) in bends.flat_map(|bend| sites.iter().map(move |next| (next, bend)))
        {
            t.remove_via(id);
            let new = t.add_via(next.clone());
            self.moved.insert(Via(new), depth);
            for (i, s, a) in &ends {
                let pieces = via::follow(self.env.board, s, *a, next, axial_first);
                self.replace(t, *i, s.clone(), pieces, depth);
            }
            match self.scan(t.query()) {
                Ok(pending)
                    if pending
                        .values()
                        .any(|(level, _)| *level > self.limits.depth as u16) =>
                {
                    failure = Depth
                }
                Ok(pending)
                    if !pending.is_empty()
                        && self.count() + 1 >= self.limits.max_moved as usize =>
                {
                    failure = Budget
                }
                Ok(_)
                    if NetPartition::of(
                        self.env.board,
                        t.query(),
                        v.net_id,
                        ContactMode::Exact,
                    ) != self.before[&v.net_id] =>
                {
                    failure = Partition
                }
                Ok(pending) => {
                    self.stats.vias.push((id, new));
                    self.stats.moved_vias += 1;
                    return Ok(pending);
                }
                Err(Budget) => return Err(Budget),
                Err(e) => failure = e,
            }
            t.rollback_to(sp);
            self.stats.segments.truncate(n);
            self.stats.moved_segs = n;
            self.moved.clone_from(&old);
        }
        Err(failure)
    }

    fn count(&self) -> usize {
        self.stats.moved_segs + self.stats.moved_vias
    }

    fn verify(&mut self, t: &mut DrcTxn) -> Result<(), ShoveFail> {
        let mut vias: BTreeMap<_, Vec<_>> = BTreeMap::new();
        for c in self.intruder {
            if let Copper::Via(v) = c {
                vias.entry(v.net_id).or_default().push(v.clone())
            }
        }
        for (&net, part) in &self.before {
            if NetPartition::of(self.env.board, t.query(), net, ContactMode::Exact) != *part {
                return Err(Partition);
            }
            vias.entry(net).or_default();
        }
        for (net, vs) in vias {
            if !within_via_budget(t.query(), self.env.constraints, net, &vs) {
                return Err(Budget);
            }
        }
        // Check the route against itself too, including drill spacing.
        let sp = t.savepoint();
        for c in self.intruder {
            self.charge()?;
            match c {
                Copper::Segment(s) if t.query().is_segment_legal(s, None) => {
                    t.add_segment(s.clone());
                }
                Copper::Via(v) if t.query().is_via_legal(v, None) => {
                    t.add_via(v.clone());
                }
                _ => return Err(Fixed),
            }
        }
        t.rollback_to(sp);
        Ok(())
    }
}

pub(super) fn run(
    t: &mut DrcTxn,
    env: &ShoveEnv,
    intruder: &[Copper],
    limits: &ShoveLimits,
) -> Result<ShoveStats, ShoveFail> {
    let mut search = Search {
        env,
        intruder,
        limits,
        stats: ShoveStats::default(),
        moved: BTreeMap::new(),
        before: BTreeMap::new(),
    };
    let mut pending = search.scan(t.query())?;
    while let Some((id, (depth, causes))) = pending
        .into_iter()
        .min_by_key(|(id, (depth, _))| (*depth, *id))
    {
        if depth > limits.depth as u16 {
            return Err(Depth);
        }
        if search.count() >= limits.max_moved as usize {
            return Err(Budget);
        }
        let copper = id.get(t.query())?;
        let net = copper.net();
        if net == 0 {
            return Err(Fixed);
        }
        search
            .before
            .entry(net)
            .or_insert_with(|| NetPartition::of(env.board, t.query(), net, ContactMode::Exact));
        pending = match (id, copper) {
            (Segment(i), Copper::Segment(s)) => {
                let pieces = segment::push(&s, &causes, env.board, limits.max_disp_nm)?;
                search.replace(t, i, s, pieces, depth);
                search.scan(t.query())?
            }
            (Via(i), Copper::Via(v)) => search.push_via(t, i, &v, &causes, depth)?,
            _ => return Err(Fixed),
        };
    }
    search.verify(t)?;
    Ok(search.stats)
}
