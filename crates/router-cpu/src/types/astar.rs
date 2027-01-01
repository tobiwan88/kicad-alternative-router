use super::HeapEntry;
use std::cell::RefCell;
use std::collections::BinaryHeap;
use std::collections::HashMap;
use std::collections::HashSet;

pub(crate) struct AStarScratch {
    pub(crate) g_score: Vec<u32>,
    pub(crate) parent: Vec<u32>,
    pub(crate) seen_gen: Vec<u32>,
    pub(crate) closed_gen: Vec<u32>,
    pub(crate) gen: u32,
    pub(crate) expanded: usize,
    pub(crate) heap: BinaryHeap<HeapEntry>,
    pub(crate) exact_stamps: bool,
    pub(crate) strict_boundary: bool,
    pub(crate) release_start: bool,
    pub(crate) dyn_stamp: Vec<u32>,
    pub(crate) dyn_via_stamp: Vec<u32>,
    pub(crate) dyn_gen: u32,
    pub(crate) goal_stamp: Vec<u32>,
    pub(crate) goal_gen: u32,
    pub(crate) ban_stamp: Vec<u32>,
    pub(crate) ban_via_stamp: Vec<u32>,
    pub(crate) ban_gen: u32,
    /// Extra goal cells stamped by `astar_hard_blocked` in addition to tap ports
    /// (Steiner same-net goal tapping / connectivity rescue). Cleared by callers.
    pub(crate) steiner_goals: Vec<usize>,
    /// Pad ids whose tap ports / connected copper form the goal component in
    /// `final_connectivity_rescue` (component B). Empty for ordinary tasks,
    /// where the goal component is just the destination pad. Cleared by callers.
    pub(crate) steiner_goal_pads: Vec<usize>,
    pub(crate) dead_access: HashSet<usize>,
    pub(crate) goal_extra: HashMap<usize, u32>,
}

impl AStarScratch {
    pub(crate) fn new(total_cells: usize, plane_cells: usize) -> Self {
        Self {
            // A seen cell always gets a score and parent before it enters the heap.
            g_score: vec![0; total_cells],
            parent: vec![0; total_cells],
            seen_gen: vec![0; total_cells],
            closed_gen: vec![0; total_cells],
            gen: 0,
            expanded: 0,
            heap: BinaryHeap::with_capacity(4096),
            exact_stamps: false,
            strict_boundary: false,
            release_start: false,
            dyn_stamp: vec![0; total_cells],
            dyn_via_stamp: vec![0; plane_cells],
            dyn_gen: 0,
            goal_stamp: vec![0; total_cells],
            goal_gen: 0,
            ban_stamp: vec![0; total_cells],
            ban_via_stamp: vec![0; plane_cells],
            ban_gen: 0,
            steiner_goals: Vec::new(),
            steiner_goal_pads: Vec::new(),
            dead_access: HashSet::new(),
            goal_extra: HashMap::new(),
        }
    }

    pub(crate) fn next_gen(&mut self) -> u32 {
        self.heap.clear();
        self.expanded = 0;
        advance(&mut self.gen, [&mut self.seen_gen, &mut self.closed_gen])
    }

    pub(crate) fn next_goal_gen(&mut self) -> u32 {
        advance(&mut self.goal_gen, [&mut self.goal_stamp])
    }

    pub(crate) fn next_dyn_gen(&mut self) -> u32 {
        advance(
            &mut self.dyn_gen,
            [&mut self.dyn_stamp, &mut self.dyn_via_stamp],
        )
    }

    pub(crate) fn next_ban_gen(&mut self) -> u32 {
        advance(
            &mut self.ban_gen,
            [&mut self.ban_stamp, &mut self.ban_via_stamp],
        )
    }

    #[inline]
    pub(crate) fn close(&mut self, idx: usize) -> bool {
        if self.closed_gen[idx] == self.gen {
            return false;
        }
        self.closed_gen[idx] = self.gen;
        self.expanded += 1;
        true
    }
}

// Zero means unused. Fresh stamps are already zero, only wraparound can alias a prior search.
fn advance<const N: usize>(epoch: &mut u32, stamps: [&mut [u32]; N]) -> u32 {
    if *epoch == u32::MAX {
        for stamp in stamps {
            stamp.fill(0);
        }
        *epoch = 0;
    }
    *epoch += 1;
    *epoch
}

thread_local! {
    static TLS_SCRATCH: RefCell<Option<(usize, usize, AStarScratch)>> = const { RefCell::new(None) };
}

pub(crate) fn with_tls_scratch<R>(
    total_cells: usize,
    plane_cells: usize,
    f: impl FnOnce(&mut AStarScratch) -> R,
) -> R {
    TLS_SCRATCH.with(|cell| {
        let mut guard = cell.borrow_mut();
        let need_new = match guard.as_ref() {
            Some((tc, pc, _)) => *tc != total_cells || *pc != plane_cells,
            None => true,
        };
        if need_new {
            *guard = Some((
                total_cells,
                plane_cells,
                AStarScratch::new(total_cells, plane_cells),
            ));
        }
        let (_, _, scratch) = guard.as_mut().unwrap();
        f(scratch)
    })
}

#[test]
fn epoch_wrap_resets_only_the_associated_stamps() {
    let mut sc = AStarScratch::new(4, 2);
    sc.next_gen();
    sc.next_goal_gen();
    sc.next_dyn_gen();
    sc.next_ban_gen();
    sc.seen_gen[3] = 1;
    assert!(sc.close(3));
    assert!(!sc.close(3));
    assert_eq!(sc.expanded, 1);
    sc.goal_stamp[2] = 1;
    sc.dyn_stamp[3] = 1;
    sc.dyn_via_stamp[1] = 1;
    sc.ban_stamp[3] = 1;
    sc.ban_via_stamp[1] = 1;

    sc.gen = u32::MAX;
    assert_eq!(sc.next_gen(), 1);
    assert_eq!(sc.expanded, 0);
    assert_eq!(sc.seen_gen[3], 0);
    assert!(sc.close(3));
    assert_eq!(sc.goal_stamp[2], 1);
    sc.goal_gen = u32::MAX;
    assert_eq!(sc.next_goal_gen(), 1);
    assert_eq!(sc.goal_stamp[2], 0);
    assert_eq!(sc.dyn_stamp[3], 1);
    sc.dyn_gen = u32::MAX;
    assert_eq!(sc.next_dyn_gen(), 1);
    assert_eq!((sc.dyn_stamp[3], sc.dyn_via_stamp[1]), (0, 0));
    assert_eq!(sc.ban_via_stamp[1], 1);
    sc.ban_gen = u32::MAX;
    assert_eq!(sc.next_ban_gen(), 1);
    assert_eq!((sc.ban_stamp[3], sc.ban_via_stamp[1]), (0, 0));
    assert!(!sc.close(3));
}
