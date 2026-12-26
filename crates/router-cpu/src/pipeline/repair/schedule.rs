#[derive(Default)]
pub(super) struct Schedule {
    last_tried: Vec<usize>,
    sequence: usize,
    signal_first: bool,
}

impl Schedule {
    pub(super) fn new(task_count: usize) -> Self {
        Self {
            last_tried: vec![0; task_count],
            ..Self::default()
        }
    }

    pub(super) fn order(&self, pending: &mut [usize], is_plane: impl Fn(usize) -> bool) {
        pending.sort_by_key(|&tid| self.last_tried[tid]);
        let (planes, signals): (Vec<_>, Vec<_>) =
            pending.iter().copied().partition(|&tid| is_plane(tid));
        let mut planes = planes.into_iter();
        let mut signals = signals.into_iter();
        // Rotate the first slot if only a plane fit in the preceding round.
        let offset = usize::from(self.signal_first);
        for (slot, tid) in pending.iter_mut().enumerate() {
            let next = if slot % 4 == offset {
                planes.next().or_else(|| signals.next())
            } else {
                signals.next().or_else(|| planes.next())
            };
            if let Some(id) = next {
                *tid = id;
            }
        }
    }

    pub(super) fn tried(&mut self, tid: usize, slot: usize, plane: bool) {
        self.sequence += 1;
        self.last_tried[tid] = self.sequence;
        self.signal_first = slot == 0 && plane;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn t37_tiny_rounds_reach_every_signal_and_plane() {
        for cap in 1..=4 {
            let mut schedule = Schedule::new(12);
            let mut pending: Vec<_> = (0..12).collect();
            let plane = |tid| tid >= 9;
            for _ in 0..18 {
                schedule.order(&mut pending, plane);
                assert!(pending[..2].iter().any(|&id| plane(id)));
                assert_eq!(pending[..4].iter().filter(|&&id| plane(id)).count(), 1);
                for (slot, &id) in pending.iter().take(cap).enumerate() {
                    schedule.tried(id, slot, plane(id));
                }
            }
            assert!(schedule.last_tried.iter().all(|&seq| seq > 0));
        }
    }
}
