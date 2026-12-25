use crate::ir::NetId;

/// Direction-aware, net-owner-aware 3W crosstalk occupancy per `(layer, y, x)`.
#[derive(Debug, Clone)]
pub struct CrosstalkField {
    pub width: usize,
    pub height: usize,
    pub layers: usize,
    pub h_occ: Vec<u16>,
    pub v_occ: Vec<u16>,
    pub h_owner: Vec<u32>,
    pub v_owner: Vec<u32>,
}

impl CrosstalkField {
    pub fn new(width: usize, height: usize, layers: usize) -> Self {
        let n = width * height * layers;
        Self {
            width,
            height,
            layers,
            h_occ: vec![0; n],
            v_occ: vec![0; n],
            h_owner: vec![0; n],
            v_owner: vec![0; n],
        }
    }

    pub fn clear(&mut self) {
        self.h_occ.fill(0);
        self.v_occ.fill(0);
        self.h_owner.fill(0);
        self.v_owner.fill(0);
    }

    #[inline]
    fn idx(&self, x: usize, y: usize, l: usize) -> Option<usize> {
        (x < self.width && y < self.height && l < self.layers)
            .then(|| (l * self.height + y) * self.width + x)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn stamp_step(
        &mut self,
        x: usize,
        y: usize,
        l: usize,
        is_horizontal: bool,
        net_id: NetId,
        radius_cells: i32,
        weight: u16,
        add: bool,
    ) {
        let r = radius_cells.max(0);
        for d in -r..=r {
            let (nx, ny) = if is_horizontal {
                (x as i32, y as i32 + d)
            } else {
                (x as i32 + d, y as i32)
            };
            if nx < 0 || ny < 0 {
                continue;
            }
            let Some(i) = self.idx(nx as usize, ny as usize, l) else {
                continue;
            };
            let delta = weight.saturating_mul((r + 1 - d.abs()).max(1) as u16);
            if is_horizontal {
                if add {
                    self.h_occ[i] = self.h_occ[i].saturating_add(delta);
                    if self.h_owner[i] == 0 {
                        self.h_owner[i] = net_id;
                    } else if self.h_owner[i] != net_id {
                        self.h_owner[i] = u32::MAX;
                    }
                } else {
                    self.h_occ[i] = self.h_occ[i].saturating_sub(delta);
                    if self.h_occ[i] == 0 {
                        self.h_owner[i] = 0;
                    }
                }
            } else if add {
                self.v_occ[i] = self.v_occ[i].saturating_add(delta);
                if self.v_owner[i] == 0 {
                    self.v_owner[i] = net_id;
                } else if self.v_owner[i] != net_id {
                    self.v_owner[i] = u32::MAX;
                }
            } else {
                self.v_occ[i] = self.v_occ[i].saturating_sub(delta);
                if self.v_occ[i] == 0 {
                    self.v_owner[i] = 0;
                }
            }
        }
    }

    pub fn penalty_at(
        &self,
        x: usize,
        y: usize,
        l: usize,
        is_horizontal: bool,
        net_id: NetId,
    ) -> u32 {
        let Some(i) = self.idx(x, y, l) else {
            return 0;
        };
        let owner = if is_horizontal {
            self.h_owner[i]
        } else {
            self.v_owner[i]
        };
        if owner == 0 || owner == net_id {
            return 0;
        }
        let occ = if is_horizontal {
            self.h_occ[i]
        } else {
            self.v_occ[i]
        };
        (occ as u32 * 3).min(48)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parallel_foreign_penalized_orthogonal_and_same_net_free() {
        let mut f = CrosstalkField::new(11, 11, 2);
        f.stamp_step(5, 5, 0, true, 1, 2, 2, true);
        assert!(f.penalty_at(5, 5, 0, true, 2) > 0);
        assert_eq!(f.penalty_at(5, 5, 0, false, 2), 0);
        assert_eq!(f.penalty_at(5, 5, 0, true, 1), 0);
        assert_eq!(f.penalty_at(5, 5, 1, true, 2), 0);
    }

    #[test]
    fn add_remove_symmetric_and_clear_resets() {
        let mut f = CrosstalkField::new(11, 11, 1);
        f.stamp_step(5, 5, 0, true, 3, 2, 4, true);
        f.stamp_step(4, 5, 0, false, 3, 1, 4, true);
        f.stamp_step(5, 5, 0, true, 3, 2, 4, false);
        f.stamp_step(4, 5, 0, false, 3, 1, 4, false);
        assert!(f.h_occ.iter().all(|&v| v == 0));
        assert!(f.v_occ.iter().all(|&v| v == 0));
        assert!(f.h_owner.iter().all(|&v| v == 0));
        assert!(f.v_owner.iter().all(|&v| v == 0));

        f.stamp_step(5, 5, 0, false, 7, 3, 9, true);
        assert!(f.v_occ.iter().any(|&v| v != 0));
        f.clear();
        assert!(f.h_occ.iter().all(|&v| v == 0));
        assert!(f.v_occ.iter().all(|&v| v == 0));
        assert!(f.h_owner.iter().all(|&v| v == 0));
        assert!(f.v_owner.iter().all(|&v| v == 0));
    }

    #[test]
    fn distance_decay_and_owner_conflict() {
        let mut f = CrosstalkField::new(11, 11, 1);
        f.stamp_step(5, 5, 0, true, 1, 2, 2, true);
        let c = 5 * 11 + 5;
        let edge = 7 * 11 + 5;
        assert_eq!(f.h_occ[c], 6);
        assert_eq!(f.h_occ[edge], 2);
        f.stamp_step(5, 5, 0, true, 2, 0, 1, true);
        assert_eq!(f.h_owner[c], u32::MAX);
        assert_eq!(f.penalty_at(5, 5, 0, true, 9), 21);
    }

    #[test]
    fn orthogonal_crossing_does_not_contaminate_owners() {
        let mut f = CrosstalkField::new(11, 11, 1);
        f.stamp_step(5, 5, 0, true, 1, 0, 2, true);
        f.stamp_step(5, 5, 0, false, 2, 0, 2, true);
        let c = 5 * 11 + 5;
        assert_eq!(f.h_owner[c], 1);
        assert_eq!(f.v_owner[c], 2);
        assert_eq!(f.penalty_at(5, 5, 0, true, 1), 0);
        assert_eq!(f.penalty_at(5, 5, 0, false, 2), 0);
        assert!(f.penalty_at(5, 5, 0, true, 2) > 0);
        assert!(f.penalty_at(5, 5, 0, false, 1) > 0);
        f.stamp_step(5, 5, 0, true, 1, 0, 2, false);
        assert_eq!(f.h_owner[c], 0);
        assert_eq!(f.v_owner[c], 2);
        assert!(f.v_occ[c] > 0);
    }
}
