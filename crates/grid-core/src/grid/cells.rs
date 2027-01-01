use super::{get_bit, CrosstalkField, NetId, RoutingGrid};

impl RoutingGrid {
    #[inline]
    pub fn cell_idx(&self, x: usize, y: usize, l: usize) -> usize {
        (l * self.height + y) * self.width + x
    }

    #[inline]
    pub fn col_idx(&self, x: usize, y: usize) -> usize {
        y * self.width + x
    }

    #[inline]
    pub fn total_cells(&self) -> usize {
        self.width * self.height * self.layers
    }

    #[inline]
    pub fn cell_to_nm(&self, x: usize, y: usize) -> (i64, i64) {
        (
            self.origin_x_nm + x as i64 * self.pitch_nm,
            self.origin_y_nm + y as i64 * self.pitch_nm,
        )
    }

    #[inline]
    pub fn nm_to_cell_clamped(&self, x_nm: i64, y_nm: i64) -> (usize, usize) {
        let gx = (((x_nm - self.origin_x_nm) as f64 / self.pitch_nm as f64).round() as isize)
            .clamp(0, self.width as isize - 1) as usize;
        let gy = (((y_nm - self.origin_y_nm) as f64 / self.pitch_nm as f64).round() as isize)
            .clamp(0, self.height as isize - 1) as usize;
        (gx, gy)
    }

    #[inline]
    pub fn is_blocked(&self, x: usize, y: usize, l: usize) -> bool {
        get_bit(&self.static_obs_bits, self.cell_idx(x, y, l))
    }

    #[inline]
    pub fn is_via_blocked(&self, x: usize, y: usize) -> bool {
        get_bit(&self.via_block_bits, self.col_idx(x, y))
    }

    #[inline]
    pub fn plane_at(&self, x: usize, y: usize, l: usize) -> NetId {
        self.plane_net[self.cell_idx(x, y, l)]
    }

    #[inline]
    pub fn is_smd_via_penalized(&self, x: usize, y: usize) -> u16 {
        self.smd_via_penalty[self.col_idx(x, y)]
    }

    #[inline]
    pub fn has_solid_ref_plane(&self, x: usize, y: usize, l: usize) -> bool {
        self.ref_plane_solid[self.cell_idx(x, y, l)] != 0
    }

    /// Add crosstalk occupancy weight in a circle of `radius_cells` around `(x, y, l)`.
    #[inline]
    pub fn add_crosstalk_occ(
        &mut self,
        x: usize,
        y: usize,
        l: usize,
        radius_cells: i32,
        weight: u16,
    ) {
        let r = radius_cells.max(0);
        let r2 = r * r;
        for dy in -r..=r {
            for dx in -r..=r {
                if dx * dx + dy * dy > r2 {
                    continue;
                }
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= self.width as i32 || ny >= self.height as i32 {
                    continue;
                }
                let idx = self.cell_idx(nx as usize, ny as usize, l);
                self.crosstalk_occ[idx] = self.crosstalk_occ[idx].saturating_add(weight);
            }
        }
    }

    /// Remove crosstalk occupancy weight in the same circle `add_crosstalk_occ` stamps.
    #[inline]
    pub fn remove_crosstalk_occ(
        &mut self,
        x: usize,
        y: usize,
        l: usize,
        radius_cells: i32,
        weight: u16,
    ) {
        let r = radius_cells.max(0);
        let r2 = r * r;
        for dy in -r..=r {
            for dx in -r..=r {
                if dx * dx + dy * dy > r2 {
                    continue;
                }
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= self.width as i32 || ny >= self.height as i32 {
                    continue;
                }
                let idx = self.cell_idx(nx as usize, ny as usize, l);
                self.crosstalk_occ[idx] = self.crosstalk_occ[idx].saturating_sub(weight);
            }
        }
    }

    /// Add occupancy + clearance halo weight for a wire cell.
    #[inline]
    pub fn add_wire_occ(&mut self, x: usize, y: usize, l: usize, _class_id: usize) {
        let idx = self.cell_idx(x, y, l);
        self.occ_count[idx] = self.occ_count[idx].saturating_add(1);
    }

    #[inline]
    pub fn remove_wire_occ(&mut self, x: usize, y: usize, l: usize, _class_id: usize) {
        let idx = self.cell_idx(x, y, l);
        self.occ_count[idx] = self.occ_count[idx].saturating_sub(1);
    }

    #[inline]
    pub fn add_via_occ(&mut self, x: usize, y: usize) {
        let c = self.col_idx(x, y);
        self.via_occ_count[c] = self.via_occ_count[c].saturating_add(1);
        for l in 0..self.layers {
            let idx = self.cell_idx(x, y, l);
            self.occ_count[idx] = self.occ_count[idx].saturating_add(1);
        }
    }

    #[inline]
    pub fn remove_via_occ(&mut self, x: usize, y: usize) {
        let c = self.col_idx(x, y);
        self.via_occ_count[c] = self.via_occ_count[c].saturating_sub(1);
        for l in 0..self.layers {
            let idx = self.cell_idx(x, y, l);
            self.occ_count[idx] = self.occ_count[idx].saturating_sub(1);
        }
    }

    #[inline]
    pub fn is_pad_blocked_for(&self, class_id: usize, net_id: NetId, idx: usize) -> bool {
        let pi = self.class_to_profile[class_id.min(self.class_to_profile.len() - 1)];
        let owner = self.profile_pad_owner[pi][idx];
        owner != 0 && owner != net_id
    }

    #[inline]
    pub fn is_via_pad_blocked_for(&self, class_id: usize, net_id: NetId, col: usize) -> bool {
        let pi = self.class_to_profile[class_id.min(self.class_to_profile.len() - 1)];
        let owner = self.profile_via_owner[pi][col];
        owner != 0 && owner != net_id
    }

    /// Clone static geometry buffers with freshly zeroed dynamic PathFinder occupancy & history.
    pub fn clone_clean(&self) -> Self {
        let total_cells = self.total_cells();
        let plane_cells = self.width * self.height;
        Self {
            width: self.width,
            height: self.height,
            layers: self.layers,
            pitch_nm: self.pitch_nm,
            origin_x_nm: self.origin_x_nm,
            origin_y_nm: self.origin_y_nm,
            static_obs_bits: self.static_obs_bits.clone(),
            via_block_bits: self.via_block_bits.clone(),
            plane_net: self.plane_net.clone(),
            occ_count: vec![0u16; total_cells],
            via_occ_count: vec![0u16; plane_cells],
            hist_cost: vec![100u32; total_cells],
            via_hist_cost: vec![100u32; plane_cells],
            wire_halo_stamps: self.wire_halo_stamps.clone(),
            via_halo_stamps: self.via_halo_stamps.clone(),
            class_to_profile: self.class_to_profile.clone(),
            net_to_profile: self.net_to_profile.clone(),
            profile_pad_owner: self.profile_pad_owner.clone(),
            profile_via_owner: self.profile_via_owner.clone(),
            profile_wire_halo_stamps: self.profile_wire_halo_stamps.clone(),
            profile_via_halo_stamps: self.profile_via_halo_stamps.clone(),
            pad_proximity_penalty: self.pad_proximity_penalty.clone(),
            smd_via_penalty: self.smd_via_penalty.clone(),
            ref_plane_solid: self.ref_plane_solid.clone(),
            crosstalk_occ: vec![0u16; total_cells],
            crosstalk: CrosstalkField::new(self.width, self.height, self.layers),
        }
    }
}
