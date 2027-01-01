use super::{BoardIR, GridSpec, NetId, RoutingGrid};

mod fixed;
mod obstacles;
mod outline;
mod pads;
mod planes;
mod raster;

use raster::{claim, Owners, Raster};

fn make_circle_stamp(radius_cells: i32) -> Vec<(i32, i32)> {
    let mut pts = Vec::new();
    let r2 = radius_cells * radius_cells;
    for dy in -radius_cells..=radius_cells {
        for dx in -radius_cells..=radius_cells {
            if dx * dx + dy * dy <= r2 {
                pts.push((dx, dy));
            }
        }
    }
    pts
}

impl RoutingGrid {
    pub(super) fn build_dims(board: &BoardIR, spec: GridSpec, width: usize, height: usize) -> Self {
        let GridSpec {
            pitch_nm,
            origin_nm: (origin_x_nm, origin_y_nm),
        } = spec;
        let layers = board.num_layers();
        let plane_cells = width * height;
        let total_cells = plane_cells * layers.max(1);

        let min_via_r = board
            .via_defs
            .iter()
            .map(|v| v.diameter_nm / 2)
            .min()
            .unwrap_or(250_000);

        let raster = Raster {
            board,
            width,
            height,
            layers,
            spec,
        };
        let (static_obs_bits, via_block_bits) = raster.obstacles(min_via_r);
        let (plane_net, smd_via_penalty, ref_plane_solid) =
            raster.planes(min_via_r, &via_block_bits);
        let tr = &board.rules.type_rules;
        // Profiles are grouped by (width, own clearance, class, own hole clearance, via def);
        // `profile_rep_nets[pi]` is a representative net whose own pair clearance drives
        // the halo stamps, while pad/segment stamping uses exact pair clearances.
        // Using the own-net clearance (never the max over foreign classes) keeps dense
        // Default<->Default corridors at the Default clearance instead of exploding to
        // e.g. a Default<->PoE clearance.
        let mut wire_halo_stamps = Vec::with_capacity(board.netclasses.len());
        let mut via_halo_stamps = Vec::with_capacity(board.netclasses.len());
        let mut profiles: Vec<(i64, i64, usize, i64, usize)> = Vec::new();
        let mut profile_rep_nets: Vec<NetId> = Vec::new();
        let mut class_to_profile = Vec::with_capacity(board.netclasses.len());
        for nc in &board.netclasses {
            let rep = board.nets.iter().find(|n| n.class_id == nc.id);
            let rep_net = rep.map(|n| n.id).unwrap_or(0);
            let own_clr = if rep_net > 0 {
                board.pair_clearance_nm(rep_net, rep_net)
            } else {
                nc.clearance_nm.max(board.rules.min_clearance_nm)
            };
            let own_hole = if rep_net > 0 {
                board.hole_clearance_for_net(rep_net)
            } else {
                board.rules.min_hole_clearance_nm
            };
            let track_w = rep.map(|n| n.width_nm).unwrap_or(nc.width_nm);
            let via_idx = rep
                .map(|n| n.via_def_idx)
                .unwrap_or(nc.via_def_idx)
                .min(board.via_defs.len() - 1);
            let w_r = nc.width_nm / 2 + own_clr;
            let r_cells_w = ((w_r + pitch_nm - 1) / pitch_nm).max(0) as i32;
            wire_halo_stamps.push(make_circle_stamp(r_cells_w.min(3)));
            let vd = &board.via_defs[via_idx];
            let v_r = vd.diameter_nm / 2 + own_clr;
            let r_cells_v = ((v_r + pitch_nm - 1) / pitch_nm).max(1) as i32;
            via_halo_stamps.push(make_circle_stamp(r_cells_v.min(4)));

            let key = (track_w, own_clr, nc.id, own_hole, via_idx);
            if let Some(pos) = profiles.iter().position(|&k| k == key) {
                class_to_profile.push(pos);
            } else {
                class_to_profile.push(profiles.len());
                profiles.push(key);
                profile_rep_nets.push(rep_net);
            }
        }
        // Extend profiles with unique per-net overrides so wide/HV nets get exact pad maps.
        let mut net_to_profile = Vec::with_capacity(board.nets.len());
        for net in &board.nets {
            let via_idx = net.via_def_idx.min(board.via_defs.len() - 1);
            let key = (
                net.width_nm,
                board.pair_clearance_nm(net.id, net.id),
                net.class_id,
                board.hole_clearance_for_net(net.id),
                via_idx,
            );
            if let Some(pos) = profiles.iter().position(|&k| k == key) {
                net_to_profile.push(pos);
            } else {
                net_to_profile.push(profiles.len());
                profiles.push(key);
                profile_rep_nets.push(net.id);
            }
        }

        let mut profile_pad_owner = Vec::with_capacity(profiles.len());
        let mut profile_via_owner = Vec::with_capacity(profiles.len());
        let mut profile_wire_halo_stamps: Vec<Vec<(i32, i32)>> = Vec::with_capacity(profiles.len());
        let mut profile_via_halo_stamps: Vec<Vec<(i32, i32)>> = Vec::with_capacity(profiles.len());
        let mut pad_proximity_penalty = vec![0u16; total_cells];

        for (pi, &(track_w, own_clr, _class_id, hole_clr_prof, via_idx)) in
            profiles.iter().enumerate()
        {
            let rep_net = profile_rep_nets[pi];
            let via_dia = board.via_defs[via_idx].diameter_nm;
            let via_drill = board.via_defs[via_idx].drill_nm;
            let track_half = track_w / 2;
            let via_r = via_dia / 2;
            let via_drill_r = via_drill / 2;
            let clr = own_clr.max(board.rules.min_clearance_nm);
            let wire_clr_halo = clr.max(tr.track_to_track_clearance_nm);
            let via_clr_halo = clr
                .max(tr.via_to_via_clearance_nm)
                .max(tr.via_to_track_clearance_nm);
            let wire_r_cells =
                (((track_w / 2 + wire_clr_halo + pitch_nm - 1) / pitch_nm).clamp(1, 3)) as i32;
            let via_r_cells =
                (((via_dia / 2 + via_clr_halo + pitch_nm - 1) / pitch_nm).clamp(1, 4)) as i32;
            profile_wire_halo_stamps.push(make_circle_stamp(wire_r_cells));
            profile_via_halo_stamps.push(make_circle_stamp(via_r_cells));

            let mut owners = Owners {
                rep_net,
                track_half,
                via_r,
                via_drill_r,
                hole_clr_prof,
                pad_owner: vec![0; total_cells],
                via_owner: vec![0; plane_cells],
            };
            raster.pads(&mut owners, clr, pi == 0, &mut pad_proximity_penalty);
            raster.fixed(&mut owners);
            profile_pad_owner.push(owners.pad_owner);
            profile_via_owner.push(owners.via_owner);
        }

        Self {
            width,
            height,
            layers,
            pitch_nm,
            origin_x_nm,
            origin_y_nm,
            static_obs_bits,
            via_block_bits,
            plane_net,
            occ_count: vec![0u16; total_cells],
            via_occ_count: vec![0u16; plane_cells],
            hist_cost: vec![100u32; total_cells],
            via_hist_cost: vec![100u32; plane_cells],
            wire_halo_stamps,
            via_halo_stamps,
            class_to_profile,
            net_to_profile,
            profile_pad_owner,
            profile_via_owner,
            profile_wire_halo_stamps,
            profile_via_halo_stamps,
            pad_proximity_penalty,
            smd_via_penalty,
            ref_plane_solid,
            crosstalk_occ: vec![0u16; total_cells],
            crosstalk: super::CrosstalkField::new(width, height, layers),
        }
    }
}
