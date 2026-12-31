use crate::ir::{BoardIR, NetId, PadIR, ViaIR};
use dsn_ses_io::dru_types::DruTypeRules;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TypeRules {
    #[serde(default)]
    pub pad_to_track_clearance_nm: i64,
    #[serde(default)]
    pub track_to_track_clearance_nm: i64,
    #[serde(default)]
    pub via_to_track_clearance_nm: i64,
    #[serde(default)]
    pub pad_to_via_clearance_nm: i64,
    #[serde(default)]
    pub via_to_via_clearance_nm: i64,
    #[serde(default)]
    pub zone_clearance_nm: i64,
    #[serde(default)]
    pub pth_track_inner_nm: i64,
    #[serde(default)]
    pub pth_track_outer_nm: i64,
    #[serde(default)]
    pub pth_via_inner_nm: i64,
    #[serde(default)]
    pub pth_via_outer_nm: i64,
    #[serde(default)]
    pub npth_track_inner_nm: i64,
    #[serde(default)]
    pub npth_track_outer_nm: i64,
    #[serde(default)]
    pub npth_via_inner_nm: i64,
    #[serde(default)]
    pub npth_via_outer_nm: i64,
    #[serde(default)]
    pub via_track_inner_nm: i64,
    #[serde(default)]
    pub via_track_outer_nm: i64,
    #[serde(default)]
    pub via_pad_inner_nm: i64,
    #[serde(default)]
    pub via_pad_outer_nm: i64,
    #[serde(default)]
    pub via_via_inner_nm: i64,
    #[serde(default)]
    pub via_via_outer_nm: i64,
    #[serde(default)]
    pub track_edge_clearance_nm: i64,
    #[serde(default)]
    pub via_edge_clearance_nm: i64,
    #[serde(default)]
    pub zone_edge_clearance_nm: i64,
    #[serde(default)]
    pub via_same_net_hole_to_hole_nm: i64,
    #[serde(default)]
    pub via_diff_net_hole_to_hole_nm: i64,
    #[serde(default)]
    pub via_pth_same_net_hole_to_hole_nm: i64,
    #[serde(default)]
    pub via_pth_diff_net_hole_to_hole_nm: i64,
    #[serde(default)]
    pub via_npth_hole_to_hole_nm: i64,
}

impl TypeRules {
    pub fn merge_from_dru(&mut self, d: &DruTypeRules) {
        let set = |dst: &mut i64, src: Option<i64>| {
            if let Some(v) = src {
                *dst = (*dst).max(v.max(0));
            }
        };
        set(
            &mut self.pad_to_track_clearance_nm,
            d.pad_to_track_clearance_nm,
        );
        set(
            &mut self.track_to_track_clearance_nm,
            d.track_to_track_clearance_nm,
        );
        set(
            &mut self.via_to_track_clearance_nm,
            d.via_to_track_clearance_nm,
        );
        set(&mut self.pad_to_via_clearance_nm, d.pad_to_via_clearance_nm);
        set(&mut self.via_to_via_clearance_nm, d.via_to_via_clearance_nm);
        set(&mut self.zone_clearance_nm, d.zone_clearance_nm);
        set(&mut self.pth_track_inner_nm, d.pth_track_inner_nm);
        set(&mut self.pth_track_outer_nm, d.pth_track_outer_nm);
        set(&mut self.pth_via_inner_nm, d.pth_via_inner_nm);
        set(&mut self.pth_via_outer_nm, d.pth_via_outer_nm);
        set(&mut self.npth_track_inner_nm, d.npth_track_inner_nm);
        set(&mut self.npth_track_outer_nm, d.npth_track_outer_nm);
        set(&mut self.npth_via_inner_nm, d.npth_via_inner_nm);
        set(&mut self.npth_via_outer_nm, d.npth_via_outer_nm);
        set(&mut self.via_track_inner_nm, d.via_track_inner_nm);
        set(&mut self.via_track_outer_nm, d.via_track_outer_nm);
        set(&mut self.via_pad_inner_nm, d.via_pad_inner_nm);
        set(&mut self.via_pad_outer_nm, d.via_pad_outer_nm);
        set(&mut self.via_via_inner_nm, d.via_via_inner_nm);
        set(&mut self.via_via_outer_nm, d.via_via_outer_nm);
        set(&mut self.track_edge_clearance_nm, d.track_edge_clearance_nm);
        set(&mut self.via_edge_clearance_nm, d.via_edge_clearance_nm);
        set(&mut self.zone_edge_clearance_nm, d.zone_edge_clearance_nm);
        set(
            &mut self.via_same_net_hole_to_hole_nm,
            d.via_same_net_hole_to_hole_nm,
        );
        set(
            &mut self.via_diff_net_hole_to_hole_nm,
            d.via_diff_net_hole_to_hole_nm,
        );
        set(
            &mut self.via_pth_same_net_hole_to_hole_nm,
            d.via_pth_same_net_hole_to_hole_nm,
        );
        set(
            &mut self.via_pth_diff_net_hole_to_hole_nm,
            d.via_pth_diff_net_hole_to_hole_nm,
        );
        set(
            &mut self.via_npth_hole_to_hole_nm,
            d.via_npth_hole_to_hole_nm,
        );
    }

    pub fn max_clearance_nm(&self) -> i64 {
        [
            self.pad_to_track_clearance_nm,
            self.track_to_track_clearance_nm,
            self.via_to_track_clearance_nm,
            self.pad_to_via_clearance_nm,
            self.via_to_via_clearance_nm,
            self.zone_clearance_nm,
            self.pth_track_inner_nm,
            self.pth_track_outer_nm,
            self.pth_via_inner_nm,
            self.pth_via_outer_nm,
            self.npth_track_inner_nm,
            self.npth_track_outer_nm,
            self.npth_via_inner_nm,
            self.npth_via_outer_nm,
            self.via_track_inner_nm,
            self.via_track_outer_nm,
            self.via_pad_inner_nm,
            self.via_pad_outer_nm,
            self.via_via_inner_nm,
            self.via_via_outer_nm,
            self.track_edge_clearance_nm,
            self.via_edge_clearance_nm,
            self.zone_edge_clearance_nm,
            self.via_same_net_hole_to_hole_nm,
            self.via_diff_net_hole_to_hole_nm,
            self.via_pth_same_net_hole_to_hole_nm,
            self.via_pth_diff_net_hole_to_hole_nm,
            self.via_npth_hole_to_hole_nm,
        ]
        .into_iter()
        .max()
        .unwrap_or(0)
        .max(0)
    }
}

#[inline]
pub fn is_npth_pad(pad: &PadIR) -> bool {
    pad.is_npth || (pad.is_through_hole && pad.drill_nm > 0 && pad.layer_mask == 0)
}

#[inline]
pub fn via_pair_hole_reach_nm(vr1: i64, dr1: i64, vr2: i64, dr2: i64, hc: i64) -> i64 {
    let r1 = if dr1 > 0 {
        dr1.saturating_add(vr2).saturating_add(hc)
    } else {
        0
    };
    let r2 = if dr2 > 0 {
        dr2.saturating_add(vr1).saturating_add(hc)
    } else {
        0
    };
    r1.max(r2)
}

impl BoardIR {
    #[inline]
    pub fn vias_share_inner_layer(&self, v1: &ViaIR, v2: &ViaIR) -> bool {
        let n = self.num_layers();
        if n <= 2 {
            return false;
        }
        let lo = v1
            .top_layer
            .min(v1.bottom_layer)
            .max(v2.top_layer.min(v2.bottom_layer));
        let hi = v1
            .top_layer
            .max(v1.bottom_layer)
            .min(v2.top_layer.max(v2.bottom_layer));
        lo <= hi && lo < n - 1 && hi > 0
    }

    #[inline]
    pub fn seg_seg_clearance_nm(&self, n1: NetId, n2: NetId) -> i64 {
        self.pair_clearance_nm(n1, n2)
            .max(self.rules.type_rules.track_to_track_clearance_nm)
    }

    #[inline]
    pub fn seg_pad_clearance_nm(&self, seg_net: NetId, pad: &PadIR) -> i64 {
        self.pair_clearance_nm(seg_net, pad.net_id)
            .max(pad.local_clearance_nm)
            .max(self.rules.type_rules.pad_to_track_clearance_nm)
    }

    #[inline]
    pub fn seg_via_clearance_nm(&self, seg_net: NetId, via_net: NetId) -> i64 {
        self.pair_clearance_nm(seg_net, via_net)
            .max(self.rules.type_rules.via_to_track_clearance_nm)
    }

    #[inline]
    pub fn via_pad_clearance_nm(&self, via_net: NetId, pad: &PadIR) -> i64 {
        self.pair_clearance_nm(via_net, pad.net_id)
            .max(pad.local_clearance_nm)
            .max(self.rules.type_rules.pad_to_via_clearance_nm)
    }

    #[inline]
    pub fn via_via_clearance_nm(&self, n1: NetId, n2: NetId) -> i64 {
        self.pair_clearance_nm(n1, n2)
            .max(self.rules.type_rules.via_to_via_clearance_nm)
    }

    #[inline]
    pub fn seg_via_hole_clearance_nm(&self, seg_net: NetId, via_net: NetId, is_inner: bool) -> i64 {
        let leaf = if is_inner {
            self.rules.type_rules.via_track_inner_nm
        } else {
            self.rules.type_rules.via_track_outer_nm
        };
        self.hole_clearance_for_net(seg_net)
            .max(self.hole_clearance_for_net(via_net))
            .max(leaf)
    }

    #[inline]
    pub fn via_pad_copper_hole_clearance_nm(
        &self,
        via_net: NetId,
        pad: &PadIR,
        is_inner: bool,
    ) -> i64 {
        let leaf = if is_inner {
            self.rules.type_rules.via_pad_inner_nm
        } else {
            self.rules.type_rules.via_pad_outer_nm
        };
        self.hole_clearance_for_net(via_net)
            .max(self.hole_clearance_for_net(pad.net_id))
            .max(pad.local_clearance_nm)
            .max(leaf)
    }

    #[inline]
    pub fn via_via_hole_clearance_nm(&self, n1: NetId, n2: NetId, has_inner: bool) -> i64 {
        let tr = &self.rules.type_rules;
        let leaf = tr
            .via_via_outer_nm
            .max(if has_inner { tr.via_via_inner_nm } else { 0 });
        self.hole_clearance_for_net(n1)
            .max(self.hole_clearance_for_net(n2))
            .max(leaf)
    }

    #[inline]
    pub fn seg_pad_hole_clearance_nm(&self, seg_net: NetId, pad: &PadIR, is_inner: bool) -> i64 {
        let tr = &self.rules.type_rules;
        let npth = is_npth_pad(pad);
        let leaf = match (npth, is_inner) {
            (true, true) => tr.npth_track_inner_nm,
            (true, false) => tr.npth_track_outer_nm,
            (false, true) => tr.pth_track_inner_nm,
            (false, false) => tr.pth_track_outer_nm,
        };
        let base = if leaf > 0 {
            self.rules.min_hole_clearance_nm.max(leaf)
        } else if is_inner && !npth {
            self.rules.inner_pth_hole_clearance_nm
        } else {
            self.rules.min_hole_clearance_nm
        };
        base.max(pad.local_clearance_nm)
            .max(self.hole_clearance_for_net(seg_net))
            .max(self.hole_clearance_for_net(pad.net_id))
    }

    #[inline]
    pub fn via_pad_hole_clearance_nm(&self, via_net: NetId, pad: &PadIR, is_inner: bool) -> i64 {
        let tr = &self.rules.type_rules;
        let npth = is_npth_pad(pad);
        let leaf = match (npth, is_inner) {
            (true, true) => tr.npth_via_inner_nm,
            (true, false) => tr.npth_via_outer_nm,
            (false, true) => tr.pth_via_inner_nm,
            (false, false) => tr.pth_via_outer_nm,
        };
        let base = if leaf > 0 {
            self.rules.min_hole_clearance_nm.max(leaf)
        } else if is_inner && !npth {
            self.rules.inner_pth_hole_clearance_nm
        } else {
            self.rules.min_hole_clearance_nm
        };
        base.max(pad.local_clearance_nm)
            .max(self.hole_clearance_for_net(via_net))
            .max(self.hole_clearance_for_net(pad.net_id))
    }

    #[inline]
    pub fn seg_edge_clearance_nm(&self) -> i64 {
        self.rules
            .min_copper_edge_clearance_nm
            .max(self.rules.type_rules.track_edge_clearance_nm)
    }

    #[inline]
    pub fn via_edge_clearance_nm(&self) -> i64 {
        self.rules
            .min_copper_edge_clearance_nm
            .max(self.rules.type_rules.via_edge_clearance_nm)
    }

    #[inline]
    pub fn zone_edge_clearance_nm(&self) -> i64 {
        self.rules
            .min_copper_edge_clearance_nm
            .max(self.rules.type_rules.zone_edge_clearance_nm)
    }

    #[inline]
    pub fn zone_clearance_nm(&self) -> i64 {
        self.rules
            .min_clearance_nm
            .max(self.rules.type_rules.zone_clearance_nm)
    }

    #[inline]
    pub fn via_via_hole_to_hole_nm(&self, same_net: bool) -> i64 {
        let tr = &self.rules.type_rules;
        let typed = if same_net {
            tr.via_same_net_hole_to_hole_nm
        } else {
            tr.via_diff_net_hole_to_hole_nm
        };
        self.rules.min_hole_to_hole_nm.max(typed)
    }

    #[inline]
    pub fn via_pad_hole_to_hole_nm(&self, pad: &PadIR, same_net: bool) -> i64 {
        let tr = &self.rules.type_rules;
        let typed = if is_npth_pad(pad) {
            tr.via_npth_hole_to_hole_nm
        } else if same_net {
            tr.via_pth_same_net_hole_to_hole_nm
        } else {
            tr.via_pth_diff_net_hole_to_hole_nm
        };
        self.rules.min_hole_to_hole_nm.max(typed)
    }

    #[inline]
    pub fn max_type_clearance_nm(&self) -> i64 {
        self.rules.type_rules.max_clearance_nm()
    }
}
