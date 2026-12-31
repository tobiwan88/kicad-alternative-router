use super::hole::apply_hole;
use super::parse::{parse_type_cond, ItemKind, NetRel};
use crate::dru::DruRules;

#[derive(Debug, Default)]
pub(crate) struct TypeRulePriorities {
    pub(super) global_clearance: Option<i32>,
    pub(super) inner_pth: Option<i32>,
    pub(super) pad_to_track: Option<i32>,
    pub(super) track_to_track: Option<i32>,
    pub(super) via_to_track: Option<i32>,
    pub(super) pad_to_via: Option<i32>,
    pub(super) via_to_via: Option<i32>,
    pub(super) zone_clearance: Option<i32>,
    pub(super) pth_track_inner: Option<i32>,
    pub(super) pth_track_outer: Option<i32>,
    pub(super) pth_via_inner: Option<i32>,
    pub(super) pth_via_outer: Option<i32>,
    pub(super) npth_track_inner: Option<i32>,
    pub(super) npth_track_outer: Option<i32>,
    pub(super) npth_via_inner: Option<i32>,
    pub(super) npth_via_outer: Option<i32>,
    pub(super) via_track_inner: Option<i32>,
    pub(super) via_track_outer: Option<i32>,
    pub(super) via_pad_inner: Option<i32>,
    pub(super) via_pad_outer: Option<i32>,
    pub(super) via_via_inner: Option<i32>,
    pub(super) via_via_outer: Option<i32>,
    pub(super) track_edge: Option<i32>,
    pub(super) via_edge: Option<i32>,
    pub(super) zone_edge: Option<i32>,
    pub(super) via_same_hh: Option<i32>,
    pub(super) via_diff_hh: Option<i32>,
    pub(super) via_pth_same_hh: Option<i32>,
    pub(super) via_pth_diff_hh: Option<i32>,
    pub(super) via_npth_hh: Option<i32>,
    pub(super) min_track_width: Option<i32>,
    pub(super) min_via_diameter: Option<i32>,
    pub(super) min_via_drill: Option<i32>,
}

/// KiCad evaluates rules in reverse declaration order: higher priority wins,
/// and among equal priorities the later declaration overrides earlier ones.
#[inline]
pub(super) fn set_p(slot: &mut Option<i64>, pslot: &mut Option<i32>, prio: i32, v: i64) {
    if pslot.is_none_or(|cur| prio >= cur) {
        *slot = Some(v);
        *pslot = Some(prio);
    }
}

pub(crate) fn apply_global_clearance(
    rules: &mut DruRules,
    p: &mut TypeRulePriorities,
    prio: i32,
    v: i64,
) {
    if v <= 0 {
        return;
    }
    set_p(
        &mut rules.global_min_clearance_nm,
        &mut p.global_clearance,
        prio,
        v,
    );
    let tr = &mut rules.type_rules;
    set_p(
        &mut tr.pad_to_track_clearance_nm,
        &mut p.pad_to_track,
        prio,
        v,
    );
    set_p(
        &mut tr.track_to_track_clearance_nm,
        &mut p.track_to_track,
        prio,
        v,
    );
    set_p(
        &mut tr.via_to_track_clearance_nm,
        &mut p.via_to_track,
        prio,
        v,
    );
    set_p(&mut tr.pad_to_via_clearance_nm, &mut p.pad_to_via, prio, v);
    set_p(&mut tr.via_to_via_clearance_nm, &mut p.via_to_via, prio, v);
    set_p(&mut tr.zone_clearance_nm, &mut p.zone_clearance, prio, v);
}

pub(crate) fn apply_type_constraint(
    rules: &mut DruRules,
    p: &mut TypeRulePriorities,
    prio: i32,
    ctype: &str,
    layer_scope: &str,
    cond: &str,
    v: i64,
) -> bool {
    if v <= 0 {
        return false;
    }
    let scope = layer_scope.trim();
    let is_empty = cond.trim().is_empty();
    let tc = if is_empty {
        None
    } else {
        match parse_type_cond(cond) {
            Some(tc) => Some(tc),
            None => return false,
        }
    };
    if ctype == "hole_clearance" {
        return apply_hole(rules, p, prio, scope, tc, v);
    }
    if !scope.is_empty() {
        return false;
    }
    let tr = &mut rules.type_rules;
    match ctype {
        "clearance" => {
            let Some(tc) = tc else { return false };
            if tc.net_rel == NetRel::Same {
                return false;
            }
            if tc.matches_pair(ItemKind::Pad, ItemKind::Track) {
                set_p(
                    &mut tr.pad_to_track_clearance_nm,
                    &mut p.pad_to_track,
                    prio,
                    v,
                );
            } else if tc.matches_pair(ItemKind::Track, ItemKind::Track) {
                set_p(
                    &mut tr.track_to_track_clearance_nm,
                    &mut p.track_to_track,
                    prio,
                    v,
                );
            } else if tc.matches_pair(ItemKind::Via, ItemKind::Track) {
                set_p(
                    &mut tr.via_to_track_clearance_nm,
                    &mut p.via_to_track,
                    prio,
                    v,
                );
            } else if tc.matches_pair(ItemKind::Pad, ItemKind::Via) {
                set_p(&mut tr.pad_to_via_clearance_nm, &mut p.pad_to_via, prio, v);
            } else if tc.matches_pair(ItemKind::Via, ItemKind::Via) {
                set_p(&mut tr.via_to_via_clearance_nm, &mut p.via_to_via, prio, v);
            } else {
                return false;
            }
            true
        }
        "edge_clearance" => {
            if is_empty {
                set_p(&mut tr.track_edge_clearance_nm, &mut p.track_edge, prio, v);
                set_p(&mut tr.via_edge_clearance_nm, &mut p.via_edge, prio, v);
                set_p(&mut tr.zone_edge_clearance_nm, &mut p.zone_edge, prio, v);
            } else if tc.is_some_and(|t| t.matches_single(ItemKind::Track)) {
                set_p(&mut tr.track_edge_clearance_nm, &mut p.track_edge, prio, v);
            } else if tc.is_some_and(|t| t.matches_single(ItemKind::Via)) {
                set_p(&mut tr.via_edge_clearance_nm, &mut p.via_edge, prio, v);
            } else {
                return false;
            }
            true
        }
        "hole_to_hole" => {
            if is_empty {
                set_p(
                    &mut tr.via_same_net_hole_to_hole_nm,
                    &mut p.via_same_hh,
                    prio,
                    v,
                );
                set_p(
                    &mut tr.via_diff_net_hole_to_hole_nm,
                    &mut p.via_diff_hh,
                    prio,
                    v,
                );
                set_p(
                    &mut tr.via_pth_same_net_hole_to_hole_nm,
                    &mut p.via_pth_same_hh,
                    prio,
                    v,
                );
                set_p(
                    &mut tr.via_pth_diff_net_hole_to_hole_nm,
                    &mut p.via_pth_diff_hh,
                    prio,
                    v,
                );
                set_p(
                    &mut tr.via_npth_hole_to_hole_nm,
                    &mut p.via_npth_hh,
                    prio,
                    v,
                );
                return true;
            }
            let Some(tc) = tc else { return false };
            if tc.matches_pair(ItemKind::Via, ItemKind::Via) {
                if tc.net_rel != NetRel::Different {
                    set_p(
                        &mut tr.via_same_net_hole_to_hole_nm,
                        &mut p.via_same_hh,
                        prio,
                        v,
                    );
                }
                if tc.net_rel != NetRel::Same {
                    set_p(
                        &mut tr.via_diff_net_hole_to_hole_nm,
                        &mut p.via_diff_hh,
                        prio,
                        v,
                    );
                }
                true
            } else if tc.matches_pair(ItemKind::Via, ItemKind::PthPad) {
                if tc.net_rel != NetRel::Different {
                    set_p(
                        &mut tr.via_pth_same_net_hole_to_hole_nm,
                        &mut p.via_pth_same_hh,
                        prio,
                        v,
                    );
                }
                if tc.net_rel != NetRel::Same {
                    set_p(
                        &mut tr.via_pth_diff_net_hole_to_hole_nm,
                        &mut p.via_pth_diff_hh,
                        prio,
                        v,
                    );
                }
                true
            } else if tc.matches_pair(ItemKind::Via, ItemKind::NpthPad) {
                if tc.net_rel == NetRel::Same {
                    return false;
                }
                set_p(
                    &mut tr.via_npth_hole_to_hole_nm,
                    &mut p.via_npth_hh,
                    prio,
                    v,
                );
                true
            } else if tc.matches_pair(ItemKind::Via, ItemKind::Pad) {
                if tc.net_rel != NetRel::Different {
                    set_p(
                        &mut tr.via_pth_same_net_hole_to_hole_nm,
                        &mut p.via_pth_same_hh,
                        prio,
                        v,
                    );
                }
                if tc.net_rel != NetRel::Same {
                    set_p(
                        &mut tr.via_pth_diff_net_hole_to_hole_nm,
                        &mut p.via_pth_diff_hh,
                        prio,
                        v,
                    );
                    set_p(
                        &mut tr.via_npth_hole_to_hole_nm,
                        &mut p.via_npth_hh,
                        prio,
                        v,
                    );
                }
                true
            } else {
                false
            }
        }
        "track_width" if is_empty || tc.is_some_and(|t| t.matches_single(ItemKind::Track)) => {
            set_p(&mut tr.min_track_width_nm, &mut p.min_track_width, prio, v);
            true
        }
        "via_diameter" if is_empty || tc.is_some_and(|t| t.matches_single(ItemKind::Via)) => {
            set_p(
                &mut tr.min_via_diameter_nm,
                &mut p.min_via_diameter,
                prio,
                v,
            );
            true
        }
        "hole_size" if tc.is_some_and(|t| t.matches_single(ItemKind::Via)) => {
            set_p(&mut tr.min_via_drill_nm, &mut p.min_via_drill, prio, v);
            true
        }
        _ => false,
    }
}
