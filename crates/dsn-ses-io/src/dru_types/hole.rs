use super::apply::{set_p, TypeRulePriorities};
use super::parse::{ItemKind, NetRel, TypeCond};
use crate::dru::DruRules;

macro_rules! set_hole {
    ($tr:expr, $pr:expr, $wi:expr, $wo:expr, $prio:expr, $v:expr, [$(($fi:ident, $pi:ident, $fo:ident, $po:ident)),+ $(,)?]) => {
        $(
            if $wi { set_p(&mut $tr.$fi, &mut $pr.$pi, $prio, $v); }
            if $wo { set_p(&mut $tr.$fo, &mut $pr.$po, $prio, $v); }
        )+
    };
}

pub(super) fn apply_hole(
    rules: &mut DruRules,
    p: &mut TypeRulePriorities,
    prio: i32,
    scope: &str,
    cond_tc: Option<TypeCond>,
    v: i64,
) -> bool {
    if !matches!(scope, "" | "inner" | "outer") {
        return false;
    }
    let (wi, wo) = (scope != "outer", scope != "inner");
    let tr = &mut rules.type_rules;
    let Some(tc) = cond_tc else {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [
                (
                    pth_track_inner_nm,
                    pth_track_inner,
                    pth_track_outer_nm,
                    pth_track_outer
                ),
                (
                    pth_via_inner_nm,
                    pth_via_inner,
                    pth_via_outer_nm,
                    pth_via_outer
                ),
                (
                    npth_track_inner_nm,
                    npth_track_inner,
                    npth_track_outer_nm,
                    npth_track_outer
                ),
                (
                    npth_via_inner_nm,
                    npth_via_inner,
                    npth_via_outer_nm,
                    npth_via_outer
                ),
                (
                    via_track_inner_nm,
                    via_track_inner,
                    via_track_outer_nm,
                    via_track_outer
                ),
                (
                    via_pad_inner_nm,
                    via_pad_inner,
                    via_pad_outer_nm,
                    via_pad_outer
                ),
                (
                    via_via_inner_nm,
                    via_via_inner,
                    via_via_outer_nm,
                    via_via_outer
                ),
            ]
        );
        if wi {
            set_p(
                &mut rules.inner_pth_hole_clearance_nm,
                &mut p.inner_pth,
                prio,
                v,
            );
        }
        return true;
    };
    if tc.net_rel == NetRel::Same {
        return false;
    }
    if tc.matches_single(ItemKind::PthPad) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [
                (
                    pth_track_inner_nm,
                    pth_track_inner,
                    pth_track_outer_nm,
                    pth_track_outer
                ),
                (
                    pth_via_inner_nm,
                    pth_via_inner,
                    pth_via_outer_nm,
                    pth_via_outer
                ),
            ]
        );
        if wi {
            set_p(
                &mut rules.inner_pth_hole_clearance_nm,
                &mut p.inner_pth,
                prio,
                v,
            );
        }
    } else if tc.matches_pair(ItemKind::PthPad, ItemKind::Track) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                pth_track_inner_nm,
                pth_track_inner,
                pth_track_outer_nm,
                pth_track_outer
            )]
        );
    } else if tc.matches_pair(ItemKind::PthPad, ItemKind::Via) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                pth_via_inner_nm,
                pth_via_inner,
                pth_via_outer_nm,
                pth_via_outer
            )]
        );
    } else if tc.matches_single(ItemKind::NpthPad) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [
                (
                    npth_track_inner_nm,
                    npth_track_inner,
                    npth_track_outer_nm,
                    npth_track_outer
                ),
                (
                    npth_via_inner_nm,
                    npth_via_inner,
                    npth_via_outer_nm,
                    npth_via_outer
                ),
            ]
        );
    } else if tc.matches_pair(ItemKind::NpthPad, ItemKind::Track) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                npth_track_inner_nm,
                npth_track_inner,
                npth_track_outer_nm,
                npth_track_outer
            )]
        );
    } else if tc.matches_pair(ItemKind::NpthPad, ItemKind::Via) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                npth_via_inner_nm,
                npth_via_inner,
                npth_via_outer_nm,
                npth_via_outer
            )]
        );
    } else if tc.matches_pair(ItemKind::Via, ItemKind::Track) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                via_track_inner_nm,
                via_track_inner,
                via_track_outer_nm,
                via_track_outer
            )]
        );
    } else if tc.matches_pair(ItemKind::Via, ItemKind::Pad) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                via_pad_inner_nm,
                via_pad_inner,
                via_pad_outer_nm,
                via_pad_outer
            )]
        );
    } else if tc.matches_pair(ItemKind::Via, ItemKind::Via) {
        set_hole!(
            tr,
            p,
            wi,
            wo,
            prio,
            v,
            [(
                via_via_inner_nm,
                via_via_inner,
                via_via_outer_nm,
                via_via_outer
            )]
        );
    } else {
        return false;
    }
    true
}
