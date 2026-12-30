use super::{reserve::visit_sites, thermal::ThermalSite};
use drc_check::DrcEngine;
use grid_core::{
    geom::{dist_pt_seg, dist_seg_seg},
    BoardIR, SegmentIR, ViaIR,
};

pub(crate) struct SpokeBudget(Vec<(i64, ThermalSite)>);

impl SpokeBudget {
    pub fn build(board: &BoardIR, drc: &DrcEngine) -> Self {
        let mut sites = Vec::new();
        visit_sites(
            board,
            drc,
            |_| true,
            |plane, site| {
                if !site.starved() {
                    sites.push((plane.clearance_nm, site));
                }
            },
        );
        Self(sites)
    }

    pub fn starved_by(&self, board: &BoardIR, segments: &[SegmentIR], via: &ViaIR) -> u32 {
        self.starved_by_group(board, std::iter::once((segments, via)))
    }

    pub fn starved_by_group<'a>(
        &self,
        board: &BoardIR,
        choices: impl Iterator<Item = (&'a [SegmentIR], &'a ViaIR)> + Clone,
    ) -> u32 {
        self.0
            .iter()
            .filter(|(clearance, site)| {
                site.spokes
                    .iter()
                    .filter(|(_, ray)| {
                        !choices.clone().any(|(segments, via)| {
                            if ray.net_id == via.net_id {
                                return false;
                            }
                            let gap = board
                                .pair_clearance_nm(ray.net_id, via.net_id)
                                .max(*clearance);
                            blocked(ray, gap, segments, via)
                        })
                    })
                    .take(site.minimum)
                    .count()
                    < site.minimum
            })
            .fold(0u32, |count, _| count.saturating_add(1))
    }
}

fn blocked(ray: &SegmentIR, gap: i64, segments: &[SegmentIR], via: &ViaIR) -> bool {
    let (a, b, c, d) = (ray.ax_nm, ray.ay_nm, ray.bx_nm, ray.by_nm);
    let radius = |width| (gap + (ray.width_nm + width) / 2) as f64;
    let layers = via.top_layer.min(via.bottom_layer)..=via.top_layer.max(via.bottom_layer);
    (layers.contains(&ray.layer_idx)
        && dist_pt_seg(via.x_nm, via.y_nm, a, b, c, d) < radius(via.diameter_nm))
        || segments.iter().any(|s| {
            s.layer_idx == ray.layer_idx
                && dist_seg_seg(a, b, c, d, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm) < radius(s.width_nm)
        })
}

#[test]
fn penalty_only_when_a_foreign_escape_breaks_the_minimum() {
    use crate::escape::tests::{ball_grid, board, segment};
    let b = board(2, (500_000, 250_000), ball_grid(2, 4_000_000, 250_000));
    let mut via = ViaIR {
        net_id: 2,
        x_nm: 2_000_000,
        y_nm: 1_000_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    };
    let rays = |minimum| {
        SpokeBudget(vec![(
            100_000,
            ThermalSite {
                minimum,
                spokes: (1..=3)
                    .map(|i| {
                        (
                            0,
                            segment(1, 0, (1_000_000, i * 1_000_000), (3_000_000, i * 1_000_000)),
                        )
                    })
                    .collect(),
            },
        )])
    };
    let track = segment(2, 0, (2_000_000, 1_000_000), (2_000_000, 2_000_000));
    assert_eq!(rays(2).starved_by(&b, &[], &via), 0);
    assert_eq!(rays(3).starved_by(&b, &[], &via), 1);
    assert_eq!(rays(2).starved_by(&b, &[track], &via), 1);
    let second = ViaIR {
        y_nm: 2_000_000,
        ..via.clone()
    };
    let pair = [(&[][..], &via), (&[][..], &second)];
    assert_eq!(rays(2).starved_by(&b, &[], &second), 0);
    assert_eq!(rays(2).starved_by_group(&b, pair.into_iter()), 1);
    via.net_id = 1;
    assert_eq!(rays(3).starved_by(&b, &[], &via), 0);
}
