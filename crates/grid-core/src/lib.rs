pub mod constraints;
pub mod contact;
pub mod crosstalk;
pub mod delay;
pub mod dru_compile;
pub mod geom;
pub mod grid;
pub mod grid_snap;
pub mod impedance;
pub mod ir;
pub mod package;
mod pad_thermal;
pub mod tuning;
pub mod type_rules;

pub use constraints::{
    compile_constraints, detect_auto_diff_pairs, export_constraints_to_dru, matches_pattern,
    net_tag, CompiledConstraints, CompiledDiffPair, CompiledLengthGroup, DiffPairSpec,
    ImpedanceKind, ImpedanceRule, IncrementalMode, LayerRole, LayerRule, LengthMatchGroup,
    NetConstraint, PreferredDir, RoutingConstraints, SignalLayerRule, CONSTRAINTS_SCHEMA_VERSION,
};
pub use crosstalk::CrosstalkField;
pub use delay::DelayTable;
pub use dru_compile::compile_dru_hs;
pub use grid::{choose_grid_pitch_nm, pad_to_point_dist, RoutingGrid, COST_MAX};
pub use impedance::{
    diff_microstrip_zdiff, diff_stripline_zdiff, microstrip_z0, solve_diff_pair_nm,
    solve_single_ended_width_nm, stripline_z0, ImpedanceSolution, StackupIR, StackupLayer,
    StackupLayerKind, TransmissionLineGeom,
};
pub use ir::{
    BoardIR, BoardMetaJson, DesignRules, KeepoutIR, LayerIR, MetaTrackJson, MetaViaJson,
    NetClassIR, NetIR, NetId, PadIR, PadShape, PlaneIR, SegmentIR, ViaIR, ZoneConnection,
};
pub use pad_thermal::PadThermal;
pub use tuning::{TuningLayerEntry, TuningProfile, TuningProfiles};
pub use type_rules::{is_npth_pad, via_pair_hole_reach_nm, TypeRules};
