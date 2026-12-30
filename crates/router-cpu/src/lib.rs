//! Deterministic Rayon + Apple Silicon Metal PCB autorouter (M2).

pub mod config;
pub mod diff_pair;
pub mod length_match;
pub mod phase6;
pub mod polish;
pub mod window_opt;

mod capacity;
pub(crate) mod escape;
mod geometry;
mod pipeline;
pub(crate) mod plane;
mod portfolio;
mod post;
mod search;
pub(crate) mod shove;
mod tasks;
pub(crate) mod transaction;
mod types;

pub use config::{BackendMode, ConstraintReport, RouteMetrics, RouteResult, RouterConfig};
pub use diff_pair::DiffPairResult;
pub use length_match::{LengthMatchResult, NetLengthEntry};
pub use phase6::{AccessMode, Phase6Config, Phase6Stats};
pub use plane::trace::ThermalObservation;
pub use portfolio::{route_board, route_board_with_constraints, route_board_with_policy};
pub use window_opt::{FocusWindow, WindowOptConfig, WindowOptStats};

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_parity;
