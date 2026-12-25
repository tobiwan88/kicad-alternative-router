//! Deterministic Rayon + Apple Silicon Metal PCB autorouter (M2).

pub mod config;
pub mod diff_pair;
pub mod length_match;
pub mod polish;
pub mod window_opt;

mod geometry;
mod pipeline;
mod portfolio;
mod post;
mod search;
mod tasks;
mod types;

pub use config::{BackendMode, ConstraintReport, RouteMetrics, RouteResult, RouterConfig};
pub use diff_pair::DiffPairResult;
pub use length_match::{LengthMatchResult, NetLengthEntry};
pub use portfolio::{route_board, route_board_with_constraints, route_board_with_policy};
pub use window_opt::{FocusWindow, WindowOptConfig, WindowOptStats};

#[cfg(test)]
mod tests;
