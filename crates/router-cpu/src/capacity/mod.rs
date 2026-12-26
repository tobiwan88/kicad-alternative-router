mod channel;

#[cfg(test)]
mod tests;

pub(crate) use channel::build_channels;

/// Direction in which a channel runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Axis {
    H,
    V,
}

impl Axis {
    /// Splits a point into its coordinates along and across the axis.
    pub(crate) fn split(self, (x, y): (i64, i64)) -> (i64, i64) {
        match self {
            Axis::H => (x, y),
            Axis::V => (y, x),
        }
    }

    pub(crate) fn join(self, along: i64, across: i64) -> (i64, i64) {
        match self {
            Axis::H => (along, across),
            Axis::V => (across, along),
        }
    }
}

/// Free corridor between two adjacent via rows (`H`) or columns (`V`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Channel {
    pub(crate) axis: Axis,
    /// Centre of the corridor across `axis`, in nm.
    pub(crate) line: i32,
    pub(crate) layer: usize,
    /// Parallel tracks that fit at once.
    pub(crate) cap: u8,
    /// Planned tracks at the busier of the two channel ends.
    pub(crate) used: u8,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct ChannelGraph {
    pub(crate) channels: Vec<Channel>,
    /// Array extent `(x0, y0, x1, y1)` including one pitch of margin.
    pub(crate) bounds_nm: (i64, i64, i64, i64),
    pub(crate) pitch_nm: (i64, i64),
    /// Centre distance of neighbouring lanes.
    pub(crate) lane_pitch_nm: i64,
}

impl ChannelGraph {
    /// Distance between neighbouring channels that run along `axis`.
    pub(crate) fn row_pitch(&self, axis: Axis) -> i64 {
        axis.split(self.pitch_nm).1
    }

    /// Channel of the ball row or column at `across`.
    pub(crate) fn nearest(&self, axis: Axis, across: i64, layer: usize) -> Option<usize> {
        let dist = |c: &Channel| (i64::from(c.line) - across).abs();
        (0..self.channels.len())
            .filter(|&i| self.channels[i].axis == axis && self.channels[i].layer == layer)
            .min_by_key(|&i| dist(&self.channels[i]))
            .filter(|&i| dist(&self.channels[i]) <= self.row_pitch(axis) / 2)
    }

    /// Lane centres of a channel, spread evenly around its line.
    pub(crate) fn lanes(&self, c: &Channel) -> impl Iterator<Item = i64> {
        let (line, pitch, cap) = (i64::from(c.line), self.lane_pitch_nm, i64::from(c.cap));
        (0..cap).map(move |k| line + (2 * k - (cap - 1)) * pitch / 2)
    }
}
