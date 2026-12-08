//! Reference frames.

use serde::{Deserialize, Serialize};

/// A reference frame as a pair of NAIF ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct FrameId {
    /// NAIF id of the frame origin.
    pub centre: i32,
    /// NAIF id of the frame orientation.
    pub orientation: i32,
}

impl FrameId {
    /// Earth-centred J2000.
    pub const EARTH_J2000: Self = Self { centre: 399, orientation: 1 };
}
