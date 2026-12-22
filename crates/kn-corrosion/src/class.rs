//! ISO 9223:2012's corrosivity classes, with the first-year loss of bare carbon steel the design gives each
//! (`damage-wear-wear-faults.md` §3.1), inside ISO 9223's own band for the class.

use kn_units::Meters;

/// An atmosphere's corrosivity class, in order of how hard it rusts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum Class {
    /// A dry, heated workshop.
    C1,
    /// Temperate, dry outdoors.
    C2,
    /// Wet inland air.
    C3,
    /// Coastal spray or a winter's salted road.
    C4,
    /// Seawater splash, a bilge, or unwashed road-salt mud.
    C5,
    /// Extreme: offshore splash zones and tropical coasts.
    CX,
}

/// An aluminium alloy, for its pitting relative to carbon steel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Alloy {
    /// 6061, a general wrought structural alloy.
    Wrought6061,
    /// 5083, a marine alloy.
    Marine5083,
}

impl Class {
    /// Bare carbon steel's loss in its first year here, r_corr.
    #[must_use]
    pub const fn steel_rate(self) -> Meters {
        Meters::new(
            match self {
                Self::C1 => 1.0,
                Self::C2 => 15.0,
                Self::C3 => 40.0,
                Self::C4 => 65.0,
                Self::C5 => 150.0,
                Self::CX => 350.0,
            } * 1e-6,
        )
    }

    /// Zinc's loss in its first year here, the middle of ISO 9223:2012 table 2's band for the class (C1 under
    /// 0.1 µm, C2 0.1 to 0.7, C3 0.7 to 2.1, C4 2.1 to 4.2, C5 4.2 to 8.4, CX 8.4 to 25).
    #[must_use]
    pub const fn zinc_rate(self) -> Meters {
        Meters::new(
            match self {
                Self::C1 => 0.05,
                Self::C2 => 0.4,
                Self::C3 => 1.4,
                Self::C4 => 3.15,
                Self::C5 => 6.3,
                Self::CX => 16.7,
            } * 1e-6,
        )
    }

    /// Whether salt water wets the surface, so that dissimilar metals in contact corrode galvanically.
    #[must_use]
    pub const fn salt_wet(self) -> bool {
        matches!(self, Self::C5 | Self::CX)
    }

    /// An aluminium alloy's loss as a share of carbon steel's here.
    #[must_use]
    pub const fn aluminium_share(self, alloy: Alloy) -> f64 {
        match (alloy, self) {
            (Alloy::Wrought6061, Self::C1) => 0.02,
            (Alloy::Wrought6061, Self::C2) => 0.05,
            (Alloy::Wrought6061, Self::C3) => 0.10,
            (Alloy::Wrought6061, Self::C4) => 0.25,
            (Alloy::Wrought6061, Self::C5 | Self::CX) => 0.60,
            (Alloy::Marine5083, Self::C1) => 0.01,
            (Alloy::Marine5083, Self::C2) => 0.02,
            (Alloy::Marine5083, Self::C3) => 0.04,
            (Alloy::Marine5083, Self::C4) => 0.08,
            (Alloy::Marine5083, Self::C5 | Self::CX) => 0.15,
        }
    }
}
