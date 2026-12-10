//! What a conductor carries, which sets its colours.

/// What a conductor carries, which sets its colours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Carrier {
    /// Extra-low-voltage DC (12 and 48 V).
    DcLow,
    /// A high-voltage DC bank (480 V).
    DcHigh,
    /// One conductor of a three-phase system: 0, 1 and 2 are L1, L2 and L3; 3 is the neutral (IEC 60445).
    Ac(u8),
    /// Mineral hydraulic oil.
    Oil,
    /// Diesel fuel.
    Diesel,
    /// Glycol coolant.
    Coolant,
}

impl Carrier {
    /// Whether it carries a liquid (its particles move at the liquid's own speed).
    #[must_use]
    pub fn liquid(self) -> bool {
        matches!(self, Self::Oil | Self::Diesel | Self::Coolant)
    }
}
