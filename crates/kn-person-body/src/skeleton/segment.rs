//! The fifteen segments.

/// A rigid segment of the body, numbered as `person-body-balance.md` §1.2 numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum Segment {
    /// The lower trunk, from the hip joints' line to the omphalion: the tree's root.
    Pelvis,
    /// The middle and upper trunk, from the omphalion to the cervicale.
    Torso,
    /// The head and neck, from the cervicale to the vertex.
    HeadNeck,
    /// The left upper arm.
    UpperArmLeft,
    /// The right upper arm.
    UpperArmRight,
    /// The left forearm.
    ForearmLeft,
    /// The right forearm.
    ForearmRight,
    /// The left hand.
    HandLeft,
    /// The right hand.
    HandRight,
    /// The left thigh.
    ThighLeft,
    /// The right thigh.
    ThighRight,
    /// The left shank.
    ShankLeft,
    /// The right shank.
    ShankRight,
    /// The left foot, booted.
    FootLeft,
    /// The right foot, booted.
    FootRight,
}

impl Segment {
    /// Every segment, in order.
    pub const ALL: [Self; 15] = [
        Self::Pelvis,
        Self::Torso,
        Self::HeadNeck,
        Self::UpperArmLeft,
        Self::UpperArmRight,
        Self::ForearmLeft,
        Self::ForearmRight,
        Self::HandLeft,
        Self::HandRight,
        Self::ThighLeft,
        Self::ThighRight,
        Self::ShankLeft,
        Self::ShankRight,
        Self::FootLeft,
        Self::FootRight,
    ];

    /// Its number, 0 to 14.
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::Pelvis => 0,
            Self::Torso => 1,
            Self::HeadNeck => 2,
            Self::UpperArmLeft => 3,
            Self::UpperArmRight => 4,
            Self::ForearmLeft => 5,
            Self::ForearmRight => 6,
            Self::HandLeft => 7,
            Self::HandRight => 8,
            Self::ThighLeft => 9,
            Self::ThighRight => 10,
            Self::ShankLeft => 11,
            Self::ShankRight => 12,
            Self::FootLeft => 13,
            Self::FootRight => 14,
        }
    }

    /// Whether it is a foot.
    #[must_use]
    pub const fn is_foot(self) -> bool {
        matches!(self, Self::FootLeft | Self::FootRight)
    }
}
