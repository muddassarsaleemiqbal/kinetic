//! The fourteen joints.

use super::Segment;

/// How a joint moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum JointKind {
    /// Three rotations about one point.
    Ball,
    /// One rotation about one axis.
    Hinge,
}

/// A joint of the tree, named for the anatomy it stands for. Joint `j` carries segment `j + 1`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum Joint {
    /// L4/L5: pelvis to torso.
    Lumbar,
    /// C1–C7: torso to head.
    Neck,
    /// The left shoulder.
    ShoulderLeft,
    /// The right shoulder.
    ShoulderRight,
    /// The left elbow.
    ElbowLeft,
    /// The right elbow.
    ElbowRight,
    /// The left wrist, with the forearm's pronation.
    WristLeft,
    /// The right wrist.
    WristRight,
    /// The left hip.
    HipLeft,
    /// The right hip.
    HipRight,
    /// The left knee.
    KneeLeft,
    /// The right knee.
    KneeRight,
    /// The left ankle.
    AnkleLeft,
    /// The right ankle.
    AnkleRight,
}

impl Joint {
    /// Every joint, in order.
    pub const ALL: [Self; 14] = [
        Self::Lumbar,
        Self::Neck,
        Self::ShoulderLeft,
        Self::ShoulderRight,
        Self::ElbowLeft,
        Self::ElbowRight,
        Self::WristLeft,
        Self::WristRight,
        Self::HipLeft,
        Self::HipRight,
        Self::KneeLeft,
        Self::KneeRight,
        Self::AnkleLeft,
        Self::AnkleRight,
    ];

    /// The segment on its far side.
    #[must_use]
    pub const fn child(self) -> Segment {
        match self {
            Self::Lumbar => Segment::Torso,
            Self::Neck => Segment::HeadNeck,
            Self::ShoulderLeft => Segment::UpperArmLeft,
            Self::ShoulderRight => Segment::UpperArmRight,
            Self::ElbowLeft => Segment::ForearmLeft,
            Self::ElbowRight => Segment::ForearmRight,
            Self::WristLeft => Segment::HandLeft,
            Self::WristRight => Segment::HandRight,
            Self::HipLeft => Segment::ThighLeft,
            Self::HipRight => Segment::ThighRight,
            Self::KneeLeft => Segment::ShankLeft,
            Self::KneeRight => Segment::ShankRight,
            Self::AnkleLeft => Segment::FootLeft,
            Self::AnkleRight => Segment::FootRight,
        }
    }

    /// The segment on its near side, towards the pelvis.
    #[must_use]
    pub const fn parent(self) -> Segment {
        match self {
            Self::Lumbar | Self::HipLeft | Self::HipRight => Segment::Pelvis,
            Self::Neck | Self::ShoulderLeft | Self::ShoulderRight => Segment::Torso,
            Self::ElbowLeft => Segment::UpperArmLeft,
            Self::ElbowRight => Segment::UpperArmRight,
            Self::WristLeft => Segment::ForearmLeft,
            Self::WristRight => Segment::ForearmRight,
            Self::KneeLeft => Segment::ThighLeft,
            Self::KneeRight => Segment::ThighRight,
            Self::AnkleLeft => Segment::ShankLeft,
            Self::AnkleRight => Segment::ShankRight,
        }
    }

    /// How it moves: the elbows and knees are hinges, the rest balls.
    #[must_use]
    pub const fn kind(self) -> JointKind {
        match self {
            Self::ElbowLeft | Self::ElbowRight | Self::KneeLeft | Self::KneeRight => JointKind::Hinge,
            _ => JointKind::Ball,
        }
    }

    /// Its number, 0 to 13.
    #[must_use]
    pub const fn index(self) -> usize {
        self.child().index() - 1
    }
}
