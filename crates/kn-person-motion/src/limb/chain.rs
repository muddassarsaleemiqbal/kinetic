//! The chain: its lengths, its hinge, its ranges and its comfortable pole.

use kn_math::DVec3;
use kn_person_body::limits::{Range, range};
use kn_person_body::{Joint, Layout, Segment};
use kn_units::{Meters, Radians};

/// Which way the middle hinge bends the lower segment from hanging straight.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Hinge {
    /// Forward, about +z: the elbow.
    Forward,
    /// Back, about −z: the knee.
    Back,
}

impl Hinge {
    /// The hinge's axis in the upper segment's rest frame.
    #[must_use]
    pub const fn axis(self) -> DVec3 {
        match self {
            Self::Forward => DVec3::Z,
            Self::Back => DVec3::NEG_Z,
        }
    }
}

/// A seven-joint limb, as the right one, in its own frame (`crate::limb`'s).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Limb {
    /// Root joint to middle joint: the upper arm or the thigh.
    pub upper: Meters,
    /// Middle joint to end joint: the forearm or the shank.
    pub lower: Meters,
    /// The tip's offset from the end joint, in the end segment's rest frame: the palm's grip point, or nothing for
    /// the ankle.
    pub tip: DVec3,
    /// Which way the middle joint bends.
    pub hinge: Hinge,
    /// The root ball's range.
    pub root: Range,
    /// The middle hinge's range, rad, from straight.
    pub middle: [Radians; 2],
    /// The end ball's range.
    pub end: Range,
    /// The comfortable direction the middle joint lies off the line from root to end, the limb's frame: the elbow
    /// down, a little back and out; the knee forward. The swivel starts there.
    pub pole: DVec3,
}

/// The shortest root-to-end distance asked of a chain, past the difference of its lengths, m (`person-motion-
/// interaction.md` §2.1: `|L₁ − L₂| + 0.02`).
pub const FOLDED: f64 = 0.02;
/// The longest root-to-end distance, over the chain's full length: soft extension short of a locked joint
/// (§2.1: `0.985 (L₁ + L₂)`).
pub const STRETCHED: f64 = 0.985;

/// The elbow's comfortable pole: down, a little back and out (§2.2's "downward and slightly outward"; the mix is an
/// estimate, `docs/decisions.md` §415).
const ELBOW_POLE: DVec3 = DVec3::new(-0.3, -1.0, 0.4);
/// The knee's: forward along the foot's heading, a little out (§2.1; estimate, §415).
const KNEE_POLE: DVec3 = DVec3::new(1.0, 0.0, 0.1);
/// Where the palm's grip point lies along the hand from the wrist, over the hand's length (estimate, §415: the
/// middle of the palm).
const GRIP: f64 = 0.5;

fn length(layout: &Layout, from: Joint, to: Joint) -> Meters {
    match (layout.joint(from), layout.joint(to)) {
        (Some(a), Some(b)) => Meters::new((b.anchor - a.anchor).length()),
        _ => Meters::new(0.0),
    }
}

impl Limb {
    /// `layout`'s arm: shoulder, elbow and wrist, the tip at the palm's grip point.
    #[must_use]
    pub fn arm(layout: &Layout) -> Self {
        let hand = layout.segment(Segment::HandRight).map_or(0.0, |s| s.length.value());
        let elbow = range(Joint::ElbowRight).flexion;
        Self {
            upper: length(layout, Joint::ShoulderRight, Joint::ElbowRight),
            lower: length(layout, Joint::ElbowRight, Joint::WristRight),
            tip: DVec3::new(0.0, -GRIP * hand, 0.0),
            hinge: Hinge::Forward,
            root: range(Joint::ShoulderRight),
            middle: elbow,
            end: range(Joint::WristRight),
            pole: ELBOW_POLE.normalize_or(DVec3::NEG_Y),
        }
    }

    /// `layout`'s leg: hip, knee and ankle, the tip at the ankle.
    #[must_use]
    pub fn leg(layout: &Layout) -> Self {
        Self {
            upper: length(layout, Joint::HipRight, Joint::KneeRight),
            lower: length(layout, Joint::KneeRight, Joint::AnkleRight),
            tip: DVec3::ZERO,
            hinge: Hinge::Back,
            root: range(Joint::HipRight),
            middle: range(Joint::KneeRight).flexion,
            end: range(Joint::AnkleRight),
            pole: KNEE_POLE.normalize_or(DVec3::X),
        }
    }

    /// The farthest the end joint reaches from the root, m.
    #[must_use]
    pub fn reach(&self) -> f64 {
        STRETCHED * (self.upper.value() + self.lower.value())
    }

    /// The tip's offset from the end joint on side `side`, in the end segment's rest frame (the left mirrored).
    #[must_use]
    pub fn tip_of(&self, side: kn_person_body::skeleton::Side) -> DVec3 {
        match side {
            kn_person_body::skeleton::Side::Right => self.tip,
            kn_person_body::skeleton::Side::Left => DVec3::new(self.tip.x, self.tip.y, -self.tip.z),
        }
    }

    /// The nearest the end joint folds to the root, m.
    #[must_use]
    pub fn fold(&self) -> f64 {
        (self.upper.value() - self.lower.value()).abs() + FOLDED
    }
}
