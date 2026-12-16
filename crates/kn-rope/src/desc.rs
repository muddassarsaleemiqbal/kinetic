//! What a rope is made from: where it starts (a point or a drum), the sheaves it runs over, where it ends, and the
//! rope itself.

use kn_math::DVec3;
use kn_units::{KilogramsPerMeter, Meters, Newtons, Seconds};

/// Which way the rope turns about a rim's axis as it travels from its start to its end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sense {
    /// Anticlockwise about the axis (right hand).
    Positive,
    /// Clockwise about the axis.
    Negative,
}

impl Sense {
    /// `1.0` or `-1.0`.
    #[must_use]
    pub fn sign(self) -> f64 {
        match self {
            Self::Positive => 1.0,
            Self::Negative => -1.0,
        }
    }
}

/// How the rope holds to a rim.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Grip {
    /// It moves with the rim: a sheave turning on its bearing, which the rope turns rather than slides over.
    Turns,
    /// It slides over the rim, held by its friction `μ` around the arc it wraps: a fixed bar, a fairlead, a stalled
    /// sheave (the capstan equation, see `capstan.rs`).
    Slides {
        /// The coefficient of friction between rope and rim.
        friction: f64,
    },
}

/// A rim the rope runs over, in its body's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sheave {
    /// Its centre.
    pub centre: DVec3,
    /// Its axis (a unit vector).
    pub axis: DVec3,
    /// The rope's centreline radius on it: the groove's root radius plus half the rope's diameter.
    pub radius: Meters,
    /// Which way the rope turns about the axis.
    pub sense: Sense,
    /// How the rope holds to it.
    pub grip: Grip,
    /// The whole turns the rope makes round the rim besides the arc from where it arrives to where it leaves: a rope
    /// taken once round a bollard and out where it came in wraps `2π`, not nothing.
    pub turns: u32,
}

/// A winch's drum, in its body's frame: the rope's start, wound on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drum {
    /// Its centre.
    pub centre: DVec3,
    /// Its axis (a unit vector).
    pub axis: DVec3,
    /// The rope's centreline radius in its first layer: the barrel's radius plus half the rope's diameter.
    pub radius: Meters,
    /// The width between its flanges.
    pub width: Meters,
    /// The rope wound on it at the start.
    pub spooled: Meters,
    /// Which way the rope turns about the axis as it leaves.
    pub sense: Sense,
}

/// Where a rope starts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Anchor {
    /// Made fast to a point of its body (its frame).
    Point(DVec3),
    /// Wound on a drum.
    Drum(Drum),
}

/// A rope, its bodies named by `B`.
#[derive(Clone, Debug, PartialEq)]
pub struct RopeDesc<B> {
    /// The body it starts on, and how.
    pub start: (B, Anchor),
    /// The sheaves it runs over, in order from its start.
    pub sheaves: Vec<(B, Sheave)>,
    /// The body it ends on, and the point there (its frame) it is made fast to.
    pub end: (B, DVec3),
    /// Its diameter.
    pub diameter: Meters,
    /// Its mass a metre: a span carries its own weight, half on each of the bodies it hangs between (`weight.rs`).
    /// A wire rope's is its metallic area times the steel's density, plus a few percent for the strands' lay (Feyrer,
    /// *Wire Ropes*, 2nd ed., 2015, on the rope's weight): about 6 kg/m for 40 mm.
    pub mass: KilogramsPerMeter,
    /// Its axial stiffness `E A`: its tension per unit strain (the metallic area times the rope's modulus, which is
    /// below the wire's own as its strands straighten; Feyrer, *Wire Ropes*, 2nd ed., 2015, on the rope's modulus).
    pub stiffness: Newtons,
    /// Its internal friction as a Kelvin-Voigt retardation time: the damping force over the spring force at a unit
    /// strain rate (the damping ratio at a frequency `ω` is `ω τ / 2`).
    pub retardation: Seconds,
    /// The tension it is laid at: its free length is the laid length over `1 + T / (E A)`, so a load hung at that
    /// tension starts in balance.
    pub tension: Newtons,
}
