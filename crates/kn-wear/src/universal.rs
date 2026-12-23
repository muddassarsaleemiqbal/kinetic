//! The needle bearings of a universal joint's cross, or the balls of a constant-velocity joint, and the rubber boot that keeps their
//! grease in (`universal_joint`, `cv_joint`; `machines-drivetrain.md` §5.1, `damage-wear-wear-faults.md` §2.4).
//!
//! Neither turns round and round: a joint bent by `β` rocks its needles through `β` and back, both ways, in each turn of its shaft, four
//! times `β` in all, and a joint that runs straight hardly rolls them. So its bearings take `2 β / π` of a turn for each of the
//! shaft's, under the torque over their own arm, more by `1 / cos β` on the yoke that is driven, and spend their life by ISO 281 ([`Bearing`]):
//! as `β T^(10/3)` for needles, as makers' tables of drive shafts have it, and `β T³` for balls.
//!
//! - **Greased,** half clean, it lasts what its maker rates it at, which is what its bearings' own rating is worked back from.
//! - **Its boot torn,** or never greased, its grease is flung out as it turns, and dust comes in (§2.4's 0.05 and 0.1).
//! - **Worn,** its cups have play, felt as so much lash either way; worn out, its needles are gone and the cross breaks out of its yoke.

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, Radians, Seconds};

use crate::bearing::{Bearing, BearingStage, Rolling};

/// The film's viscosity ratio and ISO 281's contamination factor, well greased, and torn open or dry.
const GREASED: [f64; 2] = [1.0, 0.5];
const DRY: [f64; 2] = [0.1, 0.05];
/// How long a torn joint's grease lasts at 540 rpm, s: two thirds of it gone in five hours (an estimate), as many turns at any speed.
const FLUNG: f64 = 18_000.0 * 56.5;
/// The least a joint is taken to rock its needles: under it they dent their races in one place instead (makers' tables of
/// drive shafts start at 3°).
const LEAST: f64 = 0.052_36;
/// A roller bearing's fatigue limit over its rating: a tenth or so (ISO 281 §B.3.3's `C₀ / 8.2`).
const LIMIT: f64 = 0.12;

/// How a joint of this kind is rated: the torque it carries for so many turns, bent so far.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JointRating {
    /// Needles in a cross ([`Rolling::Roller`]) or balls in a race ([`Rolling::Ball`]).
    pub kind: Rolling,
    /// The torque.
    pub torque: NewtonMeters,
    /// The angle it is bent.
    pub bent: Radians,
    /// The turns of its shaft.
    pub turns: f64,
    /// The arm its torque is carried on, from the shaft's middle to the needles' or the balls'.
    pub arm: Meters,
}

impl JointRating {
    /// A farm drive shaft's of size four: 460 N·m at 540 rpm bent 25° for 1,000 hours, on a cross 75 mm over its cups.
    #[must_use]
    pub const fn farm() -> Self {
        Self {
            kind: Rolling::Roller,
            torque: NewtonMeters::new(460.0),
            bent: Radians::new(0.436_332),
            turns: 32.4e6,
            arm: Meters::new(0.028),
        }
    }

    /// What a bearing carries of `torque`, N, bent by `angle`, rad: two share it, one at either end of a cross's arm.
    fn load(&self, torque: f64, angle: f64) -> Newtons {
        let arm = 2.0 * det::max(self.arm.value() * det::cos(angle), 1e-4);
        Newtons::new(torque.abs() / arm)
    }

    /// The rating of its bearings that gives it that life.
    fn bearing(&self) -> Bearing {
        let load = self.load(self.torque.value(), self.bent.value());
        let rolls = rolls(self.turns, self.bent.value());
        let of = |c: f64| Bearing::ball(Newtons::new(c), Newtons::new(LIMIT * c)).of(self.kind);
        // The life hangs on the rating's cube or so, and its film's factor on it again.
        let rating = (0..40).fold(2.0 * load.value(), |c, _| {
            let lasts = of(c).modified_life(load, GREASED[0], GREASED[1]);
            c * det::pow(rolls / lasts, 0.2)
        });
        of(rating)
    }
}

/// The turns a bent joint's bearings roll through in `turns` of its shaft.
fn rolls(turns: f64, bent: f64) -> f64 {
    turns.abs() * 2.0 * det::max(bent.abs(), LEAST) / core::f64::consts::PI
}

/// A universal joint's or a constant-velocity joint's bearings, and its boot.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WornJoint {
    rating: JointRating,
    bearing: Bearing,
    /// The share of its grease that it has left.
    grease: f64,
    /// Whether its boot, or its cups' seals, are torn.
    pub torn: bool,
}

impl WornJoint {
    /// A new one, greased.
    #[must_use]
    pub fn new(rating: JointRating) -> Self {
        Self { rating, bearing: rating.bearing(), grease: 1.0, torn: false }
    }

    /// Fills it with fresh grease: a torn boot loses that as well.
    pub const fn grease(&mut self) {
        self.grease = 1.0;
    }

    /// Turns it at `rate`, rad/s, for `dt`, carrying `torque` and bent by `bent`.
    pub fn turn(&mut self, torque: NewtonMeters, bent: Radians, rate: f64, dt: Seconds) {
        let angle = rate.abs() * dt.value();
        if self.torn {
            self.grease *= det::exp(-angle / FLUNG);
        }
        let [film, clean] = [0, 1].map(|k| {
            let of = |s: [f64; 2]| s.get(k).copied().unwrap_or(0.0);
            of(DRY) + (of(GREASED) - of(DRY)) * self.grease
        });
        let load = self.rating.load(torque.value(), bent.value());
        self.bearing.turn(rolls(angle / core::f64::consts::TAU, bent.value()), load, film, clean);
    }

    /// The share of its life spent, and the share of its grease that is left.
    #[must_use]
    pub const fn spent(&self) -> (f64, f64) {
        (self.bearing.consumed(), self.grease)
    }

    /// How far one of its yokes turns before the other does, for its bearings' play.
    #[must_use]
    pub fn lash(&self) -> Radians {
        Radians::new(self.bearing.play().value() / det::max(self.rating.arm.value(), 1e-4))
    }

    /// Whether its needles or its balls are gone, and the joint with them.
    #[must_use]
    pub fn gone(&self) -> bool {
        self.bearing.stage() == BearingStage::Seized
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{NewtonMeters, Radians, Seconds};

    use super::{JointRating, WornJoint};

    /// How long a farm shaft's joint lasts at 540 rpm, h, in steps of `every` h.
    fn hours(torque: f64, degrees: f64, torn: bool, every: f64) -> f64 {
        let mut joint = WornJoint::new(JointRating::farm());
        joint.torn = torn;
        let mut run = 0.0;
        while !joint.gone() && run < 1e6 {
            joint.turn(
                NewtonMeters::new(torque),
                Radians::from_degrees(degrees),
                540.0 * core::f64::consts::TAU / 60.0,
                Seconds::new(3_600.0 * every),
            );
            run += every;
        }
        run
    }

    /// It lasts its rated 1,000 hours; bent half as far twice that (and by the cosines `(0.976 / 0.906)^(10/3)` = 1.28 more, or a little
    /// over that for its film's factor); and a tenth more torque takes a third of it or so. A torn boot leaves it a tenth of its life.
    #[test]
    fn it_lasts_its_rated_hours_and_a_torn_boot_ends_it_early() {
        let rated = hours(460.0, 25.0, false, 1.0);
        assert!((rated - 1_000.0).abs() < 3.0, "{rated}");
        let straighter = hours(460.0, 12.5, false, 5.0) / rated;
        let harder = hours(506.0, 25.0, false, 1.0) / rated;
        let torn = hours(460.0, 25.0, true, 0.5) / rated;
        println!("{straighter} {harder} {torn}");
        assert!((2.5..3.3).contains(&straighter), "{straighter}");
        assert!((0.55..0.75).contains(&harder), "{harder}");
        assert!((0.02..0.4).contains(&torn), "{torn}");
    }
}
