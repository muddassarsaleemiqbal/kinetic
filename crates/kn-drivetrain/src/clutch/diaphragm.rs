//! A dry clutch's cover (`machines-drivetrain.md` §2.2): its diaphragm spring's force against travel, the disc's
//! cushion, and the release bearing that lifts the pressure plate.
//!
//! The spring is a coned disc loaded at its outer edge and held on a ring near its inner one, its force on the
//! pressure plate Almen and László's ("The uniform-section disk spring", *Trans. ASME* 58, 1936, 305–314) moved from
//! the disc's own edges to those two circles:
//!
//! ```text
//! F(λ) = π E t λ ln(R/r) / (6 (1 − ν²) (R₁ − r₁)²) · [(H − λ q) (H − λ q / 2) + t²],   q = (R − r) / (R₁ − r₁)
//! ```
//!
//! It rises to a peak, dips past it and rises again (for a cone between √2 and 2√2 times the spring's thickness it
//! never pulls). A new clutch sits past the peak, so as its facings wear and the spring relaxes the clamp first rises
//! over the peak, then falls away.
//!
//! The plate presses on the disc through the waved springs between its facings, `F = F₁ (c / c₁)²` (**estimate**: the
//! curve every maker shapes; squared, it starts soft and ends hard). At rest the two forces balance. The release
//! bearing pushes the fingers in, which lift the plate by the travel over the fingers' ratio; the clamp left is the
//! cushion's at what it is still pressed, gone at the bite point, and the bearing carries the rest of the spring's
//! force over the ratio.

use kn_units::{Meters, Newtons, Pascals};

/// Poisson's ratio of spring steel.
const POISSON: f64 = 0.3;
/// Halvings that place the plate to 1e-15 of the cushion's travel.
const HALVINGS: usize = 50;

/// A diaphragm spring's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Diaphragm {
    /// Its free cone height, `H`.
    pub cone: Meters,
    /// Its thickness, `t`.
    pub thickness: Meters,
    /// Its disc's outer radius, `R`.
    pub outer: Meters,
    /// Its disc's inner radius, where the fingers' slots end, `r`.
    pub inner: Meters,
    /// The radius it presses the plate at, `R₁`.
    pub load: Meters,
    /// The radius of the ring it pivots on, `r₁`.
    pub pivot: Meters,
    /// Young's modulus.
    pub modulus: Pascals,
}

impl Diaphragm {
    /// Its force on the pressure plate when flattened by `travel` there from free, never less than none.
    #[must_use]
    pub fn force(&self, travel: Meters) -> Newtons {
        let (h, t) = (self.cone.value(), self.thickness.value());
        let (outer, inner) = (self.outer.value(), self.inner.value());
        let arm = self.load.value() - self.pivot.value();
        let x = travel.value();
        if x <= 0.0 || arm <= 0.0 || inner <= 0.0 || outer <= inner {
            return Newtons::ZERO;
        }
        let q = x * (outer - inner) / arm;
        let stiff = core::f64::consts::PI * self.modulus.value() * t * libm::log(outer / inner);
        let scale = stiff * x / (6.0 * (1.0 - POISSON * POISSON) * arm * arm);
        Newtons::new((scale * ((h - q) * (h - 0.5 * q) + t * t)).max(0.0))
    }
}

/// The waved springs between a disc's facings, `F = load · (c / travel)²`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cushion {
    /// How far they are pressed at `load`.
    pub travel: Meters,
    /// The force that presses them `travel`.
    pub load: Newtons,
}

impl Cushion {
    /// Their force pressed by `by`.
    #[must_use]
    pub fn force(&self, by: Meters) -> Newtons {
        let share = by.value().max(0.0) / self.travel.value().max(1e-9);
        Newtons::new(self.load.value() * share * share)
    }

    /// How far `force` presses them.
    #[must_use]
    pub fn pressed(&self, force: Newtons) -> Meters {
        let share = force.value().max(0.0) / self.load.value().max(1e-9);
        Meters::new(self.travel.value() * share.sqrt())
    }
}

/// How the release bearing meets the fingers.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Release {
    /// A cable or a rod, with this much free play new. Wear brings the fingers out to the bearing: the play goes, the
    /// bite point climbs the pedal, and a clutch past that is held part released with the pedal up.
    Rod(Meters),
    /// A hydraulic cylinder that follows the fingers and tops itself up, so its travel always starts at them.
    Hydraulic,
}

/// A dry clutch's cover.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cover {
    /// Its diaphragm.
    pub spring: Diaphragm,
    /// How far the diaphragm is flattened, new and engaged.
    pub set: Meters,
    /// The disc's cushion.
    pub cushion: Cushion,
    /// The release bearing's travel over the plate's lift.
    pub fingers: f64,
    /// How much the disc may thin before its self-adjusting ring runs out; none on a plain cover.
    pub adjusts: Meters,
    /// How it is released.
    pub release: Release,
}

impl Cover {
    /// What a disc thinned by `thinned` leaves the spring to take up, m.
    fn untaken(&self, thinned: Meters) -> f64 {
        (thinned.value() - self.adjusts.value()).max(0.0)
    }

    /// How far the cushion is pressed at rest, new, m.
    fn new_press(&self) -> f64 {
        self.cushion.pressed(self.spring.force(self.set)).value()
    }

    /// How far the cushion is pressed at rest with the disc thinned by `thinned`: where its force is the spring's, m.
    fn rest(&self, thinned: Meters) -> f64 {
        let (new, gone) = (self.new_press(), self.untaken(thinned));
        if gone <= 0.0 {
            return new;
        }
        let over = |c: f64| {
            let spring = self.spring.force(Meters::new(self.set.value() - gone - (c - new)));
            self.cushion.force(Meters::new(c)).value() - spring.value()
        };
        let (mut low, mut high) = (0.0, 2.0 * new);
        for _ in 0..HALVINGS {
            let mid = 0.5 * (low + high);
            if over(mid) > 0.0 { high = mid } else { low = mid }
        }
        0.5 * (low + high)
    }

    /// How far the fingers have come out toward the bearing with the disc thinned by `thinned`.
    #[must_use]
    pub fn risen(&self, thinned: Meters) -> Meters {
        Meters::new(self.fingers * (self.untaken(thinned) + self.rest(thinned) - self.new_press()))
    }

    /// The plate's lift from its rest with the bearing pushed `travel`, m.
    fn lift(&self, travel: Meters, thinned: Meters) -> f64 {
        let on = match self.release {
            Release::Hydraulic => travel.value(),
            Release::Rod(play) => travel.value() - play.value() + self.risen(thinned).value(),
        };
        on.max(0.0) / self.fingers.max(1e-9)
    }

    /// The clamp on the disc with the release bearing pushed `travel` and the disc thinned by `thinned`.
    #[must_use]
    pub fn clamp(&self, travel: Meters, thinned: Meters) -> Newtons {
        self.cushion.force(Meters::new(self.rest(thinned) - self.lift(travel, thinned)))
    }

    /// The push on the release bearing there.
    #[must_use]
    pub fn push(&self, travel: Meters, thinned: Meters) -> Newtons {
        let lift = self.lift(travel, thinned);
        if lift <= 0.0 {
            return Newtons::ZERO;
        }
        let rest = self.set.value() - self.untaken(thinned) - (self.rest(thinned) - self.new_press());
        let spring = self.spring.force(Meters::new(rest + lift));
        Newtons::new((spring.value() - self.clamp(travel, thinned).value()).max(0.0) / self.fingers.max(1e-9))
    }

    /// The bearing's travel at the bite point, where letting the pedal up first presses the disc.
    #[must_use]
    pub fn bite(&self, thinned: Meters) -> Meters {
        let open = self.fingers * self.rest(thinned);
        Meters::new(match self.release {
            Release::Hydraulic => open,
            Release::Rod(play) => open + play.value() - self.risen(thinned).value(),
        })
    }
}

#[cfg(test)]
mod tests;
