//! Whether a loaded slope holds on one slip surface: Bishop's simplified method of slices, its plane included.
//!
//! The ground is cut into upright slices, and the soil over a circular arc through the toe is held to turning about
//! the arc's centre (Bishop, *The use of the slip circle in the stability analysis of slopes*, Géotechnique 5(1),
//! 1955; Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §15.10). At a factor of safety `F`, with `W` a
//! slice's weight and load, `b` its width and `α` its base's slope, the arc holds where
//!
//! ```text
//! Σ (c b + W tan φ) / (cos α + sin α tan φ / F)  ≥  F Σ W sin α
//! ```
//!
//! Only whether it holds is asked here, so `F` is 1 and nothing is iterated. An arc of no curvature is a plane, on which
//! this is the sliding wedge's own balance: Culmann's, and with a load `q` all over its crest a face stands to
//! `H_c − 2 q / γ`, `H_c` its height without ([`super::culmann_height`]).

/// Each slice's base is cut into this many, which a steep slip runs far down in one slice's width.
const PARTS: u32 = 4;
/// The steepest a bowed slip may come up, as a slope: 80°.
const STEEPEST: f64 = 5.67;

/// One upright slice of the ground along a line from behind a crest to a face's toe.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Slice {
    /// The ground's height over its middle, m.
    pub top: f64,
    /// What stands on it, Pa: loose soil and loads.
    pub load: f64,
}

/// A slip surface: an arc from a toe up to the ground behind a crest, a plane where it is not bowed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slip {
    /// How far behind the toe it comes up, m.
    pub run: f64,
    /// The heights it leaves the toe and comes up at, m.
    pub toe: f64,
    /// See [`Slip::toe`].
    pub head: f64,
    /// How far it is bowed down from the straight line between them, of that line's length.
    pub bow: f64,
}

impl Slip {
    /// Its height `x` metres behind the toe, and its slope there, rising from the toe.
    #[must_use]
    pub fn at(&self, x: f64) -> (f64, f64) {
        let (run, drop) = (self.run, self.head - self.toe);
        if self.bow <= 0.0 {
            return (self.toe + drop * x / run, drop / run);
        }
        // About a centre over the chord's middle.
        let chord = libm::sqrt(run * run + drop * drop);
        let radius = chord * (1.0 + 4.0 * self.bow * self.bow) / (8.0 * self.bow);
        let out = radius - self.bow * chord;
        let (cx, cy) = (0.5 * run - drop / chord * out, self.toe + 0.5 * drop + run / chord * out);
        let across = (x - cx).clamp(-0.999 * radius, 0.999 * radius);
        let under = libm::sqrt(radius * radius - across * across);
        (cy - under, across / under)
    }

    /// Whether it is bowed so far that it leans back over itself where it comes up, or nearly: its lower half, which is
    /// what it is read on, then no longer comes up at its head.
    fn leans(&self) -> bool {
        let (up, slope) = self.at(self.run);
        self.bow > 0.0 && (slope > STEEPEST || (up - self.head).abs() > 1e-6 * (self.run + self.head - self.toe))
    }

    /// What it has to spare, N per metre of face: what holds the soil over it less what drives that down it, negative
    /// where it slips.
    ///
    /// `slices` cut its run evenly, the first at the back. `soil` gives a slice's soil at a height: its unit weight
    /// above it (N/m³), and at it its cohesion (Pa) and the tangent of its friction angle. `None` where it does not
    /// fall to its toe, leans back over itself, or carries nothing.
    #[must_use]
    pub fn spare(&self, slices: &[Slice], soil: impl Fn(usize, f64) -> (f64, f64, f64)) -> Option<f64> {
        let count = f64::from(u32::try_from(slices.len()).ok()?);
        if self.run <= 0.0 || self.head <= self.toe || count <= 0.0 || self.leans() {
            return None;
        }
        let width = self.run / count;
        let (mut holds, mut drives, mut carried) = (0.0, 0.0, 0.0);
        let part = width / f64::from(PARTS);
        for ((k, slice), front) in slices.iter().enumerate().zip(0u32..) {
            for j in 0..PARTS {
                let (base, slope) = self.at(self.run - f64::from(front) * width - (f64::from(j) + 0.5) * part);
                let deep = slice.top - base;
                if deep <= 0.0 {
                    continue;
                }
                let (unit_weight, cohesion, friction) = soil(k, base);
                let weight = (unit_weight * deep + slice.load) * part;
                let cos = 1.0 / libm::sqrt(1.0 + slope * slope);
                let sin = slope * cos;
                holds += (cohesion * part + weight * friction) / (cos + sin * friction).max(0.1);
                drives += weight * sin;
                carried += weight;
            }
        }
        (carried > 0.0).then_some(holds - drives)
    }
}
