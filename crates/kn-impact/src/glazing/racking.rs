//! A pane in a frame that is wrenched out of square (`damage-wear-impacts.md` §5): the frame leans by a shear while the
//! pane keeps its shape, turning in its rebate until two corners of it meet the frame. That takes a drift of `2 c₁ (1 +
//! h c₂ / (b c₁))` across the pane's height `h`, `c₁` the gap at its sides and `c₂` that at its head and sill (Bouwkamp and
//! Meehan, *Drift limitations imposed by glass*, 2nd World Conf. Earthquake Eng., 1960; ASCE 7-16 §13.5.9). From there it
//! must take the frame's shape, a shear stress `G γ` whose tension, as great, runs from corner to corner. A frame wound out
//! of its plane, one corner `w` off the other three's, winds the pane at once: `G t w / (b h)` on its faces.
//!
//! A bonded windscreen is the same pane: its bead is so soft (a polyurethane of 2 MPa, 10 mm wide and 5 thick, passes on
//! 5 MPa by the time the flange meets the glass) that it is the flange that breaks it.

use kn_units::Meters;

use super::{Glazing, Kind, Pane};

/// Soda-lime glass's shear modulus, Pa: 70 GPa over `2 (1 + 0.22)`.
const SHEAR: f64 = 70e9 / 2.44;
/// The tension a toughened pane's faces bear, its temper's 80 to 100 MPa of squeeze with the glass's own, and that a
/// laminated pane's annealed plies do, Pa (`damage-wear-impacts.md` §5).
const TOUGHENED: f64 = 135e6;
const ANNEALED: f64 = 55e6;
/// Polycarbonate's shear modulus, Pa, 2.35 GPa over `2 (1 + 0.37)`, and the tension it yields at (ISO 527, a general sheet
/// grade's); and acrylic's, 3.2 GPa over the same, and the tension it cracks at.
const POLYCARBONATE: (f64, f64) = (2.35e9 / 2.74, 62e6);
const ACRYLIC: (f64, f64) = (3.2e9 / 2.74, 72e6);

/// The pane's size and the gaps round it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rebate {
    /// The pane's width and height.
    pub size: [Meters; 2],
    /// Its thickness.
    pub thickness: Meters,
    /// The gap at each side, and at the head and the sill.
    pub gaps: [Meters; 2],
}

impl Rebate {
    /// The shear, rad, its frame leans before the pane's corners meet it.
    #[must_use]
    pub fn clear(&self) -> f64 {
        let ([b, h], [c1, c2]) = (self.size, self.gaps);
        2.0 * (c1 / h + c2 / b)
    }

    /// The greatest tension in a glass pane, Pa, its frame leaning by `shear`, rad, and one corner of it `warp` out of the
    /// plane of the others.
    #[must_use]
    pub fn tension(&self, shear: f64, warp: Meters) -> f64 {
        SHEAR * self.sheared(shear, warp)
    }

    /// The greatest shear the pane itself takes.
    fn sheared(&self, shear: f64, warp: Meters) -> f64 {
        let [b, h] = self.size;
        let wound = self.thickness / b * (warp / h);
        (shear.abs() - self.clear()).max(0.0) + wound.abs()
    }
}

impl Glazing {
    /// Its frame wrenched to `shear`, rad, and `warp`: a toughened pane dices whole, a laminated one's plies crack from
    /// corner to corner and craze the more it is racked, its interlayer holding it.
    pub fn rack(&mut self, rebate: &Rebate, shear: f64, warp: Meters) {
        let tension = rebate.tension(shear, warp);
        match (self.kind, self.pane) {
            (Kind::Toughened { .. }, Pane::Intact) if tension > TOUGHENED => self.pane = Pane::Diced,
            (Kind::Laminated { .. }, Pane::Intact | Pane::Cracked { .. }) if tension > ANNEALED => {
                let earlier = if let Pane::Cracked { density } = self.pane { density } else { 0.0 };
                self.pane = Pane::Cracked { density: earlier.max(1.0 - ANNEALED / tension) };
            }
            (Kind::Polycarbonate { .. }, Pane::Intact | Pane::Bowed { .. }) => {
                let past = 1.0 - POLYCARBONATE.1 / (POLYCARBONATE.0 * rebate.sheared(shear, warp)).max(1.0);
                let earlier = if let Pane::Bowed { share } = self.pane { share } else { 0.0 };
                if past > earlier {
                    self.pane = Pane::Bowed { share: past };
                }
            }
            (Kind::Acrylic { .. }, Pane::Intact) if ACRYLIC.0 * rebate.sheared(shear, warp) > ACRYLIC.1 => {
                self.pane = Pane::Cracked { density: 0.5 };
            }
            _ => {}
        }
    }
}
