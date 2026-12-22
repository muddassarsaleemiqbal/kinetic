//! A plate between its frames under a pressure spread over it (`damage-wear-impacts.md` §4.2; `air-water-hydro.md` §4.3):
//! a wave's slam on a hull's bottom, a flood against a bulkhead.
//!
//! A bay of plate `t` thick with clamped edges `s = 2R` apart gives way as a strip across them, at `p_c = 4 f_y t²/s²`
//! (its hinges' `16 M_p/s²`). Pressed past that it does not go through: as it bows it hangs from its edges by its own
//! stretch, and stands at the depth `w` where
//!
//! ```text
//! p/p_c = 1 + (w/t)²  to w = t,  2 w/t  from there
//! ```
//!
//! (N. Jones, *Structural Impact*, 2nd ed., 2012, §2.9: a fully clamped beam or long plate, rigid and plastic). A
//! pressure that lasts longer than the plate takes to bow, some milliseconds, does as a steady one. A shorter one, or a
//! hull too light to push it that far, stops where its work runs out: `½ ∫ p dw` over each square metre, as the strip
//! bows to a ridge.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_units::{Joules, Meters, Pascals};

use crate::{Cage, Panel};

impl Panel {
    /// The pressure at which a bay of it gives way, its frames twice its reach apart.
    #[must_use]
    pub fn collapse(&self) -> Pascals {
        let across = self.thickness.value() / self.reach.value().max(1e-9);
        self.yield_strength * (across * across)
    }

    /// How deep a bay stands under `pressure`, nothing until it gives way.
    #[must_use]
    pub fn pressed(&self, pressure: Pascals) -> Meters {
        let over = pressure.value() / self.collapse().value().max(f64::MIN_POSITIVE);
        let t = self.thickness.value();
        Meters::new(if over <= 1.0 {
            0.0
        } else if over <= 2.0 {
            t * det::sqrt(over - 1.0)
        } else {
            0.5 * t * over
        })
    }

    /// The work of pressing each square metre of a bay `depth` deep, J/m².
    #[must_use]
    pub fn pressing(&self, depth: Meters) -> f64 {
        let (t, w) = (self.thickness.value().max(f64::MIN_POSITIVE), depth.value().max(0.0));
        let r = w / t;
        let up_to = if r <= 1.0 { r + r * r * r / 3.0 } else { r * r + 1.0 / 3.0 };
        0.5 * self.collapse().value() * t * up_to
    }

    /// How deep a bay already `depth` deep stands after `pressure` with `work` J on each square metre behind it.
    #[must_use]
    pub fn press(&self, depth: Meters, pressure: Pascals, work: f64) -> Meters {
        let most = self.pressed(pressure);
        if most <= depth || work <= 0.0 {
            return depth;
        }
        let reached = self.pressing(depth) + work;
        if self.pressing(most) <= reached {
            return most;
        }
        // The work grows with the depth, so the depth it comes to lies between: halved down to a rounding.
        let (mut low, mut high) = (depth.value(), most.value());
        for _ in 0..60 {
            let middle = 0.5 * (low + high);
            if self.pressing(Meters::new(middle)) < reached { low = middle } else { high = middle }
        }
        Meters::new(low)
    }
}

impl Cage {
    /// `pressure` on the bay of `panel` about `at` (the panel's frame), with `work` J behind each square metre of it: dents
    /// it as deep as it stands under that, tearing it where the panel does. Gives the plastic work it took, over a bay's
    /// `π R²`.
    pub fn press(&mut self, panel: &Panel, at: DVec3, pressure: Pascals, work: f64) -> Joules {
        let had = Meters::new(self.depth_at(at));
        let has = panel.press(had, pressure, work);
        if has <= had {
            return Joules::new(0.0);
        }
        self.strike(panel, at, panel.energy(has) - panel.energy(had));
        let r = panel.reach.value();
        Joules::new((panel.pressing(has) - panel.pressing(had)) * PI * r * r)
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_units::{Meters, Pascals};

    use crate::{Cage, Character, Panel};

    /// 5 mm of 235 MPa steel on frames 0.8 m apart, by hand: it gives way at 36.7 kPa (`4 · 235e6 · 0.005²/0.8²`),
    /// stands 5 mm deep under twice that and 34.0 mm under 500 kPa, for 4.29 kJ on each square metre; with 2 kJ/m²
    /// behind the pressure it stops at 23.2 mm.
    #[test]
    fn a_bay_of_plate_stands_where_its_stretch_holds_the_pressure() {
        let plate = Panel {
            thickness: Meters::new(0.005),
            yield_strength: Pascals::new(235e6),
            ultimate: Pascals::new(360e6),
            ductility: 0.25,
            crease: 0.0,
            reach: Meters::new(0.4),
            character: Character::Ductile,
        };
        let near = |a: f64, b: f64| (a / b - 1.0).abs() < 2e-3;
        let collapse = plate.collapse();
        assert!(near(collapse.value(), 36_719.0), "{collapse}");
        assert!(plate.pressed(collapse * 0.99).value() == 0.0 && near(plate.pressed(collapse * 2.0).value(), 0.005));
        let deep = plate.pressed(Pascals::new(500e3));
        assert!(
            near(deep.value(), 0.034_04) && near(plate.pressing(deep), 4_285.0),
            "{deep}, {}",
            plate.pressing(deep)
        );
        let short = plate.press(Meters::new(0.0), Pascals::new(500e3), 2_000.0);
        assert!(near(short.value(), 0.023_16), "{short}");
        assert_eq!(plate.press(deep, Pascals::new(400e3), 1e9), deep, "a softer slam deepens nothing");
        let mut cage = Cage::flat(4.0, 2.0, 40, 20, 1.0);
        cage.press(&plate, DVec3::new(0.5, 0.0, 0.0), Pascals::new(500e3), 1e9);
        assert!(near(cage.depths().iter().fold(0.0, |a: f64, &b| a.max(b)), 0.034_04) && cage.hole().value() == 0.0);
    }
}
