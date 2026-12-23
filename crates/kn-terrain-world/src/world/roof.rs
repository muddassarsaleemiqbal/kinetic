//! What stands over the ground and keeps the sky off it: a canopy, a bridge's deck, a shed's roof
//! (`weather-precip.md` §2.4, `weather-radiation.md` §3.2).

use kn_units::Meters;

use super::World;
use crate::coord::{CELL, CellPos};

/// A roof over the ground, four-sided in plan.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Roof {
    /// Its corners' x and z, m, in order round it either way; its outline bulges outward everywhere.
    pub corners: [[f64; 2]; 4],
    /// The height of its underside.
    pub underside: Meters,
}

impl Roof {
    /// A roof round (`x`, `z`), `half` to each side along its own two axes, the first of them turned `yaw` radians from x toward
    /// z.
    #[must_use]
    pub fn new([x, z]: [f64; 2], [long, wide]: [f64; 2], yaw: f64, underside: Meters) -> Self {
        let (s, c) = (libm::sin(yaw), libm::cos(yaw));
        let corner = |a: f64, b: f64| [x + a * long * c - b * wide * s, z + a * long * s + b * wide * c];
        Self { corners: [corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)], underside }
    }

    /// Whether it stands between the ground at `at`, its x, height and z, and what comes down to it drifting `lean` in x and z
    /// for each metre down: straight down for no lean, the wind's speed over the drops' for rain, the sun's slope for its
    /// light.
    #[must_use]
    pub fn over(&self, [x, height, z]: [f64; 3], lean: [f64; 2]) -> bool {
        let above = self.underside.value() - height;
        if above <= 0.0 {
            return false;
        }
        let [px, pz] = [x - lean[0] * above, z - lean[1] * above];
        let [a, b, c, d] = self.corners;
        let turns =
            [[a, b], [b, c], [c, d], [d, a]].map(|[p, q]| (q[0] - p[0]) * (pz - p[1]) - (q[1] - p[1]) * (px - p[0]));
        turns.iter().all(|t| *t >= 0.0) || turns.iter().all(|t| *t <= 0.0)
    }
}

impl World {
    /// Sets the roofs that stand over the ground from now on.
    pub fn set_roofs(&mut self, roofs: Vec<Roof>) {
        self.roofs = roofs;
    }

    /// The roofs over the ground.
    #[must_use]
    pub fn roofs(&self) -> &[Roof] {
        &self.roofs
    }

    /// The middle of `cell` on the ground: its x, height and z, m.
    pub(super) fn middle(&self, cell: CellPos) -> [f64; 3] {
        let middle = |k: i64| (i32::try_from(k).map_or(f64::MAX, f64::from) + 0.5) * CELL.value();
        [middle(cell.x), self.surface(cell), middle(cell.z)]
    }

    /// Whether a roof stands between the middle of `cell` and what comes down to it drifting `lean` ([`Roof::over`]).
    #[must_use]
    pub fn sheltered(&self, cell: CellPos, lean: [f64; 2]) -> bool {
        if self.roofs.is_empty() {
            return false;
        }
        let at = self.middle(cell);
        self.roofs.iter().any(|r| r.over(at, lean))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A canopy 10 m by 6 m, 4 m up over level ground. Rain driven a metre along x for each metre it falls lands 4 m on, so
    /// the 4 m along its windward edge get wet and 4 m past its lee edge stay dry; ground higher than it is out in the rain.
    #[test]
    fn a_roof_keeps_off_what_falls_from_over_it() {
        let roof = Roof::new([0.0, 0.0], [5.0, 3.0], 0.0, Meters::new(4.0));
        let under = |x: f64, z: f64| roof.over([x, 0.0, z], [0.0, 0.0]);
        assert!(under(4.9, 2.9) && under(-4.9, -2.9) && !under(5.1, 0.0) && !under(0.0, 3.1));
        let driven = |x: f64| roof.over([x, 0.0, 0.0], [1.0, 0.0]);
        assert!(!driven(-1.1) && driven(-0.9) && driven(8.9) && !driven(9.1));
        assert!(!roof.over([0.0, 4.5, 0.0], [0.0, 0.0]));
        // Turned a quarter, its long side lies along z.
        let turned = Roof::new([0.0, 0.0], [5.0, 3.0], core::f64::consts::FRAC_PI_2, Meters::new(4.0));
        assert!(turned.over([0.0, 0.0, 4.9], [0.0; 2]) && !turned.over([4.9, 0.0, 0.0], [0.0; 2]));
    }
}
