//! The lower arm that holds a strut's foot, and what a kerb does to it (`damage-wear-impacts.md` §6.3).
//!
//! A strut's top turns in the body and its foot stands on the arm's ball. A push on the wheel, across or along the car, turns the strut about its top, and only the arm is there to stop that: `P = M / H`, `M` the push's
//! moment about the top and `H` how far down the ball is. Past what the arm holds it folds. Its ball stays where that leaves it, `H sin θ` nearer the body or further back, and the wheel leans with its strut by `θ`: its
//! camber from a push across, its caster from one along.
//!
//! **What it holds** is what a maker asks of it: five times the load of its wheel, in the kerb strike test (Lee and Kim, "Design of front lower control arm considering buckling strength and durability strength",
//! *Journal of the Korean Society of Industrial Application* 13(2), 2010, pp. 77–84: 16.2 kN for a wheel's 3.19 kN, by a pressed arm of 2.5 mm sheet), which pushes it back. Across the car it is pushed along its own front leg and holds [`ACROSS`] times that (an estimate: the tie rod beside it, which costs less, is to bend first).

use kn_units::{Meters, NewtonMeters, Newtons, Radians};

/// What it holds, over its wheel's load standing.
const HOLDS: f64 = 5.0;
/// How much more across the car.
const ACROSS: f64 = 2.5;

/// An arm.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Arm {
    /// What it holds at its ball before it folds, pushed back and pushed across the car.
    pub holds: [Newtons; 2],
    /// How far under the strut's top its ball is.
    pub reach: Meters,
}

impl Arm {
    /// One made for a wheel that carries `load` standing.
    #[must_use]
    pub fn made_for(load: Newtons, reach: Meters) -> Self {
        Self { holds: [load * HOLDS, load * (HOLDS * ACROSS)], reach }
    }

    /// The moments about the strut's top it folds at, pushed back and pushed across.
    #[must_use]
    pub fn folds_at(&self) -> [NewtonMeters; 2] {
        self.holds.map(|p| NewtonMeters::new(p.value() * self.reach.value()))
    }

    /// How far its ball has come for a strut that leans by `lean`.
    #[must_use]
    pub fn moved(&self, lean: Radians) -> Meters {
        Meters::new(self.reach.value() * libm::sin(lean.value()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The arm of Lee and Kim's test: 325 kgf on its wheel, 5.1 times that held once it was mended, 3.1 before.
    #[test]
    fn an_arm_holds_five_times_its_wheel() {
        let g = 9.806_65;
        let arm = Arm::made_for(Newtons::new(325.0 * g), Meters::new(0.6));
        let [back, across] = arm.holds.map(Newtons::value);
        assert!((back / (1_654.0 * g) - 1.0).abs() < 0.03 && across > 2.0 * back, "{back} {across}");
        assert!((arm.folds_at()[0].value() - 0.6 * back).abs() < 1e-9);
        assert!((arm.moved(Radians::new(0.05)).value() - 0.6 * libm::sin(0.05)).abs() < 1e-12);
    }
}
