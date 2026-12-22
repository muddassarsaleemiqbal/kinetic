//! What turns the camshaft (`machines-engines.md` §3): gears or a chain, which are taken to last, or a toothed rubber belt, which does not.
//!
//! - **It wears** by its hours, twice as fast for every 10 K over 90 °C (rubber's rule of ten) and ten times as fast with oil on it (estimates). Worn out, it parts.
//! - **It jumps a tooth** when it is slack or the engine is wrenched backwards: the valves then open and shut late by that angle, and the cylinders fill the worse
//!   for it, `1 − (φ / 60°)²` of what they should (an estimate).
//! - **Parted, the cam stands** with some valves open in every cylinder's turn: nothing is trapped, nothing burns, and the crank runs down. In an engine whose
//!   valves and pistons share the room, the crank's own way drives the pistons into them. The bent valves never shut again, and a new belt alone does not bring the
//!   engine back.

use core::f64::consts::PI;

use kn_math::det;

use super::Engine;
use super::io::Inputs;
use super::step::REST;

/// The heat its life is given at, K, the rise that halves it, K, and how much faster oil eats it.
const HEAT: (f64, f64) = (363.15, 10.0);
const OILED: f64 = 10.0;
/// The jump at which a cylinder fills no more, rad of the crank.
const LOST: f64 = PI / 3.0;
/// What a valve that stands open leaves, m², and what a bent one does.
const STANDS: f64 = 1e-3;
const BENT: f64 = 1.5e-4;
/// The crank speed past which a piston bends what it strikes, rad/s (some 100 rpm).
const STRIKES: f64 = 10.0;

/// A toothed belt that turns an engine's camshaft.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CamBelt {
    /// Its life at 90 °C, h.
    pub life: f64,
    /// The angle of the crank to one of its teeth, rad.
    pub tooth: f64,
    /// Whether the pistons and the open valves meet.
    pub meets: bool,
    /// Whether oil runs on it.
    pub oily: bool,
    worn: f64,
    slipped: f64,
}

impl CamBelt {
    /// A car's: 3,000 h, 18° of the crank a tooth, in an engine whose pistons and valves `meets`.
    #[must_use]
    pub const fn car(meets: bool) -> Self {
        Self { life: 3_000.0, tooth: 0.1 * PI, meets, oily: false, worn: 0.0, slipped: 0.0 }
    }

    /// Runs it for `dt` s with the engine at `t` K.
    fn run(&mut self, t: f64, dt: f64) {
        let faster = det::pow(2.0, (t - HEAT.0) / HEAT.1) * if self.oily { OILED } else { 1.0 };
        self.worn += dt * faster / (3_600.0 * self.life.max(1e-9));
    }

    /// How far worn it is, 1 as it parts.
    #[must_use]
    pub const fn worn(&self) -> f64 {
        self.worn
    }

    /// Wears it by `share` of its life.
    pub const fn age(&mut self, share: f64) {
        self.worn += share;
    }

    /// Whether it has parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.worn >= 1.0
    }

    /// Jumps it over `teeth`.
    pub fn jump(&mut self, teeth: f64) {
        self.slipped += teeth * self.tooth;
    }

    /// How late the valves are, rad of the crank.
    #[must_use]
    pub const fn slipped(&self) -> f64 {
        self.slipped
    }

    /// The share of its charge a cylinder gets, the valves as late as they are.
    pub(super) fn fills(&self) -> f64 {
        let off = self.slipped / LOST;
        (1.0 - off * off).max(0.0)
    }

    /// The opening a piston leaves in a valve it strikes with the crank at `omega`, if it strikes it.
    fn bends(&self, omega: f64) -> Option<f64> {
        let struck = self.meets && omega.abs() > STRIKES && (self.parted() || self.slipped.abs() >= LOST);
        struck.then_some(BENT)
    }

    /// A new belt, timed as it should be. What the old one's end bent stays bent.
    pub const fn renew(&mut self) {
        (self.worn, self.slipped, self.oily) = (0.0, 0.0, false);
    }
}

impl Engine {
    /// The step of the belt that turns the cams, if it has one, and what it leaves of `i`: with the cam standing no fuel is given.
    pub(super) fn turn_cams(&mut self, i: Inputs) -> Inputs {
        let Some(belt) = &mut self.cams else { return i };
        if i.omega.abs() > REST {
            belt.run(i.t_coolant, i.dt);
        }
        if let Some(bent) = belt.bends(i.omega) {
            for c in &mut self.cylinders {
                c.condition.valves = c.condition.valves.max(bent);
            }
        }
        Inputs { fuel_on: i.fuel_on && !belt.parted(), ..i }
    }

    /// What a cam that stands leaves open in every cylinder, m².
    pub(super) fn stood_open(&self) -> f64 {
        if self.cams.is_some_and(|b| b.parted()) { STANDS } else { 0.0 }
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::PI;

    use super::*;
    use crate::engine::knock::petrol;

    const DT: f64 = 1.0 / 240.0;

    /// The engine at `omega` for `seconds`, `warm`: its mean torque over the last half.
    fn pulls(e: &mut Engine, theta: &mut f64, omega: f64, seconds: u32) -> f64 {
        let (mut sum, half) = (0.0, seconds * 120);
        for n in 0..seconds * 240 {
            let i = Inputs { omega, theta: *theta, ..Inputs::warm(0.0, 0.0, DT, 1.0) };
            let out = e.step(&i);
            *theta += omega * DT;
            if n >= half {
                sum += (out.torque - out.damping * omega) / f64::from(half);
            }
        }
        sum
    }

    /// A petrol four pulls less a tooth late. Its belt parted, it pulls no more and only drags; where pistons and valves meet, a new belt gives it no
    /// compression back, and where they do not, all of it. Oil on the belt eats its life ten times as fast.
    #[test]
    fn a_parted_belt_stops_it_and_may_wreck_it() {
        let omega = 3_000.0 * PI / 30.0;
        for meets in [true, false] {
            let mut e = Engine::new(petrol(98.0, 15.0, true, 1.5e5), 0.0, 101_325.0, 293.15, 363.15).unwrap();
            e.cams = Some(CamBelt::car(meets));
            let mut theta = 0.0;
            let sound = pulls(&mut e, &mut theta, omega, 4);
            e.cams.as_mut().unwrap().jump(1.0);
            let late = pulls(&mut e, &mut theta, omega, 4);
            e.cams.as_mut().unwrap().age(1.0);
            let parted = pulls(&mut e, &mut theta, omega, 4);
            e.cams.as_mut().unwrap().renew();
            let renewed = pulls(&mut e, &mut theta, omega, 4);
            println!("meets {meets}: {sound:.0} N·m, a tooth late {late:.0}, parted {parted:.0}, renewed {renewed:.0}");
            assert!((0.80..0.97).contains(&(late / sound)) && parted < 0.0);
            assert!(if meets { renewed < 0.5 * sound } else { (renewed / sound - 1.0).abs() < 0.03 });
        }
        let worn = |oily: bool| {
            let mut b = CamBelt::car(true);
            b.oily = oily;
            b.run(363.15, 3_600.0 * 30.0);
            b.worn()
        };
        assert!((worn(false) - 0.01).abs() < 1e-12 && (worn(true) - 0.1).abs() < 1e-12);
    }
}
