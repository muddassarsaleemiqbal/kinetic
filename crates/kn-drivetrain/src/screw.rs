//! A power screw and the electric jack built on it (`docs/catalogue/electric-machines.md`, `actuator_electric`): a motor, a gear and a screw that
//! pushes a rod.
//!
//! To raise a load `F` a screw of lead `l` and mean diameter `d` takes `F d/2 · (l + π μ' d)/(π d − μ' l)`, and to lower it
//! `F d/2 · (π μ' d − l)/(π d + μ' l)`, with `μ' = μ/cos 15°` on ISO 2904's trapezoidal thread (Shigley, *Mechanical Engineering Design*,
//! ch. 8-2). Where the second is positive the screw **holds** what it carries with no power; where it is negative the load turns the screw,
//! the gear and the motor back. A ball screw is the same law with a tenth of the friction.
//!
//! The jack turns as one body at its motor. Its friction is dry: it opposes whatever turning there is, and with none it takes any torque up to its own
//! at rest, so it neither creeps nor chatters. **Ice** on its rod is a bond that the rod is torn out of (adfreeze of some tenths of a MPa over the
//! wetted length), or the motor stalls against.

use core::f64::consts::{PI, TAU};

use kn_units::{KilogramMetersSquared, Meters, MetersPerSecond, NewtonMeters, Newtons, RadiansPerSecond, Seconds};

/// The cosine of a trapezoidal thread's flank, 15°.
const FLANK: f64 = 0.965_925_826_289_068_3;

/// A screw and its nut.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Screw {
    /// How far its nut goes in a turn.
    pub lead: Meters,
    /// Its thread's mean diameter.
    pub mean: Meters,
    /// Its friction, moving and at rest.
    pub friction: (f64, f64),
}

impl Screw {
    /// A trapezoidal screw of 12 mm and 3 mm lead in a greased bronze or plastic nut.
    pub const TR12: Self = Self { lead: Meters::new(0.003), mean: Meters::new(0.010_5), friction: (0.12, 0.16) };
    /// A ball screw of the same size, 4 mm lead (a maker's 90 %).
    pub const BALL12: Self = Self { lead: Meters::new(0.004), mean: Meters::new(0.012), friction: (0.008, 0.01) };

    /// The torque to raise `load` with friction `mu`, and to lower it: under zero, what the load gives.
    fn torques(self, load: f64, mu: f64) -> (f64, f64) {
        let (l, d) = (self.lead.value(), self.mean.value());
        let mu = mu / FLANK;
        let half = 0.5 * d * load;
        (half * (l + PI * mu * d) / (PI * d - mu * l), half * (PI * mu * d - l) / (PI * d + mu * l))
    }

    /// The torque that raises `load` against its friction, moving.
    #[must_use]
    pub fn raises(self, load: Newtons) -> NewtonMeters {
        NewtonMeters::new(self.torques(load.value(), self.friction.0).0)
    }

    /// The torque that lowers it, moving: negative where the load would run down by itself.
    #[must_use]
    pub fn lowers(self, load: Newtons) -> NewtonMeters {
        NewtonMeters::new(self.torques(load.value(), self.friction.0).1)
    }

    /// The share of the work put into it that raises the load.
    #[must_use]
    pub fn efficiency(self) -> f64 {
        self.lead.value() / (TAU * self.raises(Newtons::new(1.0)).value())
    }

    /// Whether it holds a load by itself, once at rest.
    #[must_use]
    pub fn holds(self) -> bool {
        self.torques(1.0, self.friction.1).1 >= 0.0
    }

    /// What its friction takes beside its lead's own torque under `load`, turning so as to raise it or not, at friction `mu`.
    fn rubs(self, load: f64, raising: bool, mu: f64) -> f64 {
        let own = load.abs() * self.lead.value() / TAU;
        let (up, down) = self.torques(load.abs(), mu);
        if raising { up - own } else { down + own }
    }
}

/// An electric jack: its motor's shaft, its gear, its screw and its rod.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Jack {
    /// Its screw.
    pub screw: Screw,
    /// How many turns its motor makes for one of the screw's, and the gear's efficiency.
    pub gear: (f64, f64),
    /// Its rod's travel.
    pub stroke: Meters,
    /// Its motor's inertia with the gear's on it.
    pub inertia: KilogramMetersSquared,
    /// What its seals and bearings rub, at the motor.
    pub drag: NewtonMeters,
    at: f64,
    rate: f64,
    ice: f64,
}

impl Jack {
    /// One drawn in, at rest.
    #[must_use]
    pub const fn new(
        screw: Screw,
        gear: (f64, f64),
        stroke: Meters,
        inertia: KilogramMetersSquared,
        drag: NewtonMeters,
    ) -> Self {
        Self { screw, gear, stroke, inertia, drag, at: 0.0, rate: 0.0, ice: 0.0 }
    }

    /// How far its rod is out, and how fast it goes.
    #[must_use]
    pub fn rod(&self) -> (Meters, MetersPerSecond) {
        (Meters::new(self.at), MetersPerSecond::new(self.rate * self.pitch()))
    }

    /// Its motor's speed.
    #[must_use]
    pub const fn turns(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }

    /// Whether its rod stands at either end.
    #[must_use]
    pub fn ends(&self) -> [bool; 2] {
        [self.at <= 0.0, self.at >= self.stroke.value()]
    }

    /// Freezes its rod in: a bond of `bond` to tear out of.
    pub const fn freeze(&mut self, bond: Newtons) {
        self.ice = bond.value();
    }

    /// The bond its rod is frozen in by.
    #[must_use]
    pub const fn frozen(&self) -> Newtons {
        Newtons::new(self.ice)
    }

    /// The rod's travel a radian of its motor, m.
    fn pitch(&self) -> f64 {
        self.screw.lead.value() / (TAU * self.gear.0)
    }

    /// Goes on by `dt` with its motor's `torque` at rest, which falls by `damping` a rad/s that it turns at, and `load` pushing its rod in.
    pub fn step(&mut self, torque: NewtonMeters, damping: f64, load: Newtons, dt: Seconds) {
        let (torque, load, dt) = (torque.value(), load.value(), dt.value());
        let (ratio, eta) = self.gear;
        let own = load * self.pitch();
        // What drives it round, and which way that is: the load's own torque and the motor's.
        let drives = torque - own;
        let way = if self.rate == 0.0 { drives.signum() } else { self.rate.signum() };
        let raising = way * load > 0.0;
        let rubs = |mu: f64| self.screw.rubs(load, raising, mu) / (ratio * eta) + self.drag.value();
        let (moving, still) = self.screw.friction;
        if self.ice > 0.0 {
            // What its screw can push with beyond the load tears the bond, or does not.
            let spare = (drives.abs() - rubs(still)) / self.pitch();
            self.rate = 0.0;
            if spare < self.ice {
                return;
            }
            self.ice = 0.0;
        }
        if self.rate == 0.0 && drives.abs() <= rubs(still) {
            return;
        }
        let mass = self.inertia.value();
        let free = (mass * self.rate + dt * drives) / (mass + dt * damping);
        let grip = dt * rubs(moving) / (mass + dt * damping);
        self.rate = if free.abs() <= grip || free * way < 0.0 { 0.0 } else { free - grip * way };
        let to = self.at + dt * self.rate * self.pitch();
        self.at = to.clamp(0.0, self.stroke.value());
        if self.at != to {
            self.rate = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, Seconds};

    use super::{Jack, Screw};

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// Shigley's example 8-1: a square-threaded 32 mm screw, 4 mm pitch, double thread, 0.08 of friction and 6.4 kN: 15.94 N·m to raise and
    /// −0.466 to lower, its collar's left out. Its flanks here are a trapezoid's, so its friction is given as that over their cosine.
    #[test]
    fn a_screws_torques_are_the_textbooks() {
        let square = 0.08 * super::FLANK;
        let s = Screw { lead: Meters::new(0.008), mean: Meters::new(0.030), friction: (square, square) };
        let (up, down) = (s.raises(Newtons::new(6_400.0)).value(), s.lowers(Newtons::new(6_400.0)).value());
        println!("{up:.2} up, {down:.3} down");
        assert!((up - 15.94).abs() < 0.02 && (down + 0.466).abs() < 0.01 && !s.holds());
        assert!(Screw::TR12.holds() && !Screw::BALL12.holds());
        assert!((0.35..0.45).contains(&Screw::TR12.efficiency()) && (0.88..0.94).contains(&Screw::BALL12.efficiency()));
    }

    fn jack(screw: Screw) -> Jack {
        let inertia = KilogramMetersSquared::new(2e-5);
        Jack::new(screw, (10.0, 0.85), Meters::new(0.2), inertia, NewtonMeters::new(0.005))
    }

    /// A kilonewton on its rod and no power: the trapezoidal screw stands, the ball screw runs in to its end. With 0.2 N·m the first raises it, at
    /// the work its efficiencies leave.
    #[test]
    fn one_holds_and_the_other_runs_back() {
        let load = Newtons::new(1_000.0);
        let run = |mut j: Jack, torque: f64, damping: f64, seconds: f64| {
            let mut left = seconds;
            while left > 0.0 {
                // A motor whose torque falls to nothing at 300 rad/s.
                let gives = torque - damping * j.turns().value();
                j.step(NewtonMeters::new(gives), damping, load, DT);
                left -= DT.value();
            }
            j
        };
        let out = run(jack(Screw::TR12), 0.2, 0.2 / 300.0, 90.0);
        assert!(out.ends()[1] && out.turns().value() == 0.0);
        let held = run(out, 0.0, 0.0, 600.0);
        assert_eq!(held.rod().0, out.rod().0);
        let mut ball = run(jack(Screw::BALL12), 0.3, 0.3 / 300.0, 60.0);
        assert!(ball.ends()[1]);
        ball = run(ball, 0.0, 1e-4, 30.0);
        assert!(ball.ends()[0]);
        let on = run(jack(Screw::TR12), 0.2, 0.2 / 300.0, 1.0);
        let torque = 0.2 * (1.0 - on.turns().value() / 300.0);
        let works = torque * on.turns().value() * Screw::TR12.efficiency();
        let raises = 1_000.0 * on.rod().1.value();
        println!("{works:.2} W through its screw, {raises:.2} on its load");
        // Its gear takes a seventh and its seals some.
        assert!(raises > 0.6 * works && raises < 0.85 * works);
    }

    /// Frozen in by 3 kN: 0.1 N·m does not move it, 0.5 tears it out.
    #[test]
    fn ice_holds_a_weak_one() {
        let mut j = jack(Screw::TR12);
        j.freeze(Newtons::new(3_000.0));
        for torque in [0.1, 0.5] {
            for _ in 0..24 {
                j.step(NewtonMeters::new(torque), 0.001, Newtons::ZERO, DT);
            }
            assert_eq!(j.frozen().value() > 0.0, torque < 0.2);
            assert_eq!(j.rod().0.value() > 0.0, torque > 0.2);
        }
    }
}
