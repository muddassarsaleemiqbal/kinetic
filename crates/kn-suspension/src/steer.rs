//! A rack and pinion on its column, and what helps it (`catalogue/suspension-steering.md`, `steering_rack`).
//!
//! The driver turns the column against a torsion bar over the pinion. How far that twists is all the helper goes by, so
//! what the driver feels is the bar's torque: the rack's own load, less what the helper takes of it. With no pump turning or
//! no current, the bar twists to its stops and the driver moves the wheels alone.
//!
//! **Hydraulic.** The bar turns a rotary valve in its sleeve: a pump's steady flow divides between two ways to the tank, each
//! past an edge that opens and one that closes as the bar twists. With `q = C A √p` past each, a flow `Q`, a piston of area
//! `S` going at `u`, and the edges at `A(1 ± x)`,
//! `Δp = ((Q − S u) / (2 C A (1 − x)))² − ((Q + S u) / (2 C A (1 + x)))²`:
//! little at the middle, and more and more as the closing edges near their end. A rack run faster than its pump follows
//! loses its help, which is why a slow engine's wheel goes heavy when it is spun, and pushes its own oil round. That is this module's own sum.
//!
//! **Electric.** A motor on the rack pushes as its program asks for the bar's torque and the road speed, as far as it has the
//! force and the power.

pub mod pump;

use core::f64::consts::TAU;

use kn_units::{
    CubicMetersPerSecond, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeters,
    NewtonMetersPerRadian, Newtons, Pascals, Radians, SquareMeters, Watts,
};

/// Steering oil's density, kg/m³, and its edges' discharge coefficient.
const DENSITY: f64 = 860.0;
const JET: f64 = 0.6;
/// What is left open of an edge that has closed: its leak, over its opening at the middle.
const LEAK: f64 = 0.02;
/// A power steering's two lines from its valve to its cylinder, end to end, m, and the area of one, m²: 4 m of 10 mm, an estimate.
const LINES: (f64, f64) = (4.0, 7.85e-5);

/// A rack, its pinion and the column over it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rack {
    /// How far a turn of the pinion moves it.
    pub turn: Meters,
    /// How far it goes each way.
    pub travel: Meters,
    /// Its mass.
    pub mass: Kilograms,
    /// Its friction in its guides and seals.
    pub friction: Newtons,
    /// Its torsion bar.
    pub bar: NewtonMetersPerRadian,
    /// The twist its stops take it at.
    pub stops: Radians,
    /// The wheel in the driver's hands, its column with it.
    pub inertia: KilogramMetersSquared,
    /// Their friction.
    pub drag: NewtonMeters,
}

impl Rack {
    /// How far it goes for each radian of its pinion, m.
    #[must_use]
    pub fn reach(&self) -> f64 {
        self.turn.value() / TAU
    }

    /// How much a radian adds past its stops, N·m/rad: the splines' stiffness, fifty bars', an estimate that holds.
    #[must_use]
    pub fn firm(&self) -> f64 {
        50.0 * self.bar.value()
    }

    /// Its bar twisted by `twist`: its torque, and how much more a radian adds. Past its stops the column is on the pinion.
    #[must_use]
    pub fn torque(&self, twist: Radians) -> (NewtonMeters, NewtonMetersPerRadian) {
        let (bar, stops) = (self.bar.value(), self.stops.value());
        let past = twist.value().abs() - stops;
        let firm = self.firm();
        if past > 0.0 {
            let torque = (bar * stops + firm * past).copysign(twist.value());
            (NewtonMeters::new(torque), NewtonMetersPerRadian::new(firm))
        } else {
            (NewtonMeters::new(bar * twist.value()), self.bar)
        }
    }
}

/// A rack's help now.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Help {
    /// Its push on the rack, N, positive the way a positive twist turns it.
    pub force: f64,
    /// The push the twist asks for, past what it can give, N.
    pub asked: f64,
    /// The most it can give either way, N.
    pub most: f64,
    /// How much more a radian of twist adds, N.
    pub rises: f64,
    /// How much less each metre a second of rack that way leaves it, N·s/m.
    pub damping: f64,
    /// The power it takes: the pump's shaft's, or the battery's.
    pub power: f64,
}

/// A rack helped by a pump's oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hydraulic {
    /// Its piston on the rack.
    pub piston: SquareMeters,
    /// Each of its valve's edges at the middle.
    pub edge: SquareMeters,
    /// The twist that closes one.
    pub closes: Radians,
    /// The pressure its pump's relief valve holds it to.
    pub relief: Pascals,
}

impl Hydraulic {
    /// Its help with `flow` from its pump, its bar twisted by `twist` and its rack going at `rate`.
    #[must_use]
    pub fn help(&self, flow: CubicMetersPerSecond, twist: Radians, rate: MetersPerSecond) -> Help {
        let edge = JET * self.edge.value() * libm::sqrt(2.0 / DENSITY);
        let (q, s) = (flow.value().max(0.0), self.piston.value());
        // The signs of a turn to the right; one to the left is its mirror.
        let way = if twist.value() < 0.0 { -1.0 } else { 1.0 };
        let (x, u) = (twist.value().abs() / self.closes.value(), rate.value() * way);
        // The pressures over the shutting and the opening edges, for the flow each side's take or give adds to.
        let over = |oil: f64, open: f64| {
            let v = oil / (2.0 * edge * open.max(LEAK));
            v * v.abs()
        };
        let at = |x: f64, u: f64| {
            let (shut, wide) = (over(q - s * u, 1.0 - x), over(q + s * u, 1.0 + x));
            if shut + wide >= 0.0 {
                return shut - wide;
            }
            // Its piston takes more than its pump gives: the rest comes from the tank by a check valve, and it only pushes
            // its own oil round.
            let v = s * u / (edge * ((1.0 - x).max(LEAK) + 1.0 + x));
            -2.0 * v * v.abs()
        };
        let most = s * self.relief.value();
        let (dx, du) = (1e-4, 1e-4);
        let load = at(x, u);
        let supply = (over(q - s * u, 1.0 - x) + over(q + s * u, 1.0 + x)).clamp(0.0, self.relief.value());
        Help {
            force: way * (s * load).clamp(-most, most),
            asked: way * s * load,
            most,
            rises: (s * (at(x + dx, u) - load) / dx / self.closes.value()).max(0.0),
            damping: (s * (load - at(x, u + du)) / du).max(0.0),
            power: supply * q,
        }
    }
}

/// A rack helped by a motor on it, and its program.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Electric {
    /// The most it pushes.
    pub most: Newtons,
    /// The most power it has for that.
    pub power: Watts,
    /// What it burns in its windings pushing its most, held still.
    pub windings: Watts,
    /// The bar's torque it lets pass before it helps.
    pub from: NewtonMeters,
    /// The one it gives its most at, parked.
    pub full: NewtonMeters,
    /// The road speed at which it gives half its parking help.
    pub halves: MetersPerSecond,
    /// What its rotor weighs on the rack through its gears, `J (ω / v)²`: a rotor of 4e-5 kg·m² behind a worm of 20 on a
    /// pinion of 50 mm a turn turns 2,500 rad for each metre of rack, and is as slow to move as 250 kg.
    pub geared: Kilograms,
}

impl Helper {
    /// What the rack has to move with it: a motor's rotor through its gears, or the oil in its lines, which goes as much
    /// faster than the piston as they are narrower, `ρ L s² / a`.
    #[must_use]
    pub fn moves(&self) -> Kilograms {
        match self {
            Self::None => Kilograms::new(0.0),
            Self::Electric(motor) => motor.geared,
            Self::Hydraulic(oil) => {
                let (long, narrow) = LINES;
                Kilograms::new(DENSITY * long * oil.piston.value() * oil.piston.value() / narrow)
            }
        }
    }
}

impl Electric {
    /// Its help for a bar's `torque` with a radian of twist worth `bar`, at `speed` on the road with its rack going at
    /// `rate`; none with no current.
    #[must_use]
    pub fn help(
        &self,
        (torque, bar): (NewtonMeters, NewtonMetersPerRadian),
        speed: MetersPerSecond,
        rate: MetersPerSecond,
        live: bool,
    ) -> Help {
        if !live {
            return Help::default();
        }
        let (t, from) = (torque.value().abs(), self.from.value());
        let most = self.most.value();
        let shares = 1.0 / (1.0 + speed.value().abs() / self.halves.value());
        // It rises as the square past its threshold, so that it comes in without a step.
        let over = (t - from).max(0.0) / (self.full.value() - from);
        let asked = most * shares * over * over;
        let along = rate.value() * torque.value().signum();
        let rises = 2.0 * most * shares * over / (self.full.value() - from) * bar.value();
        // Past its power it gives what that is worth at its speed, and less the faster it goes.
        let spent = along > 0.0 && asked.min(most) * along > self.power.value();
        let (asked, rises, damping) = if spent {
            let worth = self.power.value() / along;
            (worth, 0.0, worth / along)
        } else {
            (asked, rises, 0.0)
        };
        let force = asked.min(most);
        let burnt = force / most;
        let sign = torque.value();
        Help {
            force: force.copysign(sign),
            asked: asked.copysign(sign),
            most,
            rises,
            damping,
            power: (force * along).max(0.0) + self.windings.value() * burnt * burnt,
        }
    }
}

/// What helps a rack.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Helper {
    /// Nothing: the driver's own arms.
    #[default]
    None,
    /// A pump's oil.
    Hydraulic(Hydraulic),
    /// A motor.
    Electric(Electric),
}

#[cfg(test)]
mod tests;
