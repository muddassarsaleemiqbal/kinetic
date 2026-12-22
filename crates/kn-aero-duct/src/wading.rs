//! A radiator and its fan part under water, as when a car fords a river.
//!
//! The core's and the fan's sunk share pass water, the rest air, side by side, each by the path's own closed-form operating
//! point ([`Duct::operate`]): the fan's coefficients hold in any fluid (the affinity laws; White, *Fluid Mechanics*, 8th ed.,
//! 2016, §11.3), so at one speed the sunk share would take some 830 times the torque it took in air. But the fan
//! can draw the water behind the core down no further than its own depth: with the sunk part's middle `y` deep, no more comes
//! through the core than that head and the ram drive, `A √(2 (g y + Δp_ram / ρ) / K)`. A fan that asks for more draws air down and
//! churns the two, its pressure, torque and flow in the ratio of what comes to what it asks. What turns the fan decides what follows ([`Dip::spin`]): a viscous clutch or an electric motor lets it
//! slow to a crawl, while a belt or a shaft holds it to its speed.
//!
//! The pressure bends its blades forward, toward the core. [`Blades::bend`] takes each as a cantilever from the hub, `x` m from
//! its root and `L` long, its wet outer part loaded with `q = 2π (h + x) Δp / n` a metre, `h` the hub's radius (Gere & Goodno,
//! *Mechanics of Materials*, 9th ed., app. H, a point load's bend summed over the load):
//!
//! ```text
//! tip = ∫ q x² (3L − x) dx / (6 E I),       moment = ∫ q x dx,       stress = M (2f/3 + t/2) / I
//! I = c t³ / 12 + 4 c t f² / 45
//! ```
//!
//! `c`, `t` and `f` are its chord, thickness and camber: a thin parabolic arc, whose rise makes it several times as stiff as a flat
//! strip.
//!
//! The pull of the spin that straightens a blade is left out, which matters only at speeds a fan in water does not keep.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSecond, Meters, NewtonMeters, Pascals, RadiansPerSecond};

use crate::{Duct, Fan};

/// Gravity, m/s².
const GRAVITY: f64 = 9.806_65;

/// A cooling path part under water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dip {
    /// The fan's diameter, and how far under the surface its lowest point is (0 or less: dry). The core is as much under.
    pub disc: (Meters, Meters),
    /// The air's and the water's density.
    pub density: [KilogramsPerCubicMeter; 2],
    /// The air's and the water's velocity past the body, body axes, m/s.
    pub past: [DVec3; 2],
}

/// The path's working point with its two shares.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Waded {
    /// The mass flow of air, and of water, through the core (forward positive).
    pub flow: [KilogramsPerSecond; 2],
    /// The torque the fan's shaft must give.
    pub torque: NewtonMeters,
    /// The most pressure on the blades as they pass: the water's, or the air's with none under.
    pub pressure: Pascals,
}

impl Dip {
    /// The share of the disc under the surface, and how deep that part's middle is, m.
    #[must_use]
    pub fn sunk(&self) -> (f64, f64) {
        let (radius, depth) = (0.5 * self.disc.0.value().max(1e-9), self.disc.1.value());
        let x = det::clamp(1.0 - depth / radius, -1.0, 1.0);
        let half = det::sqrt(1.0 - x * x);
        let segment = det::acos(x) - x * half;
        if segment <= 1e-12 {
            return (0.0, 0.0);
        }
        // The segment's centroid under the disc's middle.
        let centroid = radius * 2.0 * half * half * half / (3.0 * segment);
        (segment / PI, depth - radius + centroid)
    }

    /// The path's working point with `fan`, if it has one, at `speed`.
    #[must_use]
    pub fn operate(&self, duct: &Duct, fan: Option<&Fan>, speed: RadiansPerSecond) -> Waded {
        let (sunk, deep) = self.sunk();
        let [density, heavy] = self.density;
        let air = duct.operate(density, self.past[0], fan, speed);
        if sunk <= 0.0 {
            let none = KilogramsPerSecond::new(0.0);
            return Waded { flow: [air.mass_flow, none], torque: air.torque, pressure: air.fan_pressure };
        }
        let water = duct.operate(heavy, self.past[1], fan, speed);
        let head = GRAVITY * deep.max(0.0) + duct.ram_pressure(heavy, self.past[1]).value() / heavy.value().max(1e-9);
        let comes = duct.area.value() * det::sqrt(2.0 * head / (duct.losses + duct.shutter_loss()).max(1e-9));
        let asked = water.flow.value().abs();
        let filled = if asked > comes { comes / asked } else { 1.0 };
        Waded {
            flow: [air.mass_flow * (1.0 - sunk), water.mass_flow * (sunk * filled)],
            torque: air.torque * (1.0 - sunk) + water.torque * (sunk * filled),
            pressure: water.fan_pressure * filled,
        }
    }

    /// The fan's speed after `dt` s from `speed`, its moment of inertia `inertia` kg·m² and `drive` the torque its shaft gives it at a
    /// speed (falling as it turns faster): implicit, as water stops a fan within a step, by halving the bracket of the
    /// one speed at which the drive less the fan's torque is what its inertia takes.
    #[must_use]
    pub fn spin(
        &self,
        (duct, fan): (&Duct, &Fan),
        speed: RadiansPerSecond,
        inertia: f64,
        drive: impl Fn(f64) -> f64,
        dt: f64,
    ) -> RadiansPerSecond {
        let from = speed.value().max(0.0);
        let over = |w: f64| {
            let taken = self.operate(duct, Some(fan), RadiansPerSecond::new(w)).torque.value();
            inertia * (w - from) - dt * (drive(w) - taken)
        };
        let (mut low, mut high) = (0.0, from.max(1.0));
        for _ in 0..40 {
            if over(high) >= 0.0 {
                break;
            }
            low = high;
            high *= 2.0;
        }
        for _ in 0..48 {
            let middle = 0.5 * (low + high);
            if over(middle) < 0.0 { low = middle } else { high = middle }
        }
        RadiansPerSecond::new(0.5 * (low + high))
    }
}

/// A fan's blades, all alike.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blades {
    /// How many there are.
    pub count: f64,
    /// The hub's radius, where they start.
    pub hub: Meters,
    /// A blade's chord, thickness and camber (how far its middle rises above its edges).
    pub section: [Meters; 3],
    /// Its material's Young's modulus and the bending stress it breaks at.
    pub material: (Pascals, Pascals),
}

/// How a blade bends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bent {
    /// How far forward its tip goes.
    pub tip: Meters,
    /// The bending stress at its root.
    pub stress: Pascals,
}

impl Blades {
    /// A moulded car fan's: seven of 80 × 4 mm, 8 mm cambered, from a 75 mm hub, nylon with 30 % glass that has taken up the air's damp
    /// (its makers' data: 6 GPa and 120 MPa).
    pub const NYLON: Self = Self {
        count: 7.0,
        hub: Meters::new(0.075),
        section: [Meters::new(0.080), Meters::new(0.004), Meters::new(0.008)],
        material: (Pascals::new(6e9), Pascals::new(120e6)),
    };

    /// How a blade of `fan` bends under `pressure` on its outer `wet` m.
    #[must_use]
    pub fn bend(&self, fan: &Fan, pressure: Pascals, wet: Meters) -> Bent {
        let hub = self.hub.value();
        let [c, t, f] = self.section.map(|s| s.value().max(1e-6));
        let second = c * t * (t * t / 12.0 + 4.0 * f * f / 45.0);
        let long = (0.5 * fan.diameter.value() - hub).max(0.0);
        let from = (long - wet.value().max(0.0)).max(0.0);
        let each = 2.0 * PI * pressure.value() / self.count.max(1.0);
        let stiff = self.material.0.value() * second;
        let bends = |x: f64| {
            let x3 = x * x * x;
            hub * (long * x3 - 0.25 * x3 * x) + 0.75 * long * x3 * x - 0.2 * x3 * x * x
        };
        let turns = |x: f64| x * x * (0.5 * hub + x / 3.0);
        let tip = each * (bends(long) - bends(from)) / (6.0 * stiff);
        let moment = each * (turns(long) - turns(from));
        Bent { tip: Meters::new(tip), stress: Pascals::new(moment * (2.0 * f / 3.0 + 0.5 * t) / second) }
    }
}

#[cfg(test)]
mod tests;
