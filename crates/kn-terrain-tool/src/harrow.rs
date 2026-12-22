//! A power harrow's rotors: rows of vertical tines on wheels that turn as they go forward, each cutting a thin slice of standing soil on its way across the front and
//! stirring what is broken the rest of the way round.
//!
//! A tine at angle `θ` from the way forward moves at its rim speed `ω r` and the machine's own `v`: a prolate trochoid. What it finds there that no tine has broken is `v 2π / (z ω) · cos θ` thick
//! on the front half of its circle, with `z` tines on a rotor, and nothing on the back. A tine alone breaks a strip as wide as itself and its crescents, half its depth to either side
//! ([`crate::rip`], Godwin and Spoor); the slice's share of that strip is how much of its force is the standing soil's, and the rest is loose soil's. Both grow with
//! the square of its speed by Swick and Perumpral's term.
//!
//! The torque on its shaft is the forces' along the rims; what they leave along the way forward is its draft.

use core::f64::consts::TAU;

use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, RadiansPerSecond, Watts};

use crate::cutting::Tool;
use crate::ripper::rip;

/// The points round its circle a tine's force is read at.
const POINTS: u32 = 32;

/// A power harrow's rotors.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rotors {
    /// How many, side by side, and how many tines on each.
    pub count: u32,
    /// Tines on each.
    pub tines: u32,
    /// How far from its rotor's middle a tine goes round.
    pub radius: Meters,
    /// A tine's thickness across its way.
    pub thick: Meters,
}

/// What the soil takes from them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stirred {
    /// The torque on all the rotors' shafts together, and its power.
    pub torque: NewtonMeters,
    /// That torque's power.
    pub power: Watts,
    /// The draft, against the way forward.
    pub draft: Newtons,
    /// How thick a slice of standing soil a tine takes straight ahead.
    pub bite: Meters,
}

impl Rotors {
    /// A 3 m harrow's: 12 rotors 250 mm apart, two knives 16 mm thick on each, 120 mm out (Raparelli and others, *J. Agric. Eng.* 50, 2019, for the radius; the
    /// knife's thickness is an estimate from makers' 15 to 18 mm).
    pub const THREE_METRES: Self = Self { count: 12, tines: 2, radius: Meters::new(0.12), thick: Meters::new(0.016) };

    /// What `standing` soil and the `loose` soil it becomes take from the rotors turning at `omega` and going forward at `ahead`: each a tine's cut, its depth, its
    /// soil and its face; their width and speed are the tine's own.
    #[must_use]
    pub fn stir(&self, standing: &Tool, loose: &Tool, omega: RadiansPerSecond, ahead: MetersPerSecond) -> Stirred {
        let (r, w, v) = (self.radius.value(), omega.value().abs(), ahead.value().max(0.0));
        let rim = w * r;
        if self.tines == 0 || !(rim.is_finite() && rim > 1e-6) {
            return Stirred::default();
        }
        // Each soil's force on one tine, still and at the rim's speed: `a + b u²` between them.
        let law = |soil: &Tool| {
            let at = |speed: f64| {
                let tine = Tool { width: self.thick, speed: MetersPerSecond::new(speed), crescents: true, ..*soil };
                rip(&tine).map_or(0.0, |f| f.draft.value())
            };
            let still = at(0.0);
            (still, (at(rim) - still) / (rim * rim))
        };
        let (whole, broken) = (law(standing), law(loose));
        let strip = self.thick.value() + standing.depth.value();
        let bite = v * TAU / (f64::from(self.tines) * w);
        let (mut turns, mut drags) = (0.0, 0.0);
        for k in 0..POINTS {
            let (sin, cos) = libm::sincos(TAU * (f64::from(k) + 0.5) / f64::from(POINTS));
            // Along the way forward and across it.
            let (along, across) = (v - rim * sin, rim * cos);
            let square = along * along + across * across;
            let share = (bite * cos.max(0.0) / strip).min(1.0);
            let force = |(a, b): (f64, f64)| a + b * square;
            let pull = (force(broken) + share * (force(whole) - force(broken))) / libm::sqrt(square).max(1e-9);
            turns += pull * (across * cos - along * sin) * r;
            drags += pull * along;
        }
        let all = f64::from(self.count) * f64::from(self.tines) / f64::from(POINTS);
        Stirred {
            torque: NewtonMeters::new(all * turns),
            power: Watts::new(all * turns * w),
            draft: Newtons::new(all * drags),
            bite: Meters::new(bite),
        }
    }
}

#[cfg(test)]
mod tests;
