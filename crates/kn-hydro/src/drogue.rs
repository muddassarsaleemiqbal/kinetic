//! What a boat streams to stay head to sea or to be held back (`docs/catalogue/marine.md`, `anchor`: drogues and sea anchors): a canopy or a cone in the water at the end of a nylon
//! rode, with nothing to dig into but the water it holds.
//!
//! - **Its drag** is `½ ρ C_D A v²`. A flat round canopy has `C_D` = 0.75 on all its cloth, `π D²/4` (T. W. Knacke, *Parachute Recovery Systems Design Manual*, 1992, table 5-1: 0.75 to 0.80); a
//!   cone open to the stream 1.4 on its mouth, as a cup has (Hoerner, *Fluid-Dynamic Drag*, 1965, chapter 3); and a string of small cones the sum of theirs.
//! - **Its water.** An open canopy goes nowhere without the water in it: `0.203 ρ D³`, as a maker gives for his (Para-Tech: 22,400 lb for one of 12 ft, 43,800 for 15 and 75,700 for 18). So a sea that throws
//!   the boat back finds tonnes at the end of the rode, and the rode has to stretch.
//! - **The rode** is nylon by the same parabola as a mooring line's ([`crate::Snubber`]), and slack it pulls nothing: then the boat falls off.

use kn_math::{DVec3, det};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, Newtons, Seconds, SquareMeters};

use crate::mooring::REACH;

/// A flat canopy's drag on its cloth, a cone's on its mouth, and the water an open canopy holds over `ρ D³`.
const CANOPY: f64 = 0.75;
const CUP: f64 = 1.4;
const FILLS: f64 = 0.203;

/// What is streamed.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Drogue {
    /// Its drag's area, `C_D A`.
    pub drags: SquareMeters,
    /// The water that goes with it.
    pub holds: Kilograms,
    /// Its rode's length unstretched, and what that parts at.
    pub rode: (Meters, Newtons),
}

impl Drogue {
    /// A sea anchor: a round canopy `across` m of cloth from hem to hem, on `rode`, in water of `density`.
    #[must_use]
    pub fn canopy(across: Meters, rode: (Meters, Newtons), density: KilogramsPerCubicMeter) -> Self {
        let d = across.value();
        Self {
            drags: SquareMeters::new(CANOPY * core::f64::consts::FRAC_PI_4 * d * d),
            holds: Kilograms::new(FILLS * density.value() * d * d * d),
            rode,
        }
    }

    /// A drogue: `count` cones in a string, their mouths `mouth` across, on `rode`, in water of `density`. Each holds the water of a cone as long as its mouth is wide, and as much goes round it.
    #[must_use]
    pub fn cones(count: u32, mouth: Meters, rode: (Meters, Newtons), density: KilogramsPerCubicMeter) -> Self {
        let (n, d) = (f64::from(count), mouth.value());
        let area = core::f64::consts::FRAC_PI_4 * d * d;
        Self {
            drags: SquareMeters::new(n * CUP * area),
            holds: Kilograms::new(n * density.value() * area * d * (2.0 / 3.0)),
            rode,
        }
    }

    /// The pull it takes to draw it through water of `density` at `speed` m/s.
    #[must_use]
    pub fn pulls(&self, speed: f64, density: KilogramsPerCubicMeter) -> Newtons {
        Newtons::new(0.5 * density.value() * self.drags.value() * speed * speed)
    }

    /// Its rode's pull drawn out to `long` between its ends.
    fn draws(&self, long: f64) -> f64 {
        let (length, parts) = (self.rode.0.value(), self.rode.1.value());
        let strain = (long / length - 1.0).max(0.0) / REACH;
        parts * strain * strain
    }
}

/// One in the water.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Streamed {
    /// What it is.
    pub drogue: Drogue,
    /// Where it is, m, and how it moves, m/s.
    pub at: DVec3,
    /// See `at`.
    pub velocity: DVec3,
    /// Whether its rode has parted.
    pub parted: bool,
}

impl Streamed {
    /// `drogue` open in the water at `at`.
    #[must_use]
    pub const fn new(drogue: Drogue, at: DVec3) -> Self {
        Self { drogue, at, velocity: DVec3::ZERO, parted: false }
    }

    /// `dt` with the rode's other end at `end`, in water of `density` that moves at `flow` where it is: its pull on that end, N.
    pub fn step(&mut self, end: DVec3, flow: DVec3, density: KilogramsPerCubicMeter, dt: Seconds) -> DVec3 {
        let to = end - self.at;
        let pull = if self.parted { 0.0 } else { self.drogue.draws(to.length()) };
        self.parted |= pull > self.drogue.rode.1.value();
        let way = to.normalize_or_zero();
        let (mass, dt) = (self.drogue.holds.value().max(1e-3), dt.value());
        // The water it holds goes with the water round it, and what it is drawn through that slows it, taken at the step's end.
        let past = self.velocity - flow + way * (pull / mass * dt);
        let slows = 0.5 * density.value() * self.drogue.drags.value() * dt / mass;
        let speed = past.length();
        // `v' (1 + c v') = v`.
        let left = if speed > 0.0 { 2.0 / (1.0 + det::sqrt(1.0 + 4.0 * slows * speed)) } else { 1.0 };
        self.velocity = flow + past * left;
        self.at += self.velocity * dt;
        -way * pull
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SEA: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1025.0);
    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// A canopy of 12 ft on 60 m of 14 mm nylon holds the 10.2 t of water its maker says. A steady 2 kN draws it at `√(2 F / ρ C_D A)` = 0.70 m/s.
    #[test]
    fn a_sea_anchor_gives_way_as_its_drag_says() {
        let rode = (Meters::new(60.0), Newtons::new(40e3));
        let drogue = Drogue::canopy(Meters::new(12.0 * 0.3048), rode, SEA);
        assert!((drogue.holds.value() / (22_400.0 * 0.453_592) - 1.0).abs() < 0.01, "{drogue:?}");
        let by_hand = (2.0 * 2_000.0 / (1025.0 * 0.75 * core::f64::consts::FRAC_PI_4 * 3.6576 * 3.6576)).sqrt();
        let mut streamed = Streamed::new(drogue, DVec3::ZERO);
        // A float of a tonne drawn by the wind.
        let (mut x, mut v) = (61.0, 0.0);
        for _ in 0..240 * 120 {
            let pulls = streamed.step(DVec3::X * x, DVec3::ZERO, SEA, DT);
            // What it swings by on its rode dies away; it is none at the speed asked for.
            v += (2_000.0 + pulls.x - 500.0 * (v - by_hand)) / 1_000.0 * DT.value();
            x += v * DT.value();
        }
        println!("{:.3} m/s, the float {v:.3}, against {by_hand:.3}", streamed.velocity.x);
        assert!((streamed.velocity.x / by_hand - 1.0).abs() < 0.01 && (v / by_hand - 1.0).abs() < 0.01);
        assert!((drogue.pulls(by_hand, SEA).value() / 2_000.0 - 1.0).abs() < 1e-9);
    }

    /// The water it holds: 8 t of boat thrown back at 3 m/s on a slack rode bring up on it. At the hardest pull both go at one speed, `8 · 3 / (8 + 10.2)` = 1.32 m/s were nothing dragged, and the rode takes
    /// `½ M m/(M + m) v²` = 20 kJ: `P (3 E / P L ε)^⅔` = 8.0 kN by hand. Drag leaves a little less for it. A cone of 0.9 m holds a quarter of a tonne and gives way.
    #[test]
    fn a_boat_thrown_back_brings_up_on_the_water_it_holds() {
        let rode = (Meters::new(60.0), Newtons::new(40e3));
        let snatch = |drogue: Drogue| {
            let mut streamed = Streamed::new(drogue, DVec3::ZERO);
            let (mut x, mut v, mut most) = (60.0, 3.0, 0.0_f64);
            for _ in 0..240 * 20 {
                let pulls = streamed.step(DVec3::X * x, DVec3::ZERO, SEA, DT);
                v += pulls.x / 8_000.0 * DT.value();
                x += v * DT.value();
                most = most.max(-pulls.x);
            }
            most
        };
        let canopy = Drogue::canopy(Meters::new(12.0 * 0.3048), rode, SEA);
        let m = canopy.holds.value();
        let energy = 0.5 * 8_000.0 * m / (8_000.0 + m) * 9.0;
        let by_hand = 40e3 * (3.0 * energy / (40e3 * 60.0 * REACH)).powf(2.0 / 3.0);
        let (sea_anchor, cone) = (snatch(canopy), snatch(Drogue::cones(1, Meters::new(0.9), rode, SEA)));
        println!("{sea_anchor:.0} N against {by_hand:.0}, the cone {cone:.0}");
        assert!(sea_anchor < 1.1 * by_hand && sea_anchor > 0.85 * by_hand && cone < 0.6 * sea_anchor);
    }
}
