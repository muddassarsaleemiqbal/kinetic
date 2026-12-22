//! The iron a clutch's facings rub on: a pressure plate or a flywheel's face as a slab of grey cast iron, heated on one
//! side by the slip and cooled on the other by the air in its housing.
//!
//! Fourier's law through the slab's depth in equal layers, stepped by backward Euler (one tridiagonal solve, so it is
//! stable at any step and its heat balances exactly). Layers matter: a launch's heat stays near the face, which runs
//! hundreds of kelvin over the iron behind it in a long slip, as `ΔT = 2 q √(t / (π k ρ c))` of a deep body says
//! (Incropera and DeWitt, *Fundamentals of Heat and Mass Transfer*, §5.7). The iron takes all of it: the facing's
//! effusivity is a sixteenth of the iron's, so its share is some 6 %.

use kn_math::det;
use kn_units::{Kelvin, Meters, SquareMeters};

/// The layers a slab is cut into.
const LAYERS: usize = 10;
/// A layer's share of the depth.
const SHARE: f64 = 0.1;
/// Grey cast iron's conductivity W/(m·K), density kg/m³ and heat J/(kg·K) (Incropera and DeWitt, table A.1).
const IRON: (f64, f64, f64) = (50.0, 7200.0, 500.0);

/// A slab of cast iron, its first layer at the rubbing face.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Iron {
    /// The face's area, m².
    area: f64,
    /// A layer's depth, m.
    layer: f64,
    /// Each layer's temperature, K.
    layers: [f64; LAYERS],
    /// The face's own temperature, K.
    face: f64,
}

impl Iron {
    /// A slab of this face and depth, all at `start`.
    pub(super) fn new(area: SquareMeters, depth: Meters, start: Kelvin) -> Self {
        let layer = depth.value().max(1e-4) * SHARE;
        let t = start.value();
        Self { area: area.value(), layer, layers: [t; LAYERS], face: t }
    }

    /// The rubbing face's temperature.
    pub(super) fn face(&self) -> Kelvin {
        Kelvin::new(self.face).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Its mean temperature, K.
    pub(super) fn mean(&self) -> f64 {
        self.layers.iter().sum::<f64>() * SHARE
    }

    /// Its heat over 0 K, J.
    pub(super) fn heat(&self) -> f64 {
        self.capacity() * self.layers.iter().sum::<f64>()
    }

    /// A layer's heat capacity, J/K.
    fn capacity(&self) -> f64 {
        IRON.1 * IRON.2 * self.area * self.layer
    }

    /// Steps `dt` with `heat` J put in at its face and its back in air at `air`, which takes `film` W/(m²·K). What it
    /// gave the air, J.
    pub(super) fn step(&mut self, heat: f64, air: Kelvin, film: f64, dt: f64) -> f64 {
        let through = IRON.0 * self.area / self.layer;
        let film = film.max(0.0) * self.area;
        let back = film / (1.0 + 0.5 * film / through);
        let kept = self.capacity() / dt.max(1e-9);
        // Thomas's elimination, each layer's `(slope, constant)` of its temperature on the next one's.
        let mut eliminated = [(0.0, 0.0); LAYERS];
        let (mut slope, mut constant) = (0.0, 0.0);
        for (k, (out, &t)) in eliminated.iter_mut().zip(&self.layers).enumerate() {
            let before = if k == 0 { 0.0 } else { through };
            let after = if k + 1 == LAYERS { 0.0 } else { through };
            let edge = if k + 1 == LAYERS { back } else { 0.0 };
            let source = if k == 0 { heat / dt.max(1e-9) } else { 0.0 };
            let diagonal = kept + before * (1.0 - slope) + after + edge;
            constant = (kept * t + source + edge * air.value() + before * constant) / diagonal;
            slope = after / diagonal;
            *out = (slope, constant);
        }
        let mut next = 0.0;
        for (t, &(slope, constant)) in self.layers.iter_mut().zip(&eliminated).rev() {
            next = slope * next + constant;
            *t = next;
        }
        let mut front = self.layers.iter().copied();
        let (first, second) = (front.next().unwrap_or(air.value()), front.next().unwrap_or(air.value()));
        let last = self.layers.last().copied().unwrap_or(air.value());
        // The face over its layer's mean, for the parabola through the flux in at the face and the flux on behind it.
        self.face = first + heat / (3.0 * dt.max(1e-9) * through) + (first - second) / 6.0;
        back * (last - air.value()) * dt
    }
}

/// The air film on a disc of radius `radius` turning at `rate` rad/s in open air, W/(m²·K): Cobb and Saunders' (*Proc. R.
/// Soc. A* 236, 1956) `Nu = 0.36 √Re`, and `Nu = 0.015 Re^0.8 − 100 (r_c / r)²` once its rim is past `Re = 2.4 × 10⁵`;
/// still air's 8 at the least (**estimate**).
pub(super) fn film(radius: f64, rate: f64) -> f64 {
    /// Air at some 350 K: its conductivity, W/(m·K), and its kinematic viscosity, m²/s.
    const AIR: (f64, f64) = (0.030, 2.1e-5);
    const TURNS: f64 = 2.4e5;
    let re = rate.abs() * radius * radius / AIR.1;
    let nu = if re < TURNS { 0.36 * re.sqrt() } else { 0.015 * det::pow(re, 0.8) - 100.0 * TURNS / re };
    (nu * AIR.0 / radius.max(1e-3)).max(8.0)
}

#[cfg(test)]
mod tests;
