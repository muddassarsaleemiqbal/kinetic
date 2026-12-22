//! Scene J: a town on one AC system, 8,338 cables at scale 1: 100 times the first game's biggest (plan, section 17.1a).
//!
//! Scene D's grid is four islands, each its generator's. This is one circuit, as a town is: a utility's 10 kV bus
//! (250 MVA of short-circuit power, `X/R` 10), two rings of 240 mm² aluminium cable (0.125 + j0.105 Ω/km, half a
//! kilometre between substations) each through eight substations, and at each a 630 kVA Dyn11 10 kV/400 V transformer (4 %,
//! 1.1 % of it resistive), its star point earthed, feeding thirteen of D's streets of forty buses. A bus takes 0.1 to
//! 0.6 kW a phase: about 550 kW a substation. A fault anywhere is felt everywhere, so every one refactors and solves the
//! whole of it; D's controls put one on every half second and close the breakers it trips.
//!
//! The scale is the number of rings over two, so ×2 is one system of 16,676 cables.

use kn_math::Complex;
use kn_net::ac::{Line, Source, Transformer};
use kn_net::{Network, Node};
use kn_units::{Henries, Ohms, RadiansPerSecond, VoltAmperes, Volts};

use crate::composite::Composite;
use crate::rng::Rng;
use crate::scenes::grid::{Grid, OMEGA, Street, feeder, nodes};
use crate::scenes::machine::coupled_world;
use crate::{Coupled, Stage};

/// Rings at scale 1, substations on each, feeders at each.
const RINGS: usize = 2;
const SUBSTATIONS: usize = 8;
const FEEDERS: usize = 13;
const STREET: Street = Street { buses: 40, load: (100.0, 600.0) };
/// The high side's line voltage, V.
const HIGH: f64 = 10e3;

/// A length of ring main from `from` to `to`.
fn main_cable(net: &mut Network<Complex>, from: [Node; 3], to: [Node; 3]) {
    let km = 0.5;
    net.add(Line::new(&from, &to, Ohms::new(0.125 * km), Henries::new(0.105 * km / OMEGA)));
}

/// The town as a part on `stage`.
pub(crate) fn add(stage: &mut Stage, k: u32, seed: u64) -> Grid {
    let mut rng = Rng::new(seed ^ 0x1A1A);
    let mut c = Coupled::new(Network::<Complex>::new(kn_net::Settings::default()));
    c.net.set_frequency(RadiansPerSecond::new(OMEGA));
    let net = &mut c.net;
    let (mut breakers, mut feeders) = (Vec::new(), Vec::new());
    let bus: [Node; 3] = nodes(net);
    // `Z = U² / S`, its angle's tangent 10.
    let z = HIGH * HIGH / 250e6;
    let r = z / libm::sqrt(101.0);
    let [a, b, d] = bus;
    let emf = Volts::new(HIGH / libm::sqrt(3.0));
    let star = [a, b, d, Node::REFERENCE];
    net.add(Source::balanced(star, emf, 0.0, Ohms::new(r), Henries::new(10.0 * r / OMEGA)));
    for _ in 0..RINGS * usize::try_from(k.max(1)).unwrap_or(1) {
        let mut at = bus;
        for _ in 0..SUBSTATIONS {
            let hv: [Node; 3] = nodes(net);
            main_cable(net, at, hv);
            at = hv;
            let lv: [Node; 3] = nodes(net);
            let ([ha, hb, hc], [la, lb, lc]) = (hv, lv);
            let terminals = [ha, hb, hc, la, lb, lc, Node::REFERENCE];
            let rating = VoltAmperes::new(630e3);
            net.add(Transformer::dyn11(terminals, rating, Volts::new(HIGH), Volts::new(400.0), 0.04, 0.011, OMEGA));
            for _ in 0..FEEDERS {
                feeders.push(feeder(net, &mut rng, lv, STREET, &mut breakers));
            }
        }
        main_cable(net, at, bus);
    }
    stage.ac.push(c);
    Grid::of(stage.ac.len() - 1, Vec::new(), breakers, feeders, rng)
}

/// Scene J at scale `k`.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let town = add(&mut stage, k, seed);
    Composite::new(stage, vec![Box::new(town)], 4)
}

#[cfg(test)]
mod tests;
