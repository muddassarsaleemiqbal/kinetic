//! A crane's lifting magnet (`docs/catalogue/lifting.md`): a coil in a pot of steel, its middle a pole and its rim the other, whose flux goes out of the
//! one, through what hangs under it and back into the other.
//!
//! - **The flux** in each quarter of its face is its ampere-turns over the reluctance of the two gaps it crosses, `2 g / (μ₀ a)`, until the steel under it is full
//!   (1.9 T): Fröhlich's curve `Φ = F / (R + F / Φₛ)`. Its pull is Maxwell's, `Φ² / (μ₀ a)`, for the two poles together (Fitzgerald, Kingsley & Umans, *Electric Machinery*, 6th ed., §3.5).
//!   So a thin plate is held by the square of its thickness, and what it cannot carry goes on into the plate under it.
//! - **The current** has all that flux to build and to let go, `V = R i + N dΦ/dt`: a second or so. Switched off with a diode across it, it holds on for as long.
//! - **The coil** warms by its own loss, its aluminium takes half as much current again cold as hot, and a hot magnet pulls the less.
//!
//! The makers' own table for a 1.1 m scrap magnet (series MW5-110L/1) has 7.7 kW and 35 A cold at 220 V and 22.8 A hot at 60 % duty, 1,350 kg, which gives the coil here its
//! turns, resistance and cooling.

use core::f64::consts::PI;

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};
use kn_units::{Amps, JoulesPerKelvin, Kelvin, Meters, Newtons, Ohms, SquareMeters, WattsPerKelvin};

/// The magnetic constant, H/m, and where plain steel is full, T.
const MU_0: f64 = 4e-7 * PI;
const FULL: f64 = 1.9;
/// Aluminium's rise of resistance, 1/K at 20 °C, and that temperature.
const RISES: f64 = 0.004_03;
const AT: f64 = 293.15;

/// What a magnet is built of.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LiftingMagnetSpec {
    /// Its coil's turns.
    pub turns: f64,
    /// Its coil's resistance at 20 °C.
    pub cold: Ohms,
    /// Each of its two poles' faces.
    pub pole: SquareMeters,
    /// The gap that is always there: the plate that keeps its coil in, rust and scale.
    pub least: Meters,
    /// The share of its flux that goes from pole to pole without going through any load, of what it drives into a full one.
    pub leaks: f64,
    /// What its coil and pot take a kelvin, and what they give the air.
    pub heat: JoulesPerKelvin,
    /// See `heat`.
    pub cools: WattsPerKelvin,
}

impl LiftingMagnetSpec {
    /// A 1.1 m scrap magnet for 220 V. Its turns, faces and heat are estimates of the class; its currents and its cooling are the table's.
    #[must_use]
    pub const fn scrap() -> Self {
        Self {
            turns: 1_400.0,
            cold: Ohms::new(220.0 / 35.0),
            pole: SquareMeters::new(0.13),
            least: Meters::new(0.004),
            leaks: 0.15,
            heat: JoulesPerKelvin::new(3.0e5),
            cools: WattsPerKelvin::new(22.6),
        }
    }

    /// The pull of `flux`, Wb, through a quarter of its two poles.
    #[must_use]
    pub fn pull(&self, flux: f64) -> Newtons {
        Newtons::new(flux * flux / (MU_0 * 0.25 * self.pole.value()))
    }

    /// The flux that `drive` ampere-turns put through a quarter of its poles over `gap`, steel of any thickness beyond it, Wb.
    #[must_use]
    pub fn across(&self, drive: f64, gap: Meters) -> f64 {
        drive.abs() * MU_0 * 0.25 * self.pole.value() / (2.0 * (self.least.value() + gap.value().max(0.0)))
    }

    /// The most flux that steel of this section carries, Wb.
    #[must_use]
    pub fn full(section: SquareMeters) -> f64 {
        FULL * section.value()
    }
}

/// What lies under a quarter of its face: how far under it, and the section of steel the flux has to go through.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Under {
    gap: f64,
    section: f64,
}

/// A lifting magnet's coil. Terminals: plus, minus.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LiftingMagnet {
    terminals: [Node; 2],
    spec: LiftingMagnetSpec,
    under: [Under; 4],
    current: f64,
    /// The flux its coil links with what lay under it at the last commit, all quarters and the leak, Wb.
    linked: f64,
    kelvin: f64,
}

impl LiftingMagnet {
    /// A magnet as warm as `air`, nothing under it.
    #[must_use]
    pub fn new([plus, minus]: [Node; 2], spec: LiftingMagnetSpec, air: Kelvin) -> Self {
        let under = [Under::default(); 4];
        Self { terminals: [plus, minus], spec, under, current: 0.0, linked: 0.0, kelvin: air.value() }
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &LiftingMagnetSpec {
        &self.spec
    }

    /// Says what lies under `quarter` of its face: steel `gap` away, with this section across the way of the flux.
    pub fn lay(&mut self, quarter: usize, gap: Meters, section: SquareMeters) {
        if let Some(u) = self.under.get_mut(quarter) {
            *u = Under { gap: gap.value().max(0.0), section: section.value().max(0.0) };
        }
    }

    /// The flux through `under` at `drive` ampere-turns, Wb, and its slope.
    fn flux_at(&self, under: &Under, drive: f64) -> (f64, f64) {
        let pole = 0.25 * self.spec.pole.value();
        let full = FULL * under.section.min(pole);
        if full <= 0.0 {
            return (0.0, 0.0);
        }
        let r = 2.0 * (self.spec.least.value() + under.gap) / (MU_0 * pole);
        let whole = r + drive.abs() / full;
        (drive / whole, r / (whole * whole))
    }

    /// The flux through `quarter` of its face and what lies there, Wb, at the last commit.
    #[must_use]
    pub fn flux(&self, quarter: usize) -> f64 {
        self.under.get(quarter).map_or(0.0, |u| self.flux_at(u, self.spec.turns * self.current).0)
    }

    /// All it links at `current`, Wb, and its slope, Wb/A.
    fn links(&self, current: f64) -> (f64, f64) {
        let n = self.spec.turns;
        let drive = n * current;
        let leak = self.spec.leaks * FULL * self.spec.pole.value() / (n * 220.0 / self.spec.cold.value());
        let sum = self
            .under
            .iter()
            .map(|u| self.flux_at(u, drive))
            .fold((leak * drive, leak), |(a, b), (c, d)| (a + c, b + d));
        (sum.0, sum.1 * n)
    }

    /// Its coil's resistance as warm as it is, Ω.
    fn resistance(&self) -> f64 {
        self.spec.cold.value() * (1.0 + RISES * (self.kelvin - AT))
    }

    /// Its current at `volts` after `dt`, and its conductance: `V = R i + N (Φ(i) − Φ₀) / dt`, by Newton's method; `Φ` rises with `i`, so there is one.
    fn takes(&self, volts: f64, dt: f64) -> (f64, f64) {
        let (r, n) = (self.resistance(), self.spec.turns);
        let mut i = self.current;
        let mut slope = r;
        for _ in 0..30 {
            let (linked, by) = self.links(i);
            slope = r + n * by / dt;
            let step = (r * i + n * (linked - self.linked) / dt - volts) / slope;
            i -= step;
            if step.abs() < 1e-12 * (1.0 + i.abs()) {
                break;
            }
        }
        (i, 1.0 / slope)
    }

    /// Its current.
    #[must_use]
    pub const fn current(&self) -> Amps {
        Amps::new(self.current)
    }

    /// How warm its coil is.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::new(self.kelvin).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Warms its coil by `dt` seconds of its present loss in air at `air`: a network that steps faster than a coil warms calls it now and then.
    pub fn warm(&mut self, dt: f64, air: Kelvin) {
        let (g, c) = (self.spec.cools.value(), self.spec.heat.value());
        // Its loss grows with its warmth, taken as it is now.
        let settles = air.value() + self.resistance() * self.current * self.current / g;
        self.kelvin = settles + (self.kelvin - settles) * libm::exp(-dt * g / c);
    }
}

impl Element<f64> for LiftingMagnet {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (i, g) = self.takes(at(v, 0) - at(v, 1), ctx.dt.value());
        between(flows, jac, 2, (0, 1), i, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.current = self.takes(at(v, 0) - at(v, 1), ctx.dt.value()).0;
        self.linked = self.links(self.current).0;
    }
}

#[cfg(test)]
mod tests {
    use kn_net_core::{Domain, Handle, Network, Settings};
    use kn_units::{Coulombs, Seconds};

    use crate::{Battery, Diode, Switch};

    use super::*;

    const DT: f64 = 1.0 / 240.0;

    /// A 220 V supply behind a switch, the magnet with a diode across it.
    fn rig() -> (Network<f64>, Handle<Switch>, Handle<LiftingMagnet>) {
        let mut net = Network::<f64>::new(Settings::default());
        let [supply, coil] = [(); 2].map(|()| net.node(Domain::Electric));
        let earth = Node::REFERENCE;
        net.add(Battery::lead_acid(supply, earth, 104, Ohms::new(0.02), Coulombs::new(1e12)));
        let switch = net.add(Switch::new(supply, coil));
        net.get_mut(switch).unwrap().closed = true;
        net.add(Diode::rectifier(earth, coil));
        let air = Kelvin::from_celsius(20.0).unwrap();
        let magnet = net.add(LiftingMagnet::new([coil, earth], LiftingMagnetSpec::scrap(), air));
        (net, switch, magnet)
    }

    fn lay(net: &mut Network<f64>, magnet: Handle<LiftingMagnet>, thick: f64) {
        // Round the edge of its middle pole, 0.2 m in radius, a quarter at a time.
        let section = SquareMeters::new(0.25 * 2.0 * PI * 0.2 * thick);
        (0..4).for_each(|k| net.get_mut(magnet).unwrap().lay(k, Meters::ZERO, section));
    }

    fn holds(net: &Network<f64>, magnet: Handle<LiftingMagnet>) -> f64 {
        let m = net.get(magnet).unwrap();
        (0..4).map(|k| m.spec().pull(m.flux(k)).value()).sum()
    }

    /// The table's currents: 35 A cold, and after hours at 60 % duty 22.8 A hot (to 5 %), the coil at some 150 °C.
    #[test]
    fn its_current_falls_as_its_coil_warms() {
        let (mut net, _, magnet) = rig();
        let air = Kelvin::from_celsius(20.0).unwrap();
        (0..2_400).for_each(|_| {
            net.step(Seconds::new(DT)).unwrap();
        });
        let cold = net.get(magnet).unwrap().current().value();
        for _ in 0..1_440 {
            net.step(Seconds::new(1.0)).unwrap();
            let m = net.get_mut(magnet).unwrap();
            m.warm(36.0, air);
            let (on, spent) = (m.current, 24.0);
            m.current = 0.0;
            m.warm(spent, air);
            m.current = on;
        }
        let m = net.get(magnet).unwrap();
        println!("{cold:.1} A cold, {:.1} A at {:.0} °C", m.current().value(), m.temperature().to_celsius());
        assert!((cold - 35.0).abs() < 0.5 && (m.current().value() - 22.8).abs() < 0.05 * 22.8);
    }

    /// A thin plate is full long before the magnet is: its hold goes as the square of its thickness, `(1.9 T × 2π r t)² / (μ₀ a)`, 8.7 kN at 15 mm and four times that at 30, to a
    /// fifth less, as Fröhlich's curve comes up to it. A thick slab has some 200 kN.
    #[test]
    fn a_thin_plate_is_held_by_the_square_of_its_thickness() {
        let hold = |thick: f64| {
            let (mut net, _, magnet) = rig();
            lay(&mut net, magnet, thick);
            (0..2_400).for_each(|_| {
                net.step(Seconds::new(DT)).unwrap();
            });
            holds(&net, magnet)
        };
        let [thin, twice, slab] = [0.015, 0.030, 0.3].map(hold);
        let hand = (1.9 * 2.0 * PI * 0.2 * 0.015_f64).powi(2) / (MU_0 * 0.13);
        println!("{thin:.0} N by {hand:.0}, {twice:.0} N, {slab:.0} N");
        assert!((0.8..1.0).contains(&(thin / hand)) && (3.2..4.0).contains(&(twice / thin)));
        assert!((1.2e5..3.0e5).contains(&slab));
    }

    /// Switched off, the diode carries its current round and a 1.8 t slab under it hangs on for a second or more before it drops.
    #[test]
    fn it_lets_go_slowly() {
        let (mut net, switch, magnet) = rig();
        lay(&mut net, magnet, 0.05);
        (0..2_400).for_each(|_| {
            net.step(Seconds::new(DT)).unwrap();
        });
        let held = holds(&net, magnet);
        net.get_mut(switch).unwrap().closed = false;
        let mut steps = 0_u32;
        while holds(&net, magnet) > 1_800.0 * 9.81 && steps < 4_800 {
            net.step(Seconds::new(DT)).unwrap();
            steps += 1;
        }
        println!("{held:.0} N, and {:.2} s to 17.7 kN", f64::from(steps) * DT);
        assert!((0.3..5.0).contains(&(f64::from(steps) * DT)) && held > 5e4);
    }
}
