//! An arc between three phases in air: a spanner left on the busbars, and what it does to whoever stands at the door (`docs/catalogue/
//! ac-power.md`, `switchboard`: "arc flash from bolted faults").
//!
//! **Its voltage** hardly depends on its current: `V = (20 + 0.534 z) I^0.12` for a gap of `z` mm (Stokes & Oppenlander, "Electric arcs in open
//! air", *J. Phys. D* 24, 1991, eq. 14), so at 400 V it takes most of what there is and the current is half a bolted fault's or less: a
//! breaker set by the bolted fault may not see it. In a cabinet the arc is blown off its bars and is longer than its gap: by [`BLOWN`], which
//! makes its current what IEEE Std 1584-2002 (eq. 1) measured in boxes. Under `10 + 0.2 z` amps it goes out.
//!
//! **What it gives off** falls on a surface `d` in front of a cabinet as a share of `k E/(a² + d²)`, the cabinet's back and walls sending it out at the
//! door (Wilkins, Allison & Lang, "Effect of electrode orientation in arc flash testing", IEEE IAS 2005; IEEE Std 1584-2018, annex, box
//! sizes). 5 J/cm² (1.2 cal/cm²) is the onset of a second-degree burn (Stoll & Chianta, 1969; NFPA 70E).

use kn_math::Complex;
use kn_units::{Amps, Joules, JoulesPerSquareMeter, Meters, Ohms, Volts, Watts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// How much longer than its gap an arc in a cabinet is, blown off its bars, mm: fitted to IEEE 1584-2002's 9.6 kA out of 20 kA bolted at 400 V
/// over 32 mm.
const BLOWN: f64 = 48.0;
/// The share of its energy that leaves the cabinet as heat on what stands before it; the rest goes into its bars, its walls and the gas that
/// blows by. Fitted to that standard's incident energy at one point (its equations 4 to 6), the same to a tenth from 10 to 35 kA.
const LEAVES: f64 = 0.33;
/// The heat on skin at which a second-degree burn begins.
pub const BURNS: JoulesPerSquareMeter = JoulesPerSquareMeter::new(5e4);

/// The cabinet it burns in: how deep its reflection stands, m, and its share (Wilkins et al., table 3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Cabinet {
    /// A distribution board of some 300 by 350 by 200 mm.
    Board,
    /// A low-voltage switchboard's compartment, 510 mm a side.
    Switchboard,
}

impl Cabinet {
    const fn reflects(self) -> (f64, f64) {
        match self {
            Self::Board => (0.100, 0.127),
            Self::Switchboard => (0.400, 0.312),
        }
    }

    /// What `energy` out of an arc in it leaves on a surface `away` from it.
    #[must_use]
    pub fn on(self, energy: Joules, away: Meters) -> JoulesPerSquareMeter {
        let ((a, k), d) = (self.reflects(), away.value());
        JoulesPerSquareMeter::new(LEAVES * k * energy.value() / (a * a + d * d))
    }

    /// How far away `energy` still burns skin.
    #[must_use]
    pub fn reach(self, energy: Joules) -> Meters {
        let (a, k) = self.reflects();
        Meters::new(libm::sqrt(kn_math::det::max(LEAVES * k * energy.value() / BURNS.value() - a * a, 0.0)))
    }
}

/// Three arcs in star between a, b and c. Terminals: a, b, c and the point they meet at, free or on the cabinet.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Arc {
    terminals: [Node; 4],
    /// Its length, mm.
    length: f64,
    burning: bool,
    resistances: [f64; 3],
    currents: [Complex; 3],
    power: f64,
    energy: f64,
}

impl Arc {
    /// One over bars `gap` apart in a cabinet, not burning.
    #[must_use]
    pub fn new(terminals: [Node; 4], gap: Meters) -> Self {
        Self {
            terminals,
            length: BLOWN + 1e3 * gap.value(),
            burning: false,
            resistances: [f64::INFINITY; 3],
            currents: [Complex::ZERO; 3],
            power: 0.0,
            energy: 0.0,
        }
    }

    /// Strikes it, as a tool that falls across the bars and is gone in a flash does.
    pub fn strike(&mut self) {
        self.burning = true;
        // The tool is gone within the step: it begins as an arc of 10 kA.
        self.resistances = [self.voltage(Amps::new(1e4)).value() / 1e4; 3];
        self.energy = 0.0;
    }

    /// Whether it burns.
    #[must_use]
    pub const fn burning(&self) -> bool {
        self.burning
    }

    /// The voltage along it at `current`.
    #[must_use]
    pub fn voltage(&self, current: Amps) -> Volts {
        Volts::new((20.0 + 0.534 * self.length) * kn_math::det::pow(current.value().abs(), 0.12))
    }

    /// The current in each phase (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// What it gives off, and has since it was struck.
    #[must_use]
    pub const fn gives(&self) -> (Watts, Joules) {
        (Watts::new(self.power), Joules::new(self.energy))
    }

    /// The resistance of its first phase's arc.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(self.resistances[0])
    }

    fn admittance(&self, k: usize) -> Complex {
        let r = self.resistances.get(k).copied().unwrap_or(f64::INFINITY);
        if self.burning { Complex::real(1.0 / r) } else { Complex::ZERO }
    }
}

impl Element<Complex> for Arc {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        for k in 0..3 {
            let y = self.admittance(k);
            between(flows, jac, 4, (k, 3), (at(v, k) - at(v, 3)) * y, y);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        self.currents = core::array::from_fn(|k| (at(v, k) - at(v, 3)) * self.admittance(k));
        self.power = 0.0;
        if !self.burning {
            return;
        }
        let sizes = self.currents.map(|i| i.abs());
        self.power = sizes.iter().zip(self.resistances).map(|(i, r)| i * i * r).sum();
        self.energy += self.power * ctx.dt.value();
        self.resistances = sizes.map(|i| self.voltage(Amps::new(i)).value() / kn_math::det::max(i, 1e-3));
        // Two phases keep it going, and one alone cannot.
        self.burning = sizes.iter().filter(|i| **i > 10.0 + 0.2 * self.length).count() > 1;
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Amps, Henries, Joules, Meters, Ohms, Volts};

    use super::{Arc, BURNS, Cabinet};
    use crate::Source;
    use crate::motor_tests::{DT, OMEGA, PHASE};
    use kn_math::Complex;
    use kn_net_core::{Domain, Network, Node};
    use kn_units::RadiansPerSecond;

    /// IEEE 1584-2002, eq. 1, for a box under 1 kV: the arc's current, kA, for `bolted` kA over `gap` mm at `kv`.
    fn standard(bolted: f64, gap: f64, kv: f64) -> f64 {
        let l = bolted.log10();
        10.0_f64.powf(-0.097 + 0.662 * l + 0.0966 * kv + 0.000_526 * gap + 0.558_8 * kv * l - 0.003_04 * gap * l)
    }

    /// IEEE 1584-2002, eqs. 4 to 6, for a box on an unearthed system: J/cm² at `away` mm after `t` seconds of `arc` kA.
    fn incident(arc: f64, gap: f64, t: f64, away: f64) -> f64 {
        let normal = 10.0_f64.powf(-0.555 + 1.081 * arc.log10() + 0.001_1 * gap);
        4.184 * 1.5 * normal * (t / 0.2) * (610.0 / away).powf(1.473)
    }

    fn burns(bolted: f64, gap: f64) -> (f64, f64) {
        let mut net = Network::<Complex>::default();
        let [a, b, c, star] = [0; 4].map(|_| net.node(Domain::Electric));
        let x = PHASE / (1e3 * bolted);
        let supply = [a, b, c, Node::REFERENCE];
        net.add(Source::balanced(supply, Volts::new(PHASE), 0.0, Ohms::new(0.1 * x), Henries::new(x / OMEGA)));
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let arc = net.add(Arc::new([a, b, c, star], Meters::new(1e-3 * gap)));
        net.get_mut(arc).unwrap().strike();
        for _ in 0..48 {
            net.step(DT).unwrap();
        }
        let arc = net.get(arc).unwrap();
        (1e-3 * arc.currents()[0].value(), arc.gives().1.value())
    }

    /// Out of 10 to 35 kA bolted it draws what the standard's fit to 300 tests gives, to a sixth, half or less; and what it puts on a surface at
    /// 610 mm in 0.2 s is what the standard's other fit gives, to an eighth.
    #[test]
    fn it_burns_as_the_standard_measured() {
        for (bolted, gap) in [(10.0, 32.0), (20.0, 32.0), (35.0, 32.0), (20.0, 25.0)] {
            let (arc, energy) = burns(bolted, gap);
            let want = standard(bolted, gap, 0.4);
            let on = 1e-4 * Cabinet::Switchboard.on(Joules::new(energy), Meters::new(0.61)).value();
            let should = incident(want, gap, 0.2, 610.0);
            println!("{bolted} kA over {gap} mm: {arc:.1} for {want:.1} kA; {on:.1} for {should:.1} J/cm²");
            assert!((arc / want - 1.0).abs() < 0.17 && (on / should - 1.0).abs() < 0.12);
        }
    }

    /// On 1.2 A of fault current it cannot burn; and a burn's reach is where its heat is a burn's.
    #[test]
    fn it_goes_out_on_a_weak_supply() {
        let mut net = Network::<Complex>::default();
        let [a, b, c, star] = [0; 4].map(|_| net.node(Domain::Electric));
        let supply = [a, b, c, Node::REFERENCE];
        net.add(Source::balanced(supply, Volts::new(PHASE), 0.0, Ohms::new(200.0), Henries::ZERO));
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let arc = net.add(Arc::new([a, b, c, star], Meters::new(0.032)));
        net.get_mut(arc).unwrap().strike();
        for _ in 0..24 {
            net.step(DT).unwrap();
        }
        assert!(!net.get(arc).unwrap().burning() && net.get(arc).unwrap().currents()[0] == Amps::ZERO);
        let energy = Joules::new(1e6);
        let at = Cabinet::Switchboard.reach(energy);
        assert!((Cabinet::Switchboard.on(energy, at).value() / BURNS.value() - 1.0).abs() < 1e-9);
    }
}
