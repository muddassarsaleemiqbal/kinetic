//! A closed-loop hydrostatic transmission (`hydrostatic_transmission`, `machines-drivetrain.md` §4.5): what drives a
//! skid-steer, a roller, a dozer's tracks and the variable leg of a tractor's power split (Merritt, *Hydraulic Control
//! Systems*, 1967, §4.4 and §4.5; Manring, *Hydraulic Control Systems*, 2005, ch. 8; Renius, *Fundamentals of Tractor
//! Design*, 2020, ch. 6).
//!
//! An over-centre pump and a motor ([`SwashUnit`]) joined port to port by two lines. Pump stroke sets the speed and its
//! sign: there is no clutch and no reverse gear, and an overrunning load drives the pump and is held by the engine. The
//! rest keeps the loop alive:
//!
//! - **The charge pump** (fixed, on the pump's shaft) draws from the tank into the charge gallery, whose relief holds it
//!   at 20 to 30 bar; a check valve lets it into whichever line is low, to make up what the units leak to their cases.
//!   Without it (a dead engine, a worn pump) the low line cavitates and the drive lets go.
//! - **Two reliefs**, line to gallery, open when a line passes its setting: a stalled machine blows its oil round the pump
//!   and turns the engine's power to heat.
//! - **The bypass** joins the two lines while it is open, so a dead machine can be towed; shut, a dead machine's motor
//!   pumps into a pump that stands still and holds it, save for what leaks.
//!
//! Half of each unit's rated leak goes across its ports and half to its case (this crate's choice).

use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Pascals, SquareMeters};

use kn_net_core::{Domain, Element, Handle, Network, Node};

use crate::{Check, Fluid, Leak, Orifice, Pump, Relief, SwashSpec, SwashUnit, Volume};

/// The charge pump's hydromechanical efficiency and slip (a gear pump's, estimated).
const CHARGE_PUMP: (f64, f64) = (0.85, 0.1);
/// The charge check valves' cracking pressure, Pa (0.3 bar; a data sheet's 0.2 to 0.5).
const CHECK: f64 = 0.3e5;

/// What a hydrostatic transmission is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HydrostatSpec {
    /// Its pump.
    pub pump: SwashSpec,
    /// Its motor, and the stroke it stands at: 1 for a fixed one.
    pub motor: SwashSpec,
    /// The charge pump's displacement, on the pump's shaft.
    pub charge: CubicMetersPerRadian,
    /// What the charge relief holds the gallery at.
    pub charge_pressure: Pascals,
    /// What the line reliefs open at, over the gallery.
    pub relief: Pascals,
    /// The oil in each line, its share of the units' own included.
    pub line: CubicMeters,
    /// The bypass valve's opening.
    pub bypass: SquareMeters,
    /// Its oil.
    pub fluid: Fluid,
}

/// A hydrostatic transmission's parts in a network, and its nodes.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Hydrostat {
    /// The pump: its shaft is the engine's.
    pub pump: Handle<SwashUnit>,
    /// The motor: its shaft drives the wheels.
    pub motor: Handle<SwashUnit>,
    /// The charge pump, on the pump's shaft too.
    pub charge: Handle<Pump>,
    /// The line the pump delivers into turning forward at a forward stroke, and the other.
    pub lines: [Node; 2],
    /// The charge gallery.
    pub gallery: Node,
    tank: Node,
    checks: [Handle<Check>; 2],
    reliefs: [Handle<Relief>; 2],
    charge_relief: Handle<Relief>,
    leaks: [Handle<Leak>; 2],
    bypass: Handle<Orifice>,
    opening: SquareMeters,
}

impl Hydrostat {
    /// Builds `spec` into `net`, its charge pump drawing from `tank` and its cases and charge relief draining there, its
    /// pump centred. The lines start full at no pressure: they come up to charge in the first tenths of a second the
    /// engine turns.
    pub fn new(net: &mut Network<f64>, tank: Node, spec: &HydrostatSpec) -> Self {
        let [a, b, gallery] = [(); 3].map(|()| net.node(Domain::Hydraulic));
        let halved = |s: SwashSpec| SwashSpec { slip: 0.5 * s.slip, ..s };
        let full = |s: &SwashSpec| s.displacement.value() * s.rated_speed.abs();
        let pump = net.add(SwashUnit::new(b, a, &halved(spec.pump)));
        let motor = net.add(SwashUnit::new(a, b, &halved(spec.motor)).at_stroke(1.0));
        let speed = spec.pump.rated_speed.abs();
        let (eta, slip) = CHARGE_PUMP;
        let charge = net.add(Pump::new(tank, gallery, spec.charge, eta, slip, spec.charge_pressure, speed));
        let made_up = CubicMetersPerSecond::new(spec.charge.value() * speed);
        let charge_relief = net.add(Relief::new(gallery, tank, spec.charge_pressure, made_up));
        let rated = CubicMetersPerSecond::new(full(&spec.pump));
        let lost = 0.5 * (spec.pump.slip * full(&spec.pump) + spec.motor.slip * full(&spec.motor));
        let case = CubicMetersPerSecond::new(lost);
        let [(ca, ra, la), (cb, rb, lb)] = [a, b].map(|n| {
            net.add(Volume::new(n, spec.line, spec.fluid));
            let check = net.add(Check::new(gallery, n, Pascals::new(CHECK), made_up));
            let relief = net.add(Relief::new(n, gallery, spec.relief, rated));
            (check, relief, net.add(Leak::new(n, tank, case, spec.pump.rated)))
        });
        net.add(Volume::new(gallery, CubicMeters::new(0.25 * spec.line.value()), spec.fluid));
        let bypass = net.add(Orifice::new(a, b, SquareMeters::ZERO, spec.fluid));
        Self {
            pump,
            motor,
            charge,
            lines: [a, b],
            gallery,
            tank,
            checks: [ca, cb],
            reliefs: [ra, rb],
            charge_relief,
            leaks: [la, lb],
            bypass,
            opening: spec.bypass,
        }
    }

    /// Asks the pump's servo for `stroke`, −1 (full astern) to 1 (full ahead).
    pub fn drive(&self, net: &mut Network<f64>, stroke: f64) {
        if let Some(p) = net.get_mut(self.pump) {
            p.ask(stroke);
        }
    }

    /// Asks a variable motor's servo for `stroke`: less of it turns the wheels faster with less torque.
    pub fn gear(&self, net: &mut Network<f64>, stroke: f64) {
        if let Some(m) = net.get_mut(self.motor) {
            m.ask(stroke);
        }
    }

    /// Opens the bypass, for a tow, or shuts it.
    pub fn tow(&self, net: &mut Network<f64>, open: bool) {
        if let Some(b) = net.get_mut(self.bypass) {
            b.set_area(if open { self.opening } else { SquareMeters::ZERO });
        }
    }

    /// The pressure of the forward line over the other.
    #[must_use]
    pub fn across(&self, net: &Network<f64>) -> Pascals {
        let [a, b] = self.lines;
        Pascals::new(net.potential(a) - net.potential(b))
    }

    /// The oil its line reliefs pass: more than nothing on a stalled machine.
    #[must_use]
    pub fn blown(&self, net: &Network<f64>) -> CubicMetersPerSecond {
        let flow = |r: Handle<Relief>| net.get(r).map_or(0.0, |r| r.flow().value());
        CubicMetersPerSecond::new(self.reliefs.map(flow).iter().sum())
    }

    /// The power it turns to heat, W: its units' friction and leaks, its valves, its cases, its bypass and its charge
    /// pump's circuit.
    #[must_use]
    pub fn heat(&self, net: &Network<f64>) -> f64 {
        let p = |n: Node| net.potential(n);
        let (gallery, tank) = (p(self.gallery), p(self.tank));
        let units = [self.pump, self.motor].map(|u| net.get(u).map_or(0.0, SwashUnit::heat));
        let mut heat: f64 = units.iter().sum();
        for ((r, l), n) in self.reliefs.iter().zip(&self.leaks).zip(self.lines) {
            heat += net.get(*r).map_or(0.0, |r| r.flow().value() * (p(n) - gallery));
            heat += net.get(*l).map_or(0.0, |l| l.flow().value() * (p(n) - tank));
        }
        for (c, n) in self.checks.iter().zip(self.lines) {
            heat += net.get(*c).map_or(0.0, |c| c.flow().value() * (gallery - p(n)));
        }
        heat += net.get(self.charge_relief).map_or(0.0, |r| r.flow().value() * (gallery - tank));
        heat += net
            .get(self.charge)
            .map_or(0.0, |c| c.torque().value() * c.motion().0 - c.flow().value() * c.rise().value());
        heat + net.get(self.bypass).map_or(0.0, |b| b.flow().value() * (p(self.lines[0]) - p(self.lines[1])))
    }
}
