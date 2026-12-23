//! A load-sensing hydraulic bank, as mobile machines have it: one pump on the engine's crank, and closed-centre
//! sections, each a compensator ahead of a proportional spool, so a section's flow follows its lever alone, whatever its
//! load and whatever the others ask, until the pump's flow or its torque runs out. Each ram and motor hangs on a pair of
//! counterbalance valves on its ports, with a relief on each side and make-up from the tank past a check.

use kn_net::fluid::{
    BreakerSpec, Check, Compensator, Counterbalance, Cylinder, HYDRAULIC_OIL, HydraulicHammer, HydraulicMotor, Orifice,
    PriorityValve, Pump, Relief, SectionalValve, Sensing, SensingPump, SteeringSpec, SteeringUnit, Tank, Unloader,
    Volume,
};
use kn_net::{Domain, Handle, Network, Node, Store};
use kn_physics::JointId;
use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, NewtonMeters, Pascals, SquareMeters};

use crate::Coupled;
use crate::scenes::machine::{Act, Drive};
use crate::scenes::parts::hose;

/// A compensator's drop across its spool, bar.
const DROP: f64 = 14.0;
/// The speed a second pump on the wheels' shaft is rated at, rad/s.
const SECOND: f64 = 60.0;

/// A bank's pump and its pressures.
#[derive(Clone, Copy, Debug)]
pub struct Size {
    /// The pump's displacement, cm³/rev, and the speed it is rated at, rad/s.
    pub pump: f64,
    /// That speed.
    pub rated: f64,
    /// The torque it may ask of the engine, N m.
    pub torque: f64,
    /// The margin it holds over the highest load, bar.
    pub margin: f64,
    /// The highest working pressure, bar.
    pub highest: f64,
    /// The gallery's relief's flow, L/min.
    pub relief: f64,
}

/// A bank: its gallery, its return and its sensing line, for its sections.
#[derive(Clone, Copy, Debug)]
pub struct Bank {
    gallery: Node,
    /// Its return to the tank.
    pub returns: Node,
    sensed: Node,
    highest: f64,
    /// Its pump.
    pub pump: Handle<SensingPump>,
}

/// A section of a bank: its spool, the flow at full lever, m³/s, and the rams it works.
#[derive(Clone, Debug)]
pub struct Section {
    spool: Handle<SectionalValve>,
    full: f64,
    /// Its two lines where they come to what it works, ahead of its counterbalance valves.
    pub lines: [Node; 2],
    /// Its rams.
    pub rams: Vec<Handle<Cylinder>>,
    /// Its work's two ports, past the valves that hold its load: a ram's cap and its rod end.
    pub ports: [Node; 2],
}

/// A bank's steering, served before its sections ([`Bank::steered`]).
#[derive(Clone, Copy, Debug)]
pub struct Steering {
    /// Its unit, to be linked to the steering wheel.
    pub unit: Handle<SteeringUnit>,
    /// The valve that serves it first.
    pub first: Handle<PriorityValve>,
    /// Its pump's line and the unit's own supply.
    lines: [Node; 2],
}

/// What a section drives.
pub(crate) enum Work<'a> {
    /// Rams side by side.
    Rams(&'a [Act]),
    /// Rams side by side whose ports relieve at a pressure of their own, bar, under the pump's: a grapple's.
    Eased(&'a [Act], f64),
    /// A motor on a joint: its displacement, m³/rad at the joint, and its relief, bar.
    Motor(JointId, f64, f64),
}

impl Bank {
    /// A bank on `c`, its pump of `size` on `crank` drawing from `tank`.
    pub fn new(c: &mut Coupled<f64>, crank: JointId, tank: Store, size: &Size) -> Self {
        Self::on(c, crank, tank, size, None)
    }

    /// The same whose pump serves a steering unit of `spec` first, which works the rams `acts`: a positive turn of the wheel pushes the second one
    /// out and pulls the first one in. `None` for a ram that is not one.
    pub(crate) fn steered(
        c: &mut Coupled<f64>,
        crank: JointId,
        tank: Store,
        size: &Size,
        (spec, acts): (SteeringSpec, &[Act; 2]),
    ) -> Option<(Self, Steering)> {
        let oil = HYDRAULIC_OIL;
        let [outlet, main, supply, signal, a, b] = [(); 6].map(|()| c.net.node(Domain::Hydraulic));
        let bank = Self::on(c, crank, tank, size, Some(outlet));
        let gallery = bank.gallery;
        // Nothing that another pump gives the steering goes back through this one.
        c.net.add(Check::new(outlet, main, Pascals::from_bar(0.3), lpm(size.relief)));
        c.net.add(Volume::new(main, CubicMeters::new(1e-4), oil));
        let area = SectionalValve::centre_for(lpm(size.relief), Pascals::from_bar(2.0), oil);
        let first = c.net.add(PriorityValve::new([main, supply, gallery, signal], Pascals::from_bar(DROP), area, oil));
        for node in [gallery, supply, signal] {
            c.net.add(Volume::new(node, CubicMeters::new(1e-4), oil));
        }
        c.net.add(Check::new(signal, bank.sensed, Pascals::from_bar(0.2), lpm(20.0)));
        // With no pump the wheel draws its oil from the tank.
        c.net.add(Check::new(bank.returns, supply, Pascals::from_bar(0.1), spec.rated));
        let unit = c.net.add(SteeringUnit::new([supply, bank.returns, a, b, signal], spec, oil));
        let highest = 0.84 * size.highest;
        let mut ends = Vec::new();
        for (port, act) in [(b, acts.first()?), (a, acts.get(1)?)] {
            let line = c.net.node(Domain::Hydraulic);
            hose(&mut c.net, (port, line), (0.019, act.hose, 1), oil);
            // Its shock valves: what a wheel's blow makes over the setting goes to the tank, and the other side fills from it.
            c.net.add(Relief::new(line, bank.returns, Pascals::from_bar(highest), spec.rated));
            c.net.add(Check::new(bank.returns, line, Pascals::from_bar(0.2), spec.rated));
            ends.push(line);
        }
        let (other, port) = (*ends.first()?, *ends.get(1)?);
        for (act, (cap, rod_end)) in acts.iter().zip([(other, port), (port, other)]) {
            let Drive::Cylinder { bore, rod, stroke } = act.drive else { return None };
            let [bore, rod, stroke] = [bore, rod, stroke].map(Meters::new);
            let ram = c.net.add(Cylinder::new(cap, rod_end, bore, rod, stroke, oil));
            c.link(act.joint, ram);
        }
        Some((bank, Steering { unit, first, lines: [outlet, supply] }))
    }

    /// Gives `steering` a second pump for when the first one stands still, as heavy machines on wheels have (ISO 5010's secondary steering): on
    /// `shaft`, which the wheels turn, of so many cm³ a turn, relieved at so many bar. While the first pump has pressure its oil goes round to
    /// the tank at next to none. Gives the valve that sends it there.
    pub fn second(
        &self,
        c: &mut Coupled<f64>,
        shaft: JointId,
        steering: &Steering,
        (cc, relief): (f64, f64),
    ) -> Handle<Unloader> {
        let (oil, bar) = (HYDRAULIC_OIL, Pascals::from_bar);
        let line = c.net.node(Domain::Hydraulic);
        let [outlet, supply] = steering.lines;
        let size = CubicMetersPerRadian::from_cc_per_rev(cc);
        let full = CubicMetersPerSecond::new(size.value() * SECOND);
        c.net.add(Volume::new(line, CubicMeters::new(1e-4), oil));
        let pump = c.net.add(Pump::new(self.returns, line, size, 0.9, 0.05, bar(relief), SECOND));
        c.link(shaft, pump);
        c.net.add(Relief::new(line, self.returns, bar(relief), full));
        // Backward it only turns oil over.
        c.net.add(Check::new(self.returns, line, bar(0.1), full));
        c.net.add(Check::new(line, supply, bar(0.3), full));
        let wide = SectionalValve::centre_for(full, bar(3.0), oil);
        c.net.add(Unloader::new([line, self.returns, outlet], bar(15.0), bar(10.0), wide, oil))
    }

    /// A bank whose pump fills `main` where one is given, and the gallery itself where not.
    fn on(c: &mut Coupled<f64>, crank: JointId, tank: Store, size: &Size, main: Option<Node>) -> Self {
        let oil = HYDRAULIC_OIL;
        let node = |c: &mut Coupled<f64>| c.net.node(Domain::Hydraulic);
        let (inlet, gallery, sensed) = (node(c), node(c), node(c));
        let main = main.unwrap_or(gallery);
        let (suction, returns) = (fitting(&mut c.net, tank), node(c));
        hose(&mut c.net, (suction, inlet), (0.08, 0.8, 1), oil);
        let back = fitting(&mut c.net, tank);
        hose(&mut c.net, (returns, back), (0.05, 2.0, 1), oil);
        let highest = size.highest;
        let sensing = Sensing { margin: Pascals::from_bar(size.margin), cut_off: Pascals::from_bar(highest) };
        let d = CubicMetersPerRadian::from_cc_per_rev(size.pump);
        let pump = SensingPump::new([inlet, main, sensed], d, 0.9, 0.04, size.rated, sensing);
        let pump = c.net.add(pump.limited(NewtonMeters::new(size.torque)));
        c.link(crank, pump);
        c.net.add(Relief::new(main, returns, Pascals::from_bar(highest + 25.0), lpm(size.relief)));
        c.net.add(Volume::new(main, CubicMeters::new(1e-3), oil));
        c.net.add(Volume::new(sensed, CubicMeters::new(5e-5), oil));
        c.net.add(Orifice::new(sensed, returns, SquareMeters::new(3e-7), oil));
        Self { gallery, returns, sensed, highest, pump }
    }

    /// Adds the section working `work`, `flow` L/min at full lever, on `c`. `None` for a ram that is not one.
    pub(crate) fn section(&self, c: &mut Coupled<f64>, work: &Work<'_>, flow: f64) -> Option<Section> {
        let oil = HYDRAULIC_OIL;
        let Self { gallery, returns, sensed, highest, .. } = *self;
        let mut node = || c.net.node(Domain::Hydraulic);
        let (p, a, b, load) = (node(), node(), node(), node());
        let (va, vb, ca, cb) = (node(), node(), node(), node());
        let full = lpm(flow);
        let area = SectionalValve::centre_for(full, Pascals::from_bar(DROP), oil);
        let wide = SquareMeters::new(2.0 * area.value());
        c.net.add(Compensator::before([gallery, p, load], Pascals::from_bar(DROP), wide, oil));
        c.net.add(Volume::new(p, CubicMeters::new(5e-5), oil));
        // Its open-centre passage goes nowhere: both its ends are the return gallery.
        let none = SquareMeters::new(1e-9);
        let section = SectionalValve::new([returns, returns, p, returns, a, b], area, none, oil);
        let spool = c.net.add(section.proportional());
        // The shuttle: each line's check into the section's load line, bled to the return, and that one's into the bank's.
        for (from, to) in [(a, load), (b, load), (load, sensed)] {
            c.net.add(Check::new(from, to, Pascals::from_bar(0.2), lpm(20.0)));
        }
        c.net.add(Volume::new(load, CubicMeters::new(2e-5), oil));
        c.net.add(Orifice::new(load, returns, SquareMeters::new(3e-7), oil));
        let (long, wide, setting, relief, ratio) = match work {
            Work::Rams(rams) => (rams.first()?.hose, 0.025, 1.1 * highest, highest + 35.0, 4.5),
            Work::Eased(rams, closes) => (rams.first()?.hose, 0.019, 1.1 * closes, *closes, 4.5),
            Work::Motor(_, _, relief) => (2.0, 0.025, 1.3 * relief, *relief, 3.0),
        };
        hose(&mut c.net, (a, va), (wide, long, 1), oil);
        hose(&mut c.net, (b, vb), (wide, long, 1), oil);
        let setting = Pascals::from_bar(setting);
        c.net.add(Counterbalance::new([va, ca, vb], setting, ratio, area, full, oil));
        c.net.add(Counterbalance::new([vb, cb, va], setting, ratio, area, full, oil));
        for (side, other) in [(ca, cb), (cb, ca)] {
            // A ram's port relieves to the tank; a motor's to its other port.
            let to = if matches!(work, Work::Motor(..)) { other } else { returns };
            c.net.add(Relief::new(side, to, Pascals::from_bar(relief), full));
            c.net.add(Check::new(returns, side, Pascals::from_bar(0.2), full));
        }
        let mut cylinders = Vec::new();
        match work {
            Work::Rams(rams) | Work::Eased(rams, _) => {
                for ram in *rams {
                    let Drive::Cylinder { bore, rod, stroke } = ram.drive else { return None };
                    let size = [bore, rod, stroke].map(Meters::new);
                    let h = c.net.add(Cylinder::new(ca, cb, size[0], size[1], size[2], oil));
                    c.link(ram.joint, h);
                    cylinders.push(h);
                }
            }
            Work::Motor(joint, displacement, rated) => {
                let d = CubicMetersPerRadian::new(*displacement);
                let speed = full.value() / displacement;
                let h = c.net.add(HydraulicMotor::new(ca, cb, d, 0.9, 0.03, Pascals::from_bar(*rated), speed));
                c.link(*joint, h);
                for side in [ca, cb] {
                    c.net.add(Volume::new(side, CubicMeters::new(5e-4), oil));
                }
            }
        }
        Some(Section { spool, full: full.value(), lines: [va, vb], rams: cylinders, ports: [ca, cb] })
    }

    /// Adds a section for a breaker of `spec` on `c`, and the breaker: one way, set to the middle of what the breaker is meant for, its hoses along an arm.
    pub fn breaker(
        &self,
        c: &mut Coupled<f64>,
        spec: BreakerSpec,
    ) -> (Handle<SectionalValve>, Handle<HydraulicHammer>) {
        let oil = HYDRAULIC_OIL;
        let Self { gallery, returns, sensed, .. } = *self;
        let mut node = || c.net.node(Domain::Hydraulic);
        let (p, a, line, back) = (node(), node(), node(), node());
        let [least, most] = spec.flow;
        let full = CubicMetersPerSecond::new(0.5 * (least + most).value());
        let area = SectionalValve::centre_for(full, Pascals::from_bar(DROP), oil);
        let wide = SquareMeters::new(2.0 * area.value());
        c.net.add(Compensator::before([gallery, p, a], Pascals::from_bar(DROP), wide, oil));
        c.net.add(Volume::new(p, CubicMeters::new(5e-5), oil));
        let none = SquareMeters::new(1e-9);
        let section = SectionalValve::new([returns, returns, p, returns, a, returns], area, none, oil);
        let spool = c.net.add(section.proportional());
        c.net.add(Check::new(a, sensed, Pascals::from_bar(0.2), lpm(20.0)));
        c.net.add(Orifice::new(a, returns, SquareMeters::new(3e-7), oil));
        hose(&mut c.net, (a, line), (0.025, 10.0, 1), oil);
        let hammer = c.net.add(HydraulicHammer::new([line, back], spec));
        hose(&mut c.net, (back, returns), (0.032, 10.0, 1), oil);
        (spool, hammer)
    }
}

impl Section {
    /// The pressures in its rams' own chambers, their caps' and their rod ends', the mean of those side by side: past the hoses, which take some of what
    /// its ports show while the oil flows.
    #[must_use]
    pub fn pressures(&self, c: &Coupled<f64>) -> [Pascals; 2] {
        let each = || self.rams.iter().filter_map(|&r| c.net.get(r)).map(Cylinder::pressures);
        let count = each().fold(0.0, |n, _| n + 1.0_f64).max(1.0);
        [0, 1].map(|k| Pascals::new(each().filter_map(|p| p.get(k).map(|p| p.value())).sum::<f64>() / count))
    }

    /// Opens its spool for a flow `q`, m³/s, into its A line (a ram pushed out, a motor turned forward) or, negative, its B
    /// line.
    pub fn ask(&self, c: &mut Coupled<f64>, q: f64) {
        self.pull(c, q / self.full);
    }

    /// Puts its lever at `lever`, from −1, all the way to its B line, to 1, its A line.
    pub fn pull(&self, c: &mut Coupled<f64>, lever: f64) {
        if let Some(v) = c.net.get_mut(self.spool) {
            v.command = SectionalValve::command_for(lever.clamp(-1.0, 1.0));
        }
    }
}

/// `q` L/min.
pub(super) fn lpm(q: f64) -> CubicMetersPerSecond {
    CubicMetersPerSecond::from_liters_per_minute(q)
}

/// A new fitting on the tank (0.5 m² floor, 0.4 m³), its node.
pub(super) fn fitting(net: &mut Network<f64>, tank: Store) -> Node {
    let node = net.node(Domain::Hydraulic);
    let port = Tank::port(node, tank, net, SquareMeters::new(0.5), CubicMeters::new(0.4), HYDRAULIC_OIL);
    net.add(port);
    node
}
