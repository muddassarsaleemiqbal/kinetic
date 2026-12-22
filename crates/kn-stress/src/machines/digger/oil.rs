//! The digger's oil: one load-sensing pump on the engine's crank, and a bank of closed-centre sections, each a
//! compensator ahead of a proportional spool, so a section's flow follows its lever alone, whatever its load and
//! whatever the others ask, until the pump's flow or its torque runs out. Each ram and motor hangs on a pair of
//! counterbalance valves on its ports, with a relief on each side and make-up from the tank past a check.
//!
//! Its 300 L are cooled beside the engine's radiator once they are warm ([`OilTank`]), and left out in a frost they are cold: thick in every hose and at the
//! pump's shaft, so its arm is slow until it has worked itself warm.
//!
//! The figures are estimates of the 20 t class from its makers' data sheets: two 112 cm³/rev pumps (one here), 34.3
//! MPa, a slewing torque of 62 kN m, a drawbar pull of 205 kN.

use kn_couple_machines::{Cooler, HydraulicOilSpec};
use kn_math::DVec3;
use kn_net::fluid::{
    BreakerSpec, Check, Compensator, Counterbalance, Cylinder, HYDRAULIC_OIL, HydraulicHammer, HydraulicMotor, Orifice,
    Relief, SectionalValve, Sensing, SensingPump, Tank, Volume,
};
use kn_net::{Domain, Handle, Network, Node, Settings, Store};
use kn_physics::JointId;
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Kelvin, Meters, NewtonMeters, Pascals, Seconds,
    SquareMeters, WattsPerKelvin,
};

use super::super::oil_tank::{OilTank, Site};
use super::build::Frame;
use crate::Coupled;
use crate::scenes::machine::{Act, Drive};
use crate::scenes::parts::hose;

/// The engine's rated speed, rad/s (2,000 rpm), and the torque the pump may ask of it, N m: 88 kW there.
pub const RATED: f64 = 2000.0 * core::f64::consts::PI / 30.0;
pub const TORQUE: f64 = 420.0;
/// The pump's displacement, cm³/rev, the margin it holds over the highest load, a compensator's drop across its spool,
/// and the highest working pressure, bar.
const PUMP: f64 = 224.0;
const MARGIN: f64 = 25.0;
const DROP: f64 = 14.0;
const HIGHEST: f64 = 343.0;
/// The slewing motor's relief, bar, and its displacement through its gear and the ring's, m³/rad: 62 kN m at it.
const SLEW_RELIEF: f64 = 270.0;
const SLEW: f64 = 62e3 / (SLEW_RELIEF * 1e5 * 0.9);
/// A travel motor's through its final drive, m³/rad: half of 205 kN on a sprocket of 0.35 m at the highest pressure.
const TRAVEL: f64 = 0.5 * 205e3 * 0.35 / (HIGHEST * 1e5 * 0.9);
/// What a grapple's ram closes with, bar, and its flow, L/min.
const CLOSES: f64 = 220.0;
const JAWS: f64 = 90.0;
/// Each section's flow at full lever, L/min.
const FLOWS: [f64; 6] = [170.0, 400.0, 380.0, 280.0, 220.0, 220.0];

/// Its tank, m, the oil in it, m³, and how warm a day's work keeps it, °C; its cooler, W/K, 35 kW at 35 K over the air, and where that begins to open, °C.
const TANK: DVec3 = DVec3::new(0.6, 1.0, 0.7);
const OILED: f64 = 0.3;
const WORKED: f64 = 50.0;
const COOLER: (f64, f64) = (1_000.0, 40.0);

/// A section of the bank: its spool and the flow at full lever, m³/s.
#[derive(Clone, Copy, Debug)]
struct Section {
    spool: Handle<SectionalValve>,
    full: f64,
}

/// The digger's network and its levers.
pub struct Oil {
    /// The network and its ports on the joints.
    pub coupled: Coupled<f64>,
    sections: Vec<Section>,
    pump: Handle<SensingPump>,
    /// Its oil, and the weather round its tank.
    pub warm: OilTank,
    /// The boom's, the stick's and the bucket's rams.
    rams: Vec<Handle<Cylinder>>,
    /// The bank's gallery, its return and its sensing line.
    ways: [Node; 3],
    /// Its breaker's section and the breaker, where it has one.
    hammer: Option<(Handle<SectionalValve>, Handle<HydraulicHammer>)>,
}

/// What a section drives.
enum Work<'a> {
    Rams(&'a [Act]),
    Jaws(&'a [Act]),
    Motor(JointId, f64, f64),
}

impl Oil {
    /// The bank for `frame`'s rams, its slewing ring and the `sprockets`' hinges, left then right. `None` for a ram that
    /// is not one.
    #[must_use]
    pub fn new(frame: &Frame, sprockets: [JointId; 2]) -> Option<Self> {
        let mut c = Coupled::new(Network::<f64>::new(Settings::default()));
        // A 0.3 m³ tank at the air's pressure.
        let tank = c.net.add_store(OILED, 1.0);
        let oil = HYDRAULIC_OIL;
        let node = |c: &mut Coupled<f64>| c.net.node(Domain::Hydraulic);
        let (inlet, gallery, sensed) = (node(&mut c), node(&mut c), node(&mut c));
        let (suction, returns) = (fitting(&mut c.net, tank), node(&mut c));
        hose(&mut c.net, (suction, inlet), (0.08, 0.8, 1), oil);
        let back = fitting(&mut c.net, tank);
        hose(&mut c.net, (returns, back), (0.05, 2.0, 1), oil);
        let sensing = Sensing { margin: Pascals::from_bar(MARGIN), cut_off: Pascals::from_bar(HIGHEST) };
        let d = CubicMetersPerRadian::from_cc_per_rev(PUMP);
        let pump = SensingPump::new([inlet, gallery, sensed], d, 0.9, 0.04, RATED, sensing);
        let pump = c.net.add(pump.limited(NewtonMeters::new(TORQUE)));
        c.link(frame.crank, pump);
        let rated = lpm(400.0);
        c.net.add(Relief::new(gallery, returns, Pascals::from_bar(HIGHEST + 25.0), rated));
        c.net.add(Volume::new(gallery, CubicMeters::new(1e-3), oil));
        c.net.add(Volume::new(sensed, CubicMeters::new(5e-5), oil));
        c.net.add(Orifice::new(sensed, returns, SquareMeters::new(3e-7), oil));
        let celsius = |t: f64| Kelvin::from_celsius(t).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let cooler = Cooler { core: WattsPerKelvin::new(COOLER.0), opens: celsius(COOLER.1) };
        let spec = HydraulicOilSpec::vg46(CubicMeters::new(OILED), Some(cooler));
        let warm = OilTank::new(&spec, TANK, celsius(WORKED), Site::Shop.day());
        let ways = [gallery, returns, sensed];
        let mut out = Self { coupled: c, sections: Vec::new(), pump, warm, rams: Vec::new(), ways, hammer: None };
        let [ring, ..] = frame.joints;
        let boom = frame.rams.get(0..2)?;
        let (stick, bucket) = (frame.rams.get(2..3)?, frame.rams.get(3..4)?);
        let [left, right] = sprockets;
        let works = [
            Work::Motor(ring, SLEW, SLEW_RELIEF),
            Work::Rams(boom),
            Work::Rams(stick),
            Work::Rams(bucket),
            Work::Motor(left, TRAVEL, HIGHEST),
            Work::Motor(right, TRAVEL, HIGHEST),
        ];
        for (work, flow) in works.iter().zip(FLOWS) {
            out.section(ways, work, flow)?;
        }
        Some(out)
    }

    /// Adds the section working `work`, `flow` L/min at full lever, on the gallery, the return and the sensing line.
    fn section(&mut self, [gallery, returns, sensed]: [Node; 3], work: &Work<'_>, flow: f64) -> Option<()> {
        let oil = HYDRAULIC_OIL;
        let c = &mut self.coupled;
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
            Work::Rams(rams) => (rams.first()?.hose, 0.025, 1.1 * HIGHEST, HIGHEST + 35.0, 4.5),
            Work::Jaws(rams) => (rams.first()?.hose, 0.019, 1.1 * CLOSES, CLOSES, 4.5),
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
        match work {
            Work::Rams(rams) | Work::Jaws(rams) => {
                for ram in *rams {
                    let Drive::Cylinder { bore, rod, stroke } = ram.drive else { return None };
                    let size = [bore, rod, stroke].map(Meters::new);
                    let h = c.net.add(Cylinder::new(ca, cb, size[0], size[1], size[2], oil));
                    c.link(ram.joint, h);
                    self.rams.push(h);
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
        self.sections.push(Section { spool, full: full.value() });
        Some(())
    }

    /// Fits it with a breaker of `spec` on its auxiliary section: one way, set to the middle of what the breaker is meant for, its hoses along the arm.
    pub fn fit(&mut self, spec: BreakerSpec) {
        let oil = HYDRAULIC_OIL;
        let c = &mut self.coupled;
        let [gallery, returns, sensed] = self.ways;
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
        self.hammer = Some((spool, hammer));
    }

    /// Fits it with a grapple worked by the ram `act` on its auxiliary section: once full on, a relief valve on the ram's port sets how hard it holds, and with
    /// the lever let go its counterbalance valves keep the oil in. False where that is no ram.
    pub fn grips(&mut self, act: &Act) -> bool {
        self.section(self.ways, &Work::Jaws(core::slice::from_ref(act)), JAWS).is_some()
    }

    /// The grapple's lever, from −1, opening, to 1, closing.
    pub fn jaws(&mut self, lever: f64) {
        let Some(s) = self.sections.get(FLOWS.len()) else { return };
        if let Some(v) = self.coupled.net.get_mut(s.spool) {
            v.command = SectionalValve::command_for(lever.clamp(-1.0, 1.0));
        }
    }

    /// Opens its breaker's section or shuts it, its tool `pressed` against the work or not.
    pub fn hammers(&mut self, open: bool, pressed: bool) {
        let Some((spool, hammer)) = self.hammer else { return };
        if let Some(v) = self.coupled.net.get_mut(spool) {
            v.command = SectionalValve::command_for(if open { 1.0 } else { 0.0 });
        }
        if let Some(h) = self.coupled.net.get_mut(hammer) {
            h.press(pressed);
        }
    }

    /// Its breaker, to read.
    #[must_use]
    pub fn hammer(&self) -> Option<&HydraulicHammer> {
        self.coupled.net.get(self.hammer?.1)
    }

    /// After the network's commit of `h` s: its losses warm the oil, and the oil as it is then goes through every part.
    pub fn heat(&mut self, h: f64) {
        self.warm.step(&mut self.coupled.net, Seconds::new(h));
    }

    /// Asks each section (the house's slewing, the boom, the stick, the bucket, the left track, the right) for a flow, m³/s,
    /// into its A line (a ram pushed out, a motor turned forward) or its B line.
    pub fn ask(&mut self, flows: [f64; 6]) {
        for (s, q) in self.sections.iter().zip(flows) {
            if let Some(v) = self.coupled.net.get_mut(s.spool) {
                v.command = SectionalValve::command_for((q / s.full).clamp(-1.0, 1.0));
            }
        }
    }

    /// The pump, to read.
    #[must_use]
    pub fn pump(&self) -> Option<&SensingPump> {
        self.coupled.net.get(self.pump)
    }

    /// The rams' forces, N, out positive: the boom's two, the stick's, the bucket's, and a grapple's.
    #[must_use]
    pub fn forces(&self) -> Vec<f64> {
        self.rams.iter().filter_map(|&r| self.coupled.net.get(r)).map(|r| r.force().value()).collect()
    }
}

/// The flow the slewing motor needs to turn the house at `rate`, rad/s, m³/s.
#[must_use]
pub fn slew_flow(rate: f64) -> f64 {
    SLEW * rate
}

/// The flow a travel motor needs to turn its sprocket at `rate`, rad/s, m³/s.
#[must_use]
pub fn travel_flow(rate: f64) -> f64 {
    TRAVEL * rate
}

/// `q` L/min.
fn lpm(q: f64) -> CubicMetersPerSecond {
    CubicMetersPerSecond::from_liters_per_minute(q)
}

/// A new fitting on the tank (0.5 m² floor, 0.4 m³), its node.
fn fitting(net: &mut Network<f64>, tank: Store) -> Node {
    let node = net.node(Domain::Hydraulic);
    let port = Tank::port(node, tank, net, SquareMeters::new(0.5), CubicMeters::new(0.4), HYDRAULIC_OIL);
    net.add(port);
    node
}
