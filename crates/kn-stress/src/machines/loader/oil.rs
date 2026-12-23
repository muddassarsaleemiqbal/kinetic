//! The loader's oil (`docs/catalogue/coverage-machines.md`, WL): one load-sensing pump on the engine's crank, which serves the steering unit first and
//! then a bank of two sections, for the arms and for the bucket.
//!
//! **Ride control.** Going along with a load, a valve joins the lift rams' caps to an accumulator and their rod ends to the tank. The arms then
//! hang on its gas, and what the ground does to the frame reaches the load as over a spring of a hertz or so.

use kn_couple_machines::{Cooler, HydraulicOilSpec};
use kn_math::DVec3;
use kn_net::fluid::{
    Accumulator, Cylinder, HYDRAULIC_OIL, Orifice, PriorityValve, SensingPump, SteeringSpec, SteeringUnit, Volume,
};
use kn_net::{Domain, Handle, Network, Settings};
use kn_physics::JointId;
use kn_units::{CubicMeters, Kelvin, Pascals, Seconds, SquareMeters, WattsPerKelvin};

use super::build::Frame;
use crate::Coupled;
use crate::machines::bank::{Bank, Section, Size, Steering, Work};
use crate::machines::oil_tank::{OilTank, Site};

/// The pump: 100 cm³/rev, 200 L/min at the engine's 2,000 rpm, at 250 bar.
const RATED: f64 = 2000.0 * core::f64::consts::PI / 30.0;
const PUMP: Size = Size { pump: 100.0, rated: RATED, torque: 420.0, margin: 20.0, highest: 250.0, relief: 220.0 };
/// The sections' flows at full lever, L/min: the arms', the bucket's.
const FLOWS: [f64; 2] = [195.0, 170.0];
/// The steering unit: 500 cm³ a turn, amplified to 1.15 L, for 120 L/min: 4.5 turns from lock to lock.
const HELM: (f64, f64, f64) = (500.0, 120.0, 2.3);
/// Ride control's gas, m³, its precharge, bar, and its valve's opening, m².
const RIDE: (f64, f64, f64) = (7.6e-3, 20.0, 1.2e-4);
/// How much of that it opens as the arms are lifted, so that the gas has the load's pressure before they hang on it and they do not drop.
const CHARGES: f64 = 0.05;
/// Its tank, m, the oil in it, m³, and how warm a day's work keeps it, °C; its cooler, W/K, and where that opens, °C.
const TANK: DVec3 = DVec3::new(0.5, 0.6, 0.6);
const OILED: f64 = 0.13;
const WORKED: f64 = 50.0;
const COOLER: (f64, f64) = (900.0, 40.0);

/// The loader's network and its levers.
pub struct Oil {
    /// The network and its ports on the joints.
    pub coupled: Coupled<f64>,
    pump: Handle<SensingPump>,
    steering: Steering,
    sections: [Section; 2],
    gas: Handle<Accumulator>,
    /// Ride control's two valves: the caps' to the gas, the rod ends' to the tank.
    ride: [Handle<Orifice>; 2],
    /// Its oil, and the weather round its tank.
    pub warm: OilTank,
}

impl Oil {
    /// The oil for `frame`'s rams, its pump on the engine's `crank`. `None` for a ram that is not one.
    #[must_use]
    pub fn new(frame: &Frame, crank: JointId) -> Option<Self> {
        let mut c = Coupled::new(Network::<f64>::new(Settings::default()));
        let tank = c.net.add_store(OILED, 1.0);
        let [_, _, tilt, left, right] = *frame.rams.first_chunk::<5>()?;
        let spec = SteeringSpec::sized(HELM.0, HELM.1, HELM.2);
        let (bank, steering) = Bank::steered(&mut c, crank, tank, &PUMP, (spec, &[left, right]))?;
        c.link(frame.helm, steering.unit);
        let lift = bank.section(&mut c, &Work::Rams(frame.rams.get(0..2)?), FLOWS[0])?;
        let tilts = bank.section(&mut c, &Work::Rams(&[tilt]), FLOWS[1])?;
        let (gas, precharge, _) = RIDE;
        let node = c.net.node(Domain::Hydraulic);
        c.net.add(Volume::new(node, CubicMeters::new(2e-4), HYDRAULIC_OIL));
        let gas = c.net.add(Accumulator::new(node, CubicMeters::new(gas), Pascals::from_bar(precharge)));
        let shut = SquareMeters::new(0.0);
        let ride = [(lift.ports[0], node), (lift.ports[1], bank.returns)]
            .map(|(a, b)| c.net.add(Orifice::new(a, b, shut, HYDRAULIC_OIL)));
        let celsius = |t: f64| Kelvin::from_celsius(t).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let cooler = Cooler { core: WattsPerKelvin::new(COOLER.0), opens: celsius(COOLER.1) };
        let spec = HydraulicOilSpec::vg46(CubicMeters::new(OILED), Some(cooler));
        let warm = OilTank::new(&spec, TANK, celsius(WORKED), Site::Shop.day());
        Some(Self { coupled: c, pump: bank.pump, steering, sections: [lift, tilts], gas, ride, warm })
    }

    /// The levers: the arms' (up) and the bucket's (back), each −1 to 1; and ride control on or off.
    pub fn levers(&mut self, [lift, tilt]: [f64; 2], ride: bool) {
        for (s, lever) in self.sections.iter().zip([lift, tilt]) {
            s.pull(&mut self.coupled, lever);
        }
        let open = |on: bool, area: f64| SquareMeters::new(if on { area } else { 0.0 });
        let areas = [open(ride || lift > 0.0, if ride { RIDE.2 } else { CHARGES * RIDE.2 }), open(ride, RIDE.2)];
        for (valve, area) in self.ride.into_iter().zip(areas) {
            if let Some(v) = self.coupled.net.get_mut(valve) {
                v.set_area(area);
            }
        }
    }

    /// After the network's commit of `h` s: its losses warm the oil.
    pub fn heat(&mut self, h: f64) {
        self.warm.step(&mut self.coupled.net, Seconds::new(h));
    }

    /// The pump, to read.
    #[must_use]
    pub fn pump(&self) -> Option<&SensingPump> {
        self.coupled.net.get(self.pump)
    }

    /// The steering unit, to read, and the valve that serves it first.
    #[must_use]
    pub fn steering(&self) -> Option<(&SteeringUnit, &PriorityValve)> {
        Some((self.coupled.net.get(self.steering.unit)?, self.coupled.net.get(self.steering.first)?))
    }

    /// The lift rams' force each and the tilt ram's, N, out positive.
    #[must_use]
    pub fn forces(&self) -> [f64; 2] {
        let one = |s: &Section| -> f64 {
            let ram: Option<&Cylinder> = s.rams.first().and_then(|&r| self.coupled.net.get(r));
            ram.map_or(0.0, |r| r.force().value())
        };
        [one(&self.sections[0]), one(&self.sections[1])]
    }

    /// The lift rams' pressures: their caps', then their rod ends'.
    #[must_use]
    pub fn lifts(&self) -> [Pascals; 2] {
        self.sections[0].pressures(&self.coupled)
    }

    /// The pressure under the arms, Pa, and the oil in ride control's accumulator, m³.
    #[must_use]
    pub fn hung(&self) -> (f64, f64) {
        let net = &self.coupled.net;
        (net.potential(self.sections[0].ports[0]), net.get(self.gas).map_or(0.0, |g| g.contents().value()))
    }
}
