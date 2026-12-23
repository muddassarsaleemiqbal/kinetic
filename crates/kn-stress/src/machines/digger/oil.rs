//! The digger's oil: one load-sensing pump on the engine's crank, and a bank of six sections ([`Bank`]) for its house's
//! slewing, its boom, stick and bucket, and its two tracks.
//!
//! Its 300 L are cooled beside the engine's radiator once they are warm ([`OilTank`]), and left out in a frost they are cold: thick in every hose and at the
//! pump's shaft, so its arm is slow until it has worked itself warm.
//!
//! The tracks' oil goes down through the centre joint in the slewing ring ([`CentreJoint`]), whose seals wear as the house
//! goes round.
//!
//! The figures are estimates of the 20 t class from its makers' data sheets: two 112 cm³/rev pumps (one here), 34.3
//! MPa, a slewing torque of 62 kN m, a drawbar pull of 205 kN.

use kn_couple_damage::{CentreJoint, CentreJointSpec};
use kn_couple_machines::{Cooler, HydraulicOilSpec};
use kn_math::DVec3;
use kn_net::fluid::{BreakerSpec, Cylinder, HYDRAULIC_OIL, HydraulicHammer, SectionalValve, SensingPump};
use kn_net::{Handle, Network, Settings};
use kn_physics::JointId;
use kn_units::{CubicMeters, Kelvin, Pascals, Radians, Seconds, WattsPerKelvin};

use super::super::oil_tank::{OilTank, Site};
use super::build::Frame;
use crate::Coupled;
use crate::machines::bank::{Bank, Section, Size, Work};
use crate::scenes::machine::Act;

/// The engine's rated speed, rad/s (2,000 rpm), and the torque the pump may ask of it, N m: 88 kW there.
pub const RATED: f64 = 2000.0 * core::f64::consts::PI / 30.0;
pub const TORQUE: f64 = 420.0;
/// The pump's displacement, cm³/rev, the margin it holds over the highest load and the highest working pressure, bar.
const PUMP: f64 = 224.0;
const MARGIN: f64 = 25.0;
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

/// A season's work on its centre joint: 2,500 h of two loads a minute swung a quarter turn and back, its tracks' lines
/// standing on the whole at 5 bar over one another.
const SEASON: (f64, f64) = (2_500.0 * 120.0 * core::f64::consts::PI, 5.0);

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
    /// The joint in its slewing ring that its tracks' oil goes through.
    pub joint: CentreJoint,
    /// Its bank, for what is fitted to it later.
    bank: Bank,
    /// Its breaker's section and the breaker, where it has one.
    hammer: Option<(Handle<SectionalValve>, Handle<HydraulicHammer>)>,
}

impl Oil {
    /// The bank for `frame`'s rams, its slewing ring and the `sprockets`' hinges, left then right. `None` for a ram that
    /// is not one.
    #[must_use]
    pub fn new(frame: &Frame, sprockets: [JointId; 2]) -> Option<Self> {
        let mut c = Coupled::new(Network::<f64>::new(Settings::default()));
        // A 0.3 m³ tank at the air's pressure.
        let tank = c.net.add_store(OILED, 1.0);
        let size = Size { pump: PUMP, rated: RATED, torque: TORQUE, margin: MARGIN, highest: HIGHEST, relief: 400.0 };
        let bank = Bank::new(&mut c, frame.crank, tank, &size);
        let celsius = |t: f64| Kelvin::from_celsius(t).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let cooler = Cooler { core: WattsPerKelvin::new(COOLER.0), opens: celsius(COOLER.1) };
        let spec = HydraulicOilSpec::vg46(CubicMeters::new(OILED), Some(cooler));
        let warm = OilTank::new(&spec, TANK, celsius(WORKED), Site::Shop.day());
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
        let mut sections = Vec::new();
        for (work, flow) in works.iter().zip(FLOWS) {
            sections.push(bank.section(&mut c, work, flow)?);
        }
        // From the top down: the left track's line ahead and its line back, then the right's.
        let [.., left, right] = sections.as_slice() else { return None };
        let passages: Vec<_> = [left, right].iter().flat_map(|s| [s.lines[1], s.lines[0]]).collect();
        let joint = CentreJoint::new(&mut c.net, &passages, bank.returns, &CentreJointSpec::DIGGER, HYDRAULIC_OIL);
        let rams = sections.iter().flat_map(|s| s.rams.iter().copied()).collect();
        Some(Self { coupled: c, sections, pump: bank.pump, warm, rams, joint, bank, hammer: None })
    }

    /// Adds the section working `work`, `flow` L/min at full lever.
    fn works(&mut self, work: &Work<'_>, flow: f64) -> Option<()> {
        let section = self.bank.section(&mut self.coupled, work, flow)?;
        self.rams.extend(&section.rams);
        self.sections.push(section);
        Some(())
    }

    /// Fits it with a breaker of `spec` on its auxiliary section ([`Bank::breaker`]).
    pub fn fit(&mut self, spec: BreakerSpec) {
        self.hammer = Some(self.bank.breaker(&mut self.coupled, spec));
    }

    /// Fits it with a grapple worked by the ram `act` on its auxiliary section: once full on, a relief valve on the ram's port sets how hard it holds, and with
    /// the lever let go its counterbalance valves keep the oil in. False where that is no ram.
    pub fn grips(&mut self, act: &Act) -> bool {
        self.works(&Work::Eased(core::slice::from_ref(act), CLOSES), JAWS).is_some()
    }

    /// The grapple's lever, from −1, opening, to 1, closing.
    pub fn jaws(&mut self, lever: f64) {
        let Some(s) = self.sections.get(FLOWS.len()) else { return };
        s.pull(&mut self.coupled, lever);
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

    /// After the network's commit of `h` s, its house `turned` so far round its ring, rad: its centre joint wears, its losses
    /// warm the oil, and the oil as it is then goes through every part.
    pub fn heat(&mut self, h: f64, turned: f64) {
        self.joint.sample(&mut self.coupled.net, Radians::new(turned));
        self.warm.step(&mut self.coupled.net, Seconds::new(h));
    }

    /// Works its centre joint a season, 2,500 h, with sand on it.
    pub fn season(&mut self) {
        let (turned, bar) = SEASON;
        self.joint.work(&mut self.coupled.net, Radians::new(turned), Pascals::from_bar(bar));
    }

    /// What gets by its centre joint's seals now, from the top, L/min.
    #[must_use]
    pub fn passes(&self) -> Vec<f64> {
        self.joint.flows(&self.coupled.net).iter().map(|q| 6e4 * q.value()).collect()
    }

    /// Asks each section (the house's slewing, the boom, the stick, the bucket, the left track, the right) for a flow, m³/s,
    /// into its A line (a ram pushed out, a motor turned forward) or its B line.
    pub fn ask(&mut self, flows: [f64; 6]) {
        for (s, q) in self.sections.iter().zip(flows) {
            s.ask(&mut self.coupled, q);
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
