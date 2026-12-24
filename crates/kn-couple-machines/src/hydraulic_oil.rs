//! A hydraulic circuit's oil and how warm it is (`weather-precip.md` §7; `weather-radiation.md` §3.3's exposed tank).
//!
//! What the joints put into a circuit and do not get back out of it ([`Network::take_worked`]) is heat in its oil: every throttle, leak, relief valve and
//! bearing's loss together, with no list of them. The oil and the iron it washes are one lump on a heat network of their own, where the sun and the
//! wind work on its tank through panels (`kn_couple_weather::Soaked` puts them there, or [`HydraulicOil::stand`] a plain one) and a
//! cooler gives heat to the air once its thermostat opens.
//!
//! Its viscosity then follows Walther's law ([`Oil`]) and goes back to every part of the circuit ([`Network::set_viscosity`]): cold oil pulls its strainer into a
//! vacuum, opens its filter's bypass valve and drags at the pump, and hot oil slips back through the pump and the motors. Hot oil ages, twice
//! as fast for every 10 K.

use kn_math::det;
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_heat::{Convection, HeatCapacity, HeatSource};
use kn_units::{CubicMeters, JoulesPerKelvin, Kelvin, Seconds, SquareMetersPerSecond, WattsPerKelvin};
use kn_wear::Oil;

/// Mineral oil's density, kg/m³, and specific heat, J/(kg·K) (`kn_net_fluid::HYDRAULIC_OIL`).
const DENSITY: f64 = 870.0;
const HEAT: f64 = 1_880.0;
/// The viscosity the circuits' parts are rated on, m²/s: VG 46 at 50 °C.
const RATED_ON: f64 = 0.026 / DENSITY;
/// How often the oil's heat is reckoned, s.
const STEP: f64 = 0.25;
/// Over how many kelvin a cooler's thermostat opens.
const OPENS: f64 = 10.0;
/// A power pack shears its oil about this hard, of [`Oil::run`]'s hard running.
const SHEARING: f64 = 0.5;

/// A cooler in the return line: what its core gives the air a kelvin with its fan on, and the oil's temperature where its thermostat begins to open.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cooler {
    /// Its core's heat to the air, fan on.
    pub core: WattsPerKelvin,
    /// Where it begins to open.
    pub opens: Kelvin,
}

/// A circuit's oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HydraulicOilSpec {
    /// Its grade.
    pub grade: Oil,
    /// How much of it there is.
    pub volume: CubicMeters,
    /// The heat the iron it washes takes a kelvin.
    pub iron: JoulesPerKelvin,
    /// Its cooler, if it has one.
    pub cooler: Option<Cooler>,
}

impl HydraulicOilSpec {
    /// `volume` of oil of ISO VG 46, washing iron of half its own heat.
    #[must_use]
    pub fn vg46(volume: CubicMeters, cooler: Option<Cooler>) -> Self {
        let iron = JoulesPerKelvin::new(0.5 * DENSITY * HEAT * volume.value());
        Self { grade: Grade::Vg46.oil(), volume, iron, cooler }
    }
}

/// A hydraulic oil's grade, its viscosity at 40 °C in mm²/s (ISO 3448).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Grade {
    /// VG 22, for winter.
    Vg22,
    /// VG 32.
    Vg32,
    /// VG 46.
    #[default]
    Vg46,
    /// VG 68, for the heat.
    Vg68,
}

impl Grade {
    /// New oil of it, of viscosity index 100: its viscosity at 100 °C by ISO 2909.
    #[must_use]
    pub fn oil(self) -> Oil {
        let (cold, hot) = match self {
            Self::Vg22 => (22.0, 4.3),
            Self::Vg32 => (32.0, 5.4),
            Self::Vg46 => (46.0, 6.8),
            Self::Vg68 => (68.0, 8.7),
        };
        let nu = |v: f64| SquareMetersPerSecond::new(1e-6 * v);
        Oil::hydraulic(nu(cold), nu(hot))
    }
}

/// The oil in a circuit, its heat and its age.
pub struct HydraulicOil {
    /// The oil and its age.
    pub oil: Oil,
    /// The heat network of the oil and its tank, for the panels round it.
    pub heat: Network<f64>,
    node: Node,
    lump: Handle<HeatCapacity>,
    lost: Handle<HeatSource>,
    still: Option<Handle<Convection>>,
    cooler: Option<(Cooler, Handle<Convection>)>,
    /// The share of its cooler's core that is blocked.
    blocked: f64,
    /// The circuit's work since its heat was last reckoned, J, and how long that is, s.
    owed: (f64, f64),
}

impl HydraulicOil {
    /// New oil at `start`, in a tank that nothing cools but its cooler, if any.
    #[must_use]
    pub fn new(spec: &HydraulicOilSpec, start: Kelvin) -> Self {
        let mut heat = Network::<f64>::default();
        let node = heat.node(Domain::Thermal);
        let capacity = DENSITY * HEAT * spec.volume.value() + spec.iron.value();
        let lump = heat.add(HeatCapacity::new(node, JoulesPerKelvin::new(capacity), start));
        let lost = heat.add(HeatSource::new(node));
        let cooler = spec.cooler.map(|c| (c, heat.add(Convection::new(node, WattsPerKelvin::new(0.0), start))));
        let (still, blocked, owed) = (None, 0.0, (0.0, 0.0));
        Self { oil: spec.grade, heat, node, lump, lost, still, cooler, blocked, owed }
    }

    /// The oil's node on its heat network.
    #[must_use]
    pub const fn node(&self) -> Node {
        self.node
    }

    /// Its temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        self.heat.get(self.lump).map_or(Kelvin::STANDARD_AMBIENT, HeatCapacity::temperature)
    }

    /// Stands its tank in the shade, giving `walls` to air at `air` a kelvin.
    pub fn stand(&mut self, walls: WattsPerKelvin, air: Kelvin) {
        let node = self.node;
        let still = *self.still.get_or_insert_with(|| self.heat.add(Convection::new(node, walls, air)));
        if let Some(s) = self.heat.get_mut(still) {
            s.ua = walls;
            s.set_air(air);
        }
    }

    /// Its machine stands: its circuit loses nothing more into it, what that lost since its heat was last reckoned aside, and its cooler's fan is off.
    pub fn rest(&mut self) {
        self.owed = (0.0, 0.0);
        if let Some(s) = self.heat.get_mut(self.lost) {
            s.power = kn_units::Watts::new(0.0);
        }
        if let Some((_, handle)) = self.cooler
            && let Some(c) = self.heat.get_mut(handle)
        {
            c.ua = WattsPerKelvin::new(0.0);
        }
    }

    /// Blocks `share` of its cooler's core with dust and chaff.
    pub fn block(&mut self, share: f64) {
        self.blocked = share.clamp(0.0, 1.0);
    }

    /// Its viscosity, in that its circuit's parts are rated on.
    #[must_use]
    pub fn thickness(&self) -> f64 {
        self.oil.viscosity(self.temperature()).value() / RATED_ON
    }

    /// After `circuit`'s commit of `dt`, with air at `air` at the cooler: what the circuit lost warms the oil, and the oil's viscosity goes back to the
    /// circuit. Says whether the heat's solve settled.
    pub fn step(&mut self, circuit: &mut Network<f64>, air: Kelvin, dt: Seconds) -> bool {
        self.owed.0 += circuit.take_worked();
        self.owed.1 += dt.value();
        if self.owed.1 < STEP {
            return true;
        }
        let (work, time) = core::mem::take(&mut self.owed);
        let dt = Seconds::new(time);
        if let Some(s) = self.heat.get_mut(self.lost) {
            s.power = kn_units::Watts::new(work / time);
        }
        let at = self.temperature();
        if let Some((cooler, handle)) = self.cooler
            && let Some(c) = self.heat.get_mut(handle)
        {
            let open = det::clamp((at.value() - cooler.opens.value()) / OPENS, 0.0, 1.0);
            c.ua = WattsPerKelvin::new(open * (1.0 - self.blocked) * cooler.core.value());
            c.set_air(air);
        }
        let settled = self.heat.step(dt).is_ok_and(|r| r.converged);
        self.oil.run(dt, self.temperature(), SHEARING);
        circuit.set_viscosity(self.thickness());
        settled
    }

    /// Its save: the oil, its heat and what is owed to it. The circuit's own save has how thick its parts take the oil to be.
    ///
    /// # Errors
    ///
    /// If one of its numbers cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(&(self.oil, self.blocked, self.owed, self.heat.save()?))
    }

    /// Reads [`HydraulicOil::save`]'s bytes into one built the same way.
    ///
    /// # Errors
    ///
    /// If `bytes` is not the save of one like it.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        let (oil, blocked, owed, heat): (Oil, f64, (f64, f64), Vec<u8>) = kn_save::from_bytes(bytes)?;
        self.heat.load(&heat)?;
        (self.oil, self.blocked, self.owed) = (oil, blocked, owed);
        Ok(())
    }

    /// Gives `circuit` the oil as thick as it now is, ahead of its first step.
    pub fn fill(&self, circuit: &mut Network<f64>) {
        circuit.set_viscosity(self.thickness());
    }
}

#[cfg(test)]
mod tests {
    use kn_net_core::{PortMotion, Settings};
    use kn_net_fluid::{Pump, Relief};
    use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, Pascals, Radians, RadiansPerSecond};

    use super::*;

    fn celsius(v: f64) -> Kelvin {
        Kelvin::from_celsius(v).unwrap()
    }

    /// VG 46 from its grade alone: 46 mm²/s at 40 °C by its name, some 30 at 50 °C, which the circuits are rated on, and in the makers' charts
    /// 2,000 to 3,000 at −15 °C, past the 1,000 to 1,600 they let a gear pump start on.
    #[test]
    fn cold_oil_is_a_hundred_times_as_thick() {
        let spec = HydraulicOilSpec::vg46(CubicMeters::new(0.04), None);
        let at = |t: f64| HydraulicOil::new(&spec, celsius(t)).thickness();
        println!("{:?}", [-15.0, 0.0, 20.0, 50.0, 90.0].map(at));
        assert!((at(50.0) - 1.0).abs() < 0.05 && (65.0..110.0).contains(&at(-15.0)) && at(90.0) < 0.35);
    }

    /// A pump blowing over a relief valve: all its shaft's work, and no more, is in the oil. 40 L and its iron at 200 bar and 0.3 L/s warm by
    /// `P t / C`, 6.3 kW over 98 kJ/K, 3.9 K a minute; and with a cooler settle where that carries it.
    #[test]
    fn a_relief_valve_blowing_warms_it() {
        let make = |cooler| {
            let mut net = Network::<f64>::new(Settings::default());
            let line = net.node(Domain::Hydraulic);
            let bar = Pascals::from_bar;
            let d = CubicMetersPerRadian::new(2e-6);
            let pump = net.add(Pump::new(Node::REFERENCE, line, d, 0.95, 0.0, bar(200.0), 150.0));
            net.add(Relief::new(line, Node::REFERENCE, bar(200.0), CubicMetersPerSecond::new(3e-4)));
            let spec = HydraulicOilSpec::vg46(CubicMeters::new(0.04), cooler);
            (net, pump, HydraulicOil::new(&spec, celsius(50.0)))
        };
        let run = |cooler, minutes: u32| {
            let (mut net, pump, mut oil) = make(cooler);
            let dt = Seconds::new(1.0 / 60.0);
            let turning = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(150.0) };
            let mut put = 0.0;
            for _ in 0..3_600 * minutes {
                net.set_motion(pump, turning);
                net.solve(dt).unwrap();
                net.commit();
                put += net.get(pump).unwrap().torque().value() * 150.0 * dt.value();
                assert!(oil.step(&mut net, celsius(20.0), dt));
            }
            (oil.temperature().value() - celsius(50.0).value(), put)
        };
        let (rise, put) = run(None, 2);
        let capacity = 1.5 * DENSITY * HEAT * 0.04;
        println!("{rise:.2} K for {put:.0} J: {:.2}", put / capacity);
        assert!((rise - put / capacity).abs() < 0.02 * rise && (7.0..9.0).contains(&rise));
        let cooler = Cooler { core: WattsPerKelvin::new(200.0), opens: celsius(45.0) };
        let (rise, put) = run(Some(cooler), 60);
        let settles = 20.0 + put / 3_600.0 / 200.0 - 50.0;
        println!("settles {rise:.2} K over 50 °C, {settles:.2}");
        assert!((rise - settles).abs() < 1.0);
    }
}
