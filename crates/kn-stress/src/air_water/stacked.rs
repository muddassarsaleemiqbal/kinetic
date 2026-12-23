//! The wind tunnel's radiator (bench 1, `docs/decisions.md` §1189): two cores one behind the other in one path of air ([`CoolingPath`]), an air conditioner's
//! condenser ahead of the engine's radiator, as nearly every car has them, a fan on a viscous clutch behind both. What the condenser gives the air the radiator gets
//! as warmer air, so an engine working hard runs hotter with the cooler on.

use kn_aero_duct::{Duct, Fan, ViscousClutch};
use kn_couple_air_water::CoolingPath;
use kn_math::{DVec3, det};
use kn_net_core::{Domain, Handle, Network};
use kn_net_heat::{CrossFlowExchanger, HeatCapacity, HeatSource, Transport};
use kn_units::{
    JoulesPerKelvin, JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, Meters,
    NewtonMeterSecondsPerRadian, RadiansPerSecond, Seconds, SquareMeters, Watts, WattsPerKelvin,
};

use super::cooling::AMBIENT;

/// The fan's polar moment, kg·m², and its pulley, rad/s.
const FAN: (f64, f64) = (0.08, 230.0);
/// Air's specific heat and the coolant's, J/(kg·K).
const HEAT: (f64, f64) = (1_005.0, 3_550.0);
/// The radiator and the condenser: what their core gives, W/K, what flows round through them, kg/s, and what they hold, J/K.
/// The refrigerant boils off and condenses at one temperature, so its flow stands for a much larger one than it is.
const CORES: [(f64, f64, f64); 2] = [(1_800.0, 1.4, 5e4), (900.0, 10.0, 3e3)];

/// Both cores with what flows through them, and the fan.
pub(super) struct Stacked {
    net: Network<f64>,
    path: CoolingPath,
    clutch: ViscousClutch,
    /// What each core cools, and what heats that: the engine's coolant, then the refrigerant.
    loops: [(Handle<HeatCapacity>, Handle<HeatSource>); 2],
    /// The fan's speed, rad/s.
    pub(super) fan_speed: f64,
}

/// What it does: how warm the coolant and the refrigerant are, K, how warm the air is that the radiator gets, K, and the heat each core gives, W.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cores {
    pub(super) warm: [f64; 2],
    pub(super) air: f64,
    pub(super) given: [f64; 2],
}

impl Stacked {
    /// The coolant at `coolant` K, the air conditioner cold.
    pub(super) fn new(coolant: f64) -> Option<Self> {
        let (start, outside) = (Kelvin::new(coolant)?, Kelvin::new(AMBIENT)?);
        let mut net = Network::<f64>::default();
        let [(ra, radiator), (rb, condenser)] = [(start, 0), (outside, 1)].map(|(warm, i)| {
            let (gives, flow, holds) = CORES.get(i).copied().unwrap_or_default();
            let (heat, flow) = (JoulesPerKilogramKelvin::new(HEAT.1), KilogramsPerSecond::new(flow));
            let (tank, outlet) = (net.node(Domain::Thermal), net.node(Domain::Thermal));
            let held = net.add(HeatCapacity::new(tank, JoulesPerKelvin::new(holds), warm));
            net.add(HeatCapacity::new(outlet, JoulesPerKelvin::new(500.0), warm));
            let source = net.add(HeatSource::new(tank));
            let air = JoulesPerKilogramKelvin::new(HEAT.0);
            let mut core = CrossFlowExchanger::new(tank, outlet, WattsPerKelvin::new(gives), heat, air);
            core.liquid_flow = flow;
            let core = net.add(core);
            let mut back = Transport::new(outlet, tank, heat);
            back.mass_flow = flow;
            net.add(back);
            ((held, source), core)
        });
        let duct = Duct { area: SquareMeters::new(0.35), losses: 20.0, ram: 0.6, through: -DVec3::X, shutter: 1.0 };
        let fan =
            Fan { diameter: Meters::new(0.55), shutoff: 0.017, free_delivery: 0.06, efficiency: 0.6, windage: 0.002 };
        let clutch = ViscousClutch {
            cold: NewtonMeterSecondsPerRadian::new(0.02),
            ratio: 15.0,
            engage: Kelvin::new(320.0)?,
            locked: Kelvin::new(340.0)?,
        };
        let path = CoolingPath { duct, fan: Some(fan), cores: vec![condenser, radiator] };
        Some(Self { net, path, clutch, loops: [ra, rb], fan_speed: 0.0 })
    }

    /// `dt` s in a wind of `wind` m/s and `density`, the engine and the compressor giving `heats` W.
    pub(super) fn step(&mut self, (wind, density): (f64, KilogramsPerCubicMeter), heats: [f64; 2], dt: f64) {
        for (&(_, source), heat) in self.loops.iter().zip(heats) {
            if let Some(s) = self.net.get_mut(source) {
                s.power = Watts::new(heat);
            }
        }
        let outside = Kelvin::new(AMBIENT).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let speed = RadiansPerSecond::new(self.fan_speed);
        let point = self.path.feed(&mut self.net, density, -DVec3::X * wind, speed, outside);
        // The bimetal reads the air leaving the last core.
        let leaves = self.path.cores.last().and_then(|&c| self.net.get(c)).map_or(outside, CrossFlowExchanger::air_out);
        let grip = self.clutch.damping(leaves).value();
        // The clutch's drag taken at the step's end, which holds whatever the step.
        let (moment, pulley) = FAN;
        let turned = self.fan_speed + dt * (grip * pulley - point.torque.value()) / moment;
        self.fan_speed = det::max(turned / (1.0 + dt * grip / moment), 0.0);
        let _ = self.net.step(Seconds::new(dt));
    }

    /// What it does.
    pub(super) fn cores(&self) -> Cores {
        let warm = self.loops.map(|(held, _)| self.net.get(held).map_or(AMBIENT, |h| h.temperature().value()));
        let mut given = [0.0; 2];
        let mut air = AMBIENT;
        // Upstream first in the path, the radiator first here.
        for (&core, out) in self.path.cores.iter().zip(given.iter_mut().rev()) {
            if let Some(c) = self.net.get(core) {
                (*out, air) = (c.heat().value(), c.air_in.value());
            }
        }
        Cores { warm, air, given }
    }
}
