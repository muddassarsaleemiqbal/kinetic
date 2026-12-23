//! A statistical vehicle's compiled description (`lod-systems.md` §3.1, `StatAgentState`'s archetype): the real
//! vehicle's mass, inertias, tyres' rolling resistance, drag area, gears and engine map, as the coupling layer compiles
//! them from what was built. Nothing here is typed in for a class of vehicle.

use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerSecond, JoulesPerKelvin, JoulesPerKilogram, Kelvin,
    KilogramMetersSquared, Kilograms, Meters, MetersPerSecondSquared, Newtons, SquareMeters, Volts, WattsPerKelvin,
};

use super::{Against, Built, Drive, Driver, EngineMap, SmokeMap, StatAgent, Treads};

/// What a statistical vehicle is.
#[derive(Clone, Debug, PartialEq)]
pub struct Archetype {
    /// Its whole mass, load and fuel included.
    pub mass: Kilograms,
    /// The fuel that mass counts, for a vehicle whose burnt fuel is a weight worth following, an aircraft's: it is
    /// lighter by what it has burnt of it. `None` where its mass is taken as it is.
    pub tank: Option<Kilograms>,
    /// What holds it back beside `rolling` and `drag_area`.
    pub against: Against,
    /// How its engine drives it.
    pub drive: Drive,
    /// Its road wheels' polar inertia, all of them.
    pub wheels: KilogramMetersSquared,
    /// Its engine's rotating inertia, flywheel included.
    pub flywheel: KilogramMetersSquared,
    /// Its tyres' rolling-resistance coefficient.
    pub rolling: f64,
    /// Its tyres' stiffness against slip along the road, N a unit of it: the driven ones', and all of them. `None` on what
    /// has no treads to wear.
    pub slip: Option<[Newtons; 2]>,
    /// The wheels it stands on, for the soft ground it crosses. `None` on rails, water and air.
    pub treads: Option<Treads>,
    /// Its drag coefficient times frontal area, from its built shape; a ship's over the water. Read where `built` has no polar.
    pub drag_area: SquareMeters,
    /// Its shape's and its hull's own tables.
    pub built: Built,
    /// Its driven wheels' rolling radius.
    pub radius: Meters,
    /// Its overall ratios, engine to wheel, lowest gear first, where it drives through gears.
    pub gears: Vec<f64>,
    /// Its driveline's mechanical efficiency.
    pub efficiency: f64,
    /// Its engine's map.
    pub engine: EngineMap,
    /// Its engine's black smoke, over the same grid. `None` for one that makes none worth seeing.
    pub smoke: Option<SmokeMap>,
    /// The most its brakes decelerate it.
    pub braking: MetersPerSecondSquared,
    /// Its length, bumper to bumper.
    pub length: Meters,
    /// Its fuel's lower heating value.
    pub heat_value: JoulesPerKilogram,
    /// Its alternator's most output while the engine runs; its regulator gives no more than the load and what the
    /// battery takes.
    pub charging: Amps,
    /// Its alternator's efficiency, electrical out over shaft in.
    pub alternator: f64,
    /// Its electrical system's voltage while charging.
    pub bus: Volts,
    /// Its electrical load.
    pub drawn: Amps,
    /// Its battery's capacity.
    pub capacity: Coulombs,
    /// Its engine's and coolant's lumped heat capacity.
    pub heating: JoulesPerKelvin,
    /// The share of the fuel's heat that reaches the coolant.
    pub to_coolant: f64,
    /// What its cooling passes to the air per kelvin over ambient with the thermostat shut, and with the radiator
    /// fully open.
    pub cooling: (WattsPerKelvin, WattsPerKelvin),
    /// Where its thermostat opens.
    pub thermostat: Kelvin,
    /// What stops it for good.
    pub limits: Limits,
    /// Its driver.
    pub driver: Driver,
}

/// What stops a vehicle for good beside an empty tank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// Where its coolant boils and its driver stops it.
    pub boils: Kelvin,
    /// Whether its engine dies with its electrics: anything but a diesel with a mechanical pump.
    pub electric: bool,
    /// The water its hull can take in and still float.
    pub reserve: CubicMeters,
    /// What its pumps throw out while its engine runs.
    pub pumps: CubicMetersPerSecond,
}

impl Default for Limits {
    /// Half glycol under a 1 bar cap boils at about 129 °C (its 107 °C at one atmosphere, raised as water's is); no hull.
    fn default() -> Self {
        Self {
            boils: Kelvin::from_celsius(129.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
            electric: true,
            reserve: CubicMeters::new(f64::INFINITY),
            pumps: CubicMetersPerSecond::new(0.0),
        }
    }
}

/// Sea water's density, kg/m³.
const SEA: f64 = 1_025.0;

impl Archetype {
    /// Vehicle `a`'s mass with its fuel and the water in it, kg.
    pub(super) fn weighs(&self, a: &StatAgent) -> f64 {
        self.mass.value() - self.tank.map_or(0.0, |full| full.value() - a.fuel.value()) + SEA * a.flooded.value()
    }
}
