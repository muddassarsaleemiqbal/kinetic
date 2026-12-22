//! A statistical vehicle's compiled description (`lod-systems.md` §3.1, `StatAgentState`'s archetype): the real
//! vehicle's mass, inertias, tyres' rolling resistance, drag area, gears and engine map, as the coupling layer compiles
//! them from what was built. Nothing here is typed in for a class of vehicle.

use kn_units::{
    Amps, Coulombs, JoulesPerKelvin, JoulesPerKilogram, Kelvin, KilogramMetersSquared, Kilograms, Meters,
    MetersPerSecondSquared, SquareMeters, Volts, WattsPerKelvin,
};

use super::{Against, Drive, Driver, EngineMap};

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
    /// Its drag coefficient times frontal area, from its built shape.
    pub drag_area: SquareMeters,
    /// Its driven wheels' rolling radius.
    pub radius: Meters,
    /// Its overall ratios, engine to wheel, lowest gear first, where it drives through gears.
    pub gears: Vec<f64>,
    /// Its driveline's mechanical efficiency.
    pub efficiency: f64,
    /// Its engine's map.
    pub engine: EngineMap,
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
    /// Its driver.
    pub driver: Driver,
}

impl Archetype {
    /// Its mass with `fuel` aboard, kg.
    pub(super) fn weighs(&self, fuel: Kilograms) -> f64 {
        self.mass.value() - self.tank.map_or(0.0, |full| full.value() - fuel.value())
    }
}
