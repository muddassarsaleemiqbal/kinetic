//! A statistical vehicle's compiled description (`lod-systems.md` §3.1, `StatAgentState`'s archetype): the real
//! vehicle's mass, inertias, tyres' rolling resistance, drag area, gears and engine map, as the coupling layer compiles
//! them from what was built. Nothing here is typed in for a class of vehicle.

use kn_units::{
    Amps, Coulombs, Kelvin, KilogramMetersSquared, Kilograms, Meters, MetersPerSecondSquared, Seconds, SquareMeters,
};

use super::{Driver, EngineMap};

/// What a statistical vehicle is.
#[derive(Clone, Debug, PartialEq)]
pub struct Archetype {
    /// Its whole mass, load and fuel included.
    pub mass: Kilograms,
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
    /// Its overall ratios, engine to wheel, lowest gear first.
    pub gears: Vec<f64>,
    /// Its driveline's mechanical efficiency.
    pub efficiency: f64,
    /// Its engine's map.
    pub engine: EngineMap,
    /// The most its brakes decelerate it.
    pub braking: MetersPerSecondSquared,
    /// Its length, bumper to bumper.
    pub length: Meters,
    /// Its alternator's output while the engine runs.
    pub charging: Amps,
    /// Its electrical load.
    pub drawn: Amps,
    /// Its battery's capacity.
    pub capacity: Coulombs,
    /// Its engine's running temperature.
    pub running_at: Kelvin,
    /// Its engine's warming and cooling time constant.
    pub warming: Seconds,
    /// Its driver.
    pub driver: Driver,
}
