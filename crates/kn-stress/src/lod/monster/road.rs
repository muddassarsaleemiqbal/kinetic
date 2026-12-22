//! The road train on its road: the tractor that draws it, its driver, and where it is, the same at every tier
//! (`docs/design/lod-systems.md` §3). Far away the statistical vehicle is all there is of the train. Near, the train's
//! bodies move by the forces its tractor and its rolling give it, and the statistical vehicle, stepped from the speed
//! they really have, decides those forces and burns the fuel for them, so nothing about the driving changes with the
//! tier but who moves.

use kn_couple_lod::{EngineSweep, engine_map};
use kn_lod_systems::{
    Against, Archetype, Breach, Drive, Driver, EngineMap, Limits, Puff, Ring, Rubbed, StatAgent, StatWorld, Stranded,
};
use kn_units::{
    Amps, Coulombs, CubicMeters, JoulesPerKelvin, JoulesPerKilogram, Kelvin, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Radians,
    RadiansPerSecond, Seconds, SquareMeters, Volts, WattsPerKelvin,
};

use crate::machines::specs::four_five;
use crate::scenes::vehicle::train::{Tow, WHEEL};

/// The road, m round, flat.
pub(super) const ROAD: f64 = 64_000.0;
/// The speed the train is driven at, m/s, and how hard its driver brakes to a stop, m/s².
const CRUISE: f64 = 5.0;
const BRAKE: f64 = 0.3;
/// The tractor's engines: this many of M1's 4.5 L four on one shaft.
const ENGINES: f64 = 8.0;
/// Standard gravity, m/s² (ISO 80000-3), and the air's density, kg/m³.
const G: f64 = 9.806_65;
const AIR: f64 = 1.2;
/// A steel wheel's rolling resistance on concrete, a share of its load (0.004 to 0.006: Hibbeler, *Engineering
/// Mechanics: Statics*, section 8.8), and the train's drag area, m² (a flat deck 1 m up, C_D A).
const ROLLING: f64 = 0.005;
const DRAG: f64 = 8.0;
/// Master ticks in a step of the driver, and a tick's length, s.
const DRIVEN: u64 = 24;
const TICK: f64 = 1.0 / 240.0;

/// `d` metres along the road the short way round, in `[-ROAD / 2, ROAD / 2)`.
pub(super) fn ahead(d: f64) -> f64 {
    d - ROAD * libm::floor(d / ROAD + 0.5)
}

/// `n` ticks as a float.
pub(super) fn ticks(n: u64) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// What its driver is told.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(super) enum Order {
    /// To drive on.
    #[default]
    Go,
    /// To stop, and stand.
    Stop,
}

/// The train on its road.
pub(super) struct Road {
    world: StatWorld,
    mass: f64,
    /// The mass it moves with, its wheels' turning included, kg.
    moved: f64,
    driver: Driver,
    pub(super) order: Order,
    /// Its phase in the driver's step.
    phase: u64,
}

/// [`ENGINES`] of `one` on one shaft.
fn ganged(one: &EngineMap, speeds: &[f64], loads: u32) -> Option<EngineMap> {
    let speeds: Vec<RadiansPerSecond> = speeds.iter().map(|&w| RadiansPerSecond::new(w)).collect();
    let most: Vec<NewtonMeters> = speeds.iter().map(|&w| NewtonMeters::new(ENGINES * one.most(w).value())).collect();
    let mut fuel = Vec::new();
    for &w in &speeds {
        for j in 0..loads {
            let torque = one.most(w).value() * f64::from(j) / f64::from(loads - 1);
            fuel.push(KilogramsPerSecond::new(ENGINES * one.fuel(w, NewtonMeters::new(torque)).value()));
        }
    }
    EngineMap::new(&speeds, &most, usize::try_from(loads).ok()?, &fuel)
}

/// The tractor's engine map, swept from its engine's own model (a few hundred milliseconds, at load).
fn engine() -> Option<EngineMap> {
    let speeds = [90.0, 130.0, 170.0, 210.0];
    let sweep = EngineSweep {
        speeds: (RadiansPerSecond::new(90.0), RadiansPerSecond::new(210.0)),
        at: 4,
        racks: 4,
        loads: 4,
        hold: (0.6, 0.3),
    };
    ganged(&engine_map(&four_five(None)?, &sweep)?, &speeds, 4)
}

impl Road {
    /// Vehicle `id`'s train of `mass` kg, `wheels` kg of it its wheels' rims, `at` metres along the road at its cruise.
    pub(super) fn new(id: u32, (mass, wheels): (f64, f64), at: f64) -> Option<Self> {
        let driver = Driver {
            desired: MetersPerSecond::new(CRUISE),
            headway: Seconds::new(2.0),
            standstill: Meters::new(5.0),
            accel: MetersPerSecondSquared::new(0.15),
            brake: MetersPerSecondSquared::new(BRAKE),
        };
        let rim = WHEEL.0 - 0.05;
        let inertia = wheels * rim * rim;
        let kind = Archetype {
            tank: None,
            against: Against::Road,
            drive: Drive::Gears,
            mass: Kilograms::new(mass),
            wheels: KilogramMetersSquared::new(inertia),
            flywheel: KilogramMetersSquared::new(ENGINES),
            rolling: ROLLING,
            slip: None,
            drag_area: SquareMeters::new(DRAG),
            radius: Meters::new(WHEEL.0),
            gears: vec![60.0, 40.0, 27.0, 18.0],
            efficiency: 0.92,
            engine: engine()?,
            smoke: None,
            braking: MetersPerSecondSquared::new(1.0),
            length: Meters::new(540.0),
            heat_value: JoulesPerKilogram::new(42.8e6),
            charging: Amps::new(200.0),
            alternator: 0.6,
            bus: Volts::new(28.0),
            drawn: Amps::new(40.0),
            capacity: Coulombs::from_amp_hours(400.0),
            heating: JoulesPerKelvin::new(1.2e6),
            to_coolant: 0.3,
            cooling: (WattsPerKelvin::new(400.0), WattsPerKelvin::new(12_000.0)),
            thermostat: Kelvin::new(358.15)?,
            limits: Limits::default(),
            driver,
        };
        let flat = [Meters::new(0.0); 2];
        let ring = Ring::new(Meters::new(ROAD / 2.0), &flat)?;
        let air = KilogramsPerCubicMeter::new(AIR);
        let mut world = StatWorld::new(ring, vec![kind], air, Kelvin::new(293.15)?);
        world.add(StatAgent {
            id,
            archetype: 0,
            lane: 0,
            at: Meters::new(at),
            speed: MetersPerSecond::new(CRUISE),
            fuel: Kilograms::new(2_000.0),
            charge: Coulombs::from_amp_hours(380.0),
            engine: Kelvin::new(350.0)?,
            odometer: Meters::new(0.0),
            hours: Seconds::new(0.0),
            rubbed: Rubbed::default(),
            puff: Puff::default(),
            wheel: Radians::new(0.0),
            gear: 0,
            stranded: Stranded::No,
            breach: Breach::default(),
            flooded: CubicMeters::new(0.0),
            last: 0,
        })?;
        let moved = mass + inertia / (WHEEL.0 * WHEEL.0);
        Some(Self { world, mass, moved, driver, order: Order::Go, phase: u64::from(id) % DRIVEN })
    }

    /// The vehicle's state as of its last step.
    pub(super) fn agent(&self) -> Option<StatAgent> {
        self.world.agents().first().copied()
    }

    /// Puts its state back.
    pub(super) fn put(&mut self, agent: StatAgent) -> bool {
        self.world.put(0, agent)
    }

    /// Where it is, m, and how fast it goes, m/s, at tick `now`: carried on from its last step at its speed.
    pub(super) fn place(&self, now: u64) -> (f64, f64) {
        self.agent().map_or((0.0, 0.0), |a| {
            let run = a.speed.value() * ticks(now.saturating_sub(a.last)) * TICK;
            (a.at.value() + run, a.speed.value())
        })
    }

    /// Whether its driver steps at tick `now`.
    pub(super) const fn due(&self, now: u64) -> bool {
        now % DRIVEN == self.phase
    }

    /// The driver as its orders have it, at speed `v`: braking to a stop is asking for `v / (1 + b / a)^¼`, whose law
    /// answers with the deceleration `b` ([`Driver::wants`]), the last of it no harder than stops it in a step; and
    /// standing is asking for nothing.
    fn ordered(&self, v: f64) -> Driver {
        if self.order == Order::Go {
            return self.driver;
        }
        if v < 1e-3 {
            return Driver { accel: MetersPerSecondSquared::new(0.0), ..self.driver };
        }
        let b = BRAKE.min(v / (ticks(DRIVEN) * TICK));
        let share = kn_math::det::sqrt(kn_math::det::sqrt(1.0 + b / self.driver.accel.value()));
        Driver { desired: MetersPerSecond::new((v / share).max(1e-3)), ..self.driver }
    }

    /// The driver's step at tick `now`, for a train nobody is near.
    pub(super) fn drive_far(&mut self, now: u64) {
        let v = self.agent().map_or(0.0, |a| a.speed.value());
        self.world.set_driver(0, self.ordered(v));
        self.world.tick(now);
    }

    /// The driver's step at tick `now` for a train whose bodies are at `at` going `v`: what moves them until the next.
    pub(super) fn drive_near(&mut self, now: u64, (at, v): (f64, f64)) -> Tow {
        let Some(a) = self.agent() else { return Tow::default() };
        // Stood still to within what its bodies' solve leaves of a stop.
        let v = if self.order == Order::Stop && v.abs() < 1e-3 { 0.0 } else { v.max(0.0) };
        self.put(StatAgent { at: Meters::new(at), speed: MetersPerSecond::new(v), ..a });
        self.drive_far(now);
        let after = self.agent().map_or(v, |b| b.speed.value());
        // Where the statistical step went, put back: the bodies go there on their own.
        if let Some(b) = self.agent() {
            self.put(StatAgent { at: Meters::new(at), ..b });
        }
        let h = ticks(now.saturating_sub(a.last).max(1)) * TICK;
        let force = self.moved * (after - v) / h;
        let resist = if v > 0.0 { self.mass * G * ROLLING + 0.5 * AIR * DRAG * v * v } else { 0.0 };
        let lead = (force + resist).max(0.0);
        Tow { lead, each: (force - lead) / self.mass }
    }
}
