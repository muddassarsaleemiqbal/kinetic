//! A transmission's oil, which every part of it heats, and the clutch that locks a loader's converter up.
//!
//! The figures are estimates of a 10 t loader's, from makers' specification sheets and lubricants' data sheets: 45 L of
//! an SAE 10W transmission oil (38 and 6.1 cSt) with 100 kg of iron, a cooler that settles a third of the engine's
//! power 75 K over the air, clutches fed at 14 bar, and a warning light at 120 °C. A 100 kW tractor's box and rear axle share 60 L
//! (`machines-drivetrain.md` §4.4) and 150 kg of iron.

use core::f64::consts::PI;

use kn_couple_machines::{GearOil, GearOilSpec};
use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::converter::{Converter, LockUp, LockUpSpec};
use kn_drivetrain::gearbox::Powershift;
use kn_drivetrain::{Handle, Part, Shaft};
use kn_units::{
    Joules, JoulesPerKelvin, Kelvin, KilogramMetersSquared, Meters, Newtons, PascalSeconds, Pascals, RadiansPerSecond,
    Seconds, SquareMeters, SquareMetersPerSecond, WattsPerKelvin,
};
use kn_wear::Oil;

use crate::machines::stand::Stand;

/// The air round the cooler, and the oil as it starts, warm from work, °C.
const AIR: f64 = 25.0;
const WARM: f64 = 80.0;
/// The cooler, W/K, and what the case alone gives the air, its core blocked with chaff.
const COOLER: f64 = 430.0;
const CASE: f64 = 25.0;
/// Its oil and its iron, kg: a loader's 45 L, and a tractor's 60 L.
const LOADERS: (f64, f64) = (39.0, 100.0);
const TRACTORS: (f64, f64) = (52.0, 150.0);
/// The clutches' pressure, bar.
const PRESSURE: f64 = 14.0;

/// What the transmission shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TransmissionReading {
    /// The share of the engine's speed that comes out of its converter, or of a tractor's shuttle pack.
    pub ratio: f64,
    /// Whether it has a converter that locks up.
    pub converter: bool,
    /// Whether the lock-up clutch is let work, whether its valve shuts it, and whether its plates hold.
    pub allowed: bool,
    /// The valve.
    pub shut: bool,
    /// The plates.
    pub holding: bool,
    /// The heat its parts put into the oil over the last tenth of a second, W.
    pub heat: f64,
    /// The oil's temperature, °C, and the pressure its pump holds, bar.
    pub celsius: f64,
    /// The pressure.
    pub bar: f64,
    /// The share of the oil's life gone.
    pub aged: f64,
    /// Whether its warning light is on.
    pub hot: bool,
    /// Whether its cooler is blocked.
    pub blocked: bool,
}

/// The clutch that locks the converter up, and the oil.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Transmission {
    lock: Option<(Handle<LockUp>, Handle<Converter>)>,
    gearbox: Handle<Powershift>,
    pump: Shaft,
    turbine: Shaft,
    oil: GearOil,
    allowed: bool,
    blocked: bool,
    made: f64,
    heat: f64,
}

/// The clutch: 820 N·m at 14 bar, shut past the converter's coupling point from 1,200 rpm, open under 1,000.
fn lock_spec() -> LockUpSpec {
    let plates = ClutchSpec {
        faces: 2.0,
        outer: Meters::new(0.14),
        inner: Meters::new(0.11),
        friction: Stribeck::flat(0.12),
        runaway: KilogramMetersSquared::new(0.0),
    };
    LockUpSpec {
        clutch: WetSpec {
            plates,
            piston: SquareMeters::new(0.02),
            spring: Newtons::new(600.0),
            oil: PascalSeconds::new(0.01),
            gap: Meters::new(5e-4),
        },
        ratio: 0.85,
        shuts: RadiansPerSecond::new(1200.0 * PI / 30.0),
        opens: RadiansPerSecond::new(1000.0 * PI / 30.0),
        pressure: Pascals::from_bar(PRESSURE),
        fill: Seconds::new(0.3),
    }
}

/// The oil: `oil` kg of it at 2.0 kJ/(kg·K), and `iron` kg at 0.46.
fn oil_spec(rated: f64, (oil, iron): (f64, f64)) -> Option<GearOilSpec> {
    let nu = SquareMetersPerSecond::new;
    Some(GearOilSpec {
        oil: Oil::hydraulic(nu(38e-6), nu(6.1e-6)),
        capacity: JoulesPerKelvin::new(oil * 2000.0 + iron * 460.0),
        cooler: WattsPerKelvin::new(COOLER),
        relief: Pascals::from_bar(PRESSURE),
        rated: RadiansPerSecond::new(rated),
        thinnest: nu(2.5e-6),
        warns: Kelvin::from_celsius(120.0)?,
    })
}

impl Transmission {
    /// The transmission round `gearbox` and a loader's `converter` (from `pump` to `turbine`), on an engine rated at `rated` rad/s.
    pub(super) fn new(
        stand: &mut Stand,
        [pump, turbine]: [Shaft; 2],
        (converter, gearbox): (Option<Handle<Converter>>, Handle<Powershift>),
        rated: f64,
    ) -> Option<Self> {
        let lock = converter.map(|c| {
            let lock = LockUp::new(&mut stand.line, pump, turbine, lock_spec());
            (stand.line.add(lock), c)
        });
        let oil = oil_spec(rated, if lock.is_some() { LOADERS } else { TRACTORS })?;
        let oil = GearOil::new(oil, Kelvin::from_celsius(WARM)?);
        Some(Self { lock, gearbox, pump, turbine, oil, allowed: true, blocked: false, made: 0.0, heat: 0.0 })
    }

    /// Lets the lock-up clutch work or holds it open, and says which. `None` without one.
    pub(super) fn switch(&mut self) -> Option<bool> {
        self.lock?;
        self.allowed = !self.allowed;
        Some(self.allowed)
    }

    /// Blocks the oil's cooler or clears it, and says which.
    pub(super) const fn block(&mut self) -> bool {
        self.blocked = !self.blocked;
        self.oil.set_cooler(WattsPerKelvin::new(if self.blocked { CASE } else { COOLER }));
        self.blocked
    }

    /// Sets its oil's temperature, °C.
    pub(super) fn warm(&mut self, celsius: f64) {
        if let Some(t) = Kelvin::from_celsius(celsius) {
            self.oil.set_temperature(t);
        }
    }

    /// The torque its lock-up clutch carries past the converter, N·m.
    pub(super) fn carried(&self, stand: &Stand) -> f64 {
        self.lock.and_then(|l| stand.line.get(l.0)).map_or(0.0, |l| l.clutch().torque().value().abs())
    }

    /// Before the stand's step: the last one's heat into the oil, and the oil's pressure to the box's packs and
    /// to the clutch's valve.
    pub(super) fn drive(&mut self, stand: &mut Stand, dt: f64) {
        let locks = self.lock.map_or(0.0, |(lock, converter)| {
            stand.line.get(converter).map_or(0.0, Part::heat) + stand.line.get(lock).map_or(0.0, Part::heat)
        });
        let made = locks + stand.line.get(self.gearbox).map_or(0.0, Part::heat);
        self.heat += ((made - self.made) / dt - self.heat) * dt / (0.1 + dt);
        self.made = made;
        if let Some(air) = Kelvin::from_celsius(AIR) {
            self.oil.step(Joules::new(made), air, Seconds::new(dt));
        }
        let supply = self.oil.pressure(RadiansPerSecond::new(stand.motion(self.pump).1));
        let viscosity = self.oil.viscosity();
        if let Some(b) = stand.line.get_mut(self.gearbox) {
            b.set_oil(supply, viscosity);
        }
        let shifting = stand.line.get(self.gearbox).is_some_and(Powershift::shifting);
        if let Some(l) = self.lock.and_then(|l| stand.line.get_mut(l.0)) {
            l.set_supply(supply);
            l.allow(self.allowed && !shifting);
        }
    }

    /// What it shows.
    pub(super) fn read(&self, stand: &Stand) -> TransmissionReading {
        let (p, t) = (stand.motion(self.pump).1, stand.motion(self.turbine).1);
        let lock = self.lock.and_then(|l| stand.line.get(l.0));
        TransmissionReading {
            ratio: if p.abs() > 1.0 { t / p } else { 0.0 },
            converter: self.lock.is_some(),
            allowed: self.allowed,
            shut: lock.is_some_and(LockUp::shut),
            holding: lock.is_some_and(LockUp::holding),
            heat: self.heat,
            celsius: self.oil.temperature().to_celsius(),
            bar: self.oil.pressure(RadiansPerSecond::new(p)).value() / 1e5,
            aged: self.oil.oil().oxidation(),
            hot: self.oil.hot(),
            blocked: self.blocked,
        }
    }
}
