//! What travels abroad: each kind's figures, its screw and hull compiled from the near models.

use kn_aero_rotor::{Axial, Blade, Twist};
use kn_aero_surface::Section;
use kn_couple_lod::{hull_drag, marine_screw, propeller};
use kn_hydro::{BSeries, Hull, Water};
use kn_lod_systems::{Against, Archetype, Drive, Driver, EngineMap, Limits};
use kn_units::{
    Amps, Coulombs, CubicMeters, JoulesPerKelvin, JoulesPerKilogram, Kelvin, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Newtons,
    PascalSeconds, Radians, RadiansPerSecond, Seconds, SquareMeters, Volts, WattsPerKelvin,
};

use crate::shared::traffic_kind;

/// A kind of vehicle abroad: which archetype it is, the speed it sets off at, m/s, and its tank, kg.
pub(super) struct Craft {
    pub(super) kind: u32,
    pub(super) speed: f64,
    pub(super) fuel: f64,
}

/// The kinds, by the archetype each is in [`kinds`].
pub(super) const PICKUP: Craft = Craft { kind: 0, speed: 22.0, fuel: 80.0 };
pub(super) const TRUCK: Craft = Craft { kind: 1, speed: 18.0, fuel: 400.0 };
pub(super) const TRAIN: Craft = Craft { kind: 2, speed: 18.0, fuel: 25e3 };
pub(super) const SHIP: Craft = Craft { kind: 3, speed: 6.5, fuel: 800e3 };
pub(super) const AIRCRAFT: Craft = Craft { kind: 4, speed: 53.0, fuel: 100.0 };

/// Diesel's lower heating value, J/kg.
const LHV: f64 = 42.8e6;

/// An engine giving `most` N·m between two speeds, rad/s, on a Willans line (Heywood, *Internal Combustion Engine
/// Fundamentals*, §15.6) of this indicated efficiency, its friction a twentieth of its most.
fn engine((low, high): (f64, f64), most: f64, indicated: f64) -> Option<EngineMap> {
    let flow = |w: f64, t: f64| KilogramsPerSecond::new(w * (t + 0.05 * most) / (indicated * LHV));
    let fuel = [flow(low, 0.0), flow(low, most), flow(high, 0.0), flow(high, most)];
    EngineMap::new(&[low, high].map(RadiansPerSecond::new), &[NewtonMeters::new(most); 2], 2, &fuel)
}

/// A driver wanting `speed` at these comfortable accelerations, `headway` s and `standstill` m behind the next.
fn driver(speed: f64, (accel, brake): (f64, f64), (headway, standstill): (f64, f64)) -> Driver {
    Driver {
        desired: MetersPerSecond::new(speed),
        headway: Seconds::new(headway),
        standstill: Meters::new(standstill),
        accel: MetersPerSecondSquared::new(accel),
        brake: MetersPerSecondSquared::new(brake),
    }
}

/// A vehicle of `mass` kg whose engine is `size` times a pickup's for its battery, its load, its heat and its cooling.
fn craft(
    mass: f64,
    size: f64,
    engine: EngineMap,
    driver: Driver,
    (against, drive): (Against, Drive),
) -> Option<Archetype> {
    Some(Archetype {
        mass: Kilograms::new(mass),
        tank: None,
        against,
        drive,
        wheels: KilogramMetersSquared::new(0.0),
        flywheel: KilogramMetersSquared::new(0.0),
        rolling: 0.0,
        slip: None,
        treads: None,
        drag_area: SquareMeters::new(0.0),
        radius: Meters::new(0.5),
        gears: Vec::new(),
        efficiency: 1.0,
        engine,
        smoke: None,
        braking: MetersPerSecondSquared::new(1.0),
        length: Meters::new(10.0),
        heat_value: JoulesPerKilogram::new(LHV),
        charging: Amps::new(60.0 * size),
        alternator: 0.55,
        bus: Volts::new(14.0),
        drawn: Amps::new(25.0 * size),
        capacity: Coulombs::from_amp_hours(70.0 * size.max(1.0)),
        heating: JoulesPerKelvin::new(120e3 * size),
        to_coolant: 0.3,
        cooling: (WattsPerKelvin::new(50.0 * size), WattsPerKelvin::new(1_500.0 * size)),
        thermostat: Kelvin::from_celsius(80.0)?,
        limits: Limits::default(),
        driver,
    })
}

/// A 5,000 t freight train of a hundred cars, 800 m long, behind two 3.3 MW diesel-electric locomotives on one lever: its
/// resistance by the modified Davis equation (AREMA, *Manual for Railway Engineering*, ch. 16) for 25 t axles, 0.000 664
/// of its weight and 1.118e-5 of it more for each m/s, with 2.54 m² of drag area a car; six axles of 21 t on each
/// locomotive gripping at a third of their weight.
fn train() -> Option<Archetype> {
    let notches = (0..8u32).map(|k| RadiansPerSecond::new(40.0 + 10.0 * f64::from(k))).collect();
    let ways = (Against::Track { rising: 1.118e-5 }, Drive::Motors { notches, grip: Newtons::new(800e3) });
    Some(Archetype {
        rolling: 0.000_664,
        drag_area: SquareMeters::new(254.0),
        efficiency: 0.85,
        length: Meters::new(800.0),
        ..craft(5e6, 30.0, engine((30.0, 110.0), 60e3, 0.45)?, driver(20.0, (0.1, 0.3), (0.0, 20.0)), ways)?
    })
}

/// A 20,000 t cargo ship of 150 m, at 7 m/s: its resistance by Holtrop & Mennen from its particulars, its plates'
/// roughness in it; a 5.5 m B-series screw straight on a slow engine; the wake and thrust deduction of a hull as full as
/// it is (Taylor's `w = 0.5 C_B − 0.05`, `t = 0.6 w`; Carlton, ch. 5 and 12); a twentieth of its mass of water along
/// with it.
fn ship() -> Option<Archetype> {
    let (length, beam, draft, block) = (150.0, 24.0, 8.0, 0.68);
    let volume = length * beam * draft * block;
    let hull = Hull {
        length: Meters::new(length),
        beam: Meters::new(beam),
        draft: Meters::new(draft),
        volume: CubicMeters::new(volume),
        wetted: SquareMeters::new(4_900.0),
        prismatic: 0.69,
        midship: 0.985,
        waterplane: 0.80,
        centre: 0.5,
        transom: SquareMeters::new(0.0),
    };
    let sea = Water {
        density: KilogramsPerCubicMeter::new(1_025.0),
        viscosity: PascalSeconds::new(1.22e-3),
        gravity: MetersPerSecondSquared::new(9.806_65),
    };
    let series = BSeries { diameter: Meters::new(5.5), pitch_ratio: 0.8, area_ratio: 0.55, blades: 4 };
    let mut screw = marine_screw(&series)?;
    screw.wake = 0.5 * block - 0.05;
    screw.deduction = 0.6 * screw.wake;
    let mass = 1_025.0 * volume;
    let against = Against::Water {
        hull: hull_drag(&hull, &sea, (MetersPerSecond::new(9.0), 36), 4e-4)?,
        carried: Kilograms::new(0.05 * mass),
    };
    let ways = (against, Drive::Screw(screw));
    Some(Archetype {
        efficiency: 0.98,
        length: Meters::new(length),
        braking: MetersPerSecondSquared::new(0.05),
        ..craft(mass, 30.0, engine((3.0, 13.0), 600e3, 0.5)?, driver(7.0, (0.02, 0.02), (120.0, 500.0)), ways)?
    })
}

/// A 1,100 kg light aircraft, 0.5 m² of drag area and wings of 11 m at 0.8 of an ellipse's efficiency, at 55 m/s through
/// air of `density`: its two-bladed propeller's 1.9 m by its blade elements at 2,500 rpm, straight on its engine, which draws
/// its own air and loses its power with height by Gagg and Ferrar's `1.132 σ − 0.132` (*SAE Journal* 34, 1934).
fn aircraft(density: KilogramsPerCubicMeter) -> Option<Archetype> {
    let blade = Blade {
        radius: Meters::new(0.95),
        chord: Meters::new(0.13),
        count: 2,
        root: 0.2,
        twist: Twist::Linear(Radians::new(-0.35)),
        section: Section::thin(0.008),
        slope: 1.0,
        induced: 1.0,
    };
    let flight = Axial {
        density,
        sound: MetersPerSecond::new(332.5),
        speed: RadiansPerSecond::new(2_500.0 * core::f64::consts::PI / 30.0),
        climb: MetersPerSecond::new(0.0),
        collective: Radians::new(0.384),
    };
    let against = Against::Air { span: SquareMeters::new(0.8 * 11.0 * 11.0), slowest: MetersPerSecond::new(32.0) };
    let ways = (against, Drive::Screw(propeller(&blade, &flight)?));
    let (sea, high, most) = (1.225, 0.9093, 450.0);
    let thin = [NewtonMeters::new(most * (1.132 * high / sea - 0.132)); 2];
    let densities = (KilogramsPerCubicMeter::new(sea), KilogramsPerCubicMeter::new(high));
    let engine = engine((60.0, 290.0), most, 0.32)?.breathing(densities, &thin)?;
    Some(Archetype {
        tank: Some(Kilograms::new(AIRCRAFT.fuel)),
        drag_area: SquareMeters::new(0.5),
        // Air rushes through its cowl: its engine at full power stays 60 K over it.
        cooling: (WattsPerKelvin::new(25.0), WattsPerKelvin::new(2_000.0)),
        ..craft(1_100.0, 0.5, engine, driver(55.0, (0.5, 0.3), (60.0, 1_000.0)), ways)?
    })
}

/// Every kind, the aircraft flying in air of `aloft`: a 2.5 t pickup, a 15 t truck, a freight train, a cargo ship and a
/// light aircraft.
pub(super) fn kinds(aloft: KilogramsPerCubicMeter) -> Option<Vec<Archetype>> {
    Some(vec![traffic_kind(false)?, traffic_kind(true)?, train()?, ship()?, aircraft(aloft)?])
}
