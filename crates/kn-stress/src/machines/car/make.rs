//! What the car is made of. Its engine is an estimate of a common 2.0 L four's; its boxes' ratios are those of common makes, their
//! packs, clutches, belt and inertias **estimates** of the class.

use core::f64::consts::PI;

use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::converter::{ConverterLaw, LockUpSpec};
use kn_drivetrain::gearbox::{AutomaticSpec, CvtSpec, DctSpec, SynchroSpec};
use kn_engine::air::AirPath;
use kn_engine::air::runners::{Phaser, Runner, Tuning, Valves};
use kn_engine::combustion::Timing;
use kn_engine::engine::{EngineSpec, Injection, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::{
    KilogramMetersSquared, Meters, Newtons, PascalSeconds, Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters,
};

const RPM: f64 = PI / 30.0;

/// A 2.0 L naturally aspirated petrol four (86 × 86 mm, 10:1) on 95 octane, about 110 kW, its
/// intake pipes tuned at some 5,000 rpm and its inlet cam moved.
pub(in crate::machines) fn engine() -> Option<EngineSpec> {
    let square = Meters::new(0.086);
    let geometry = Geometry::new(square, square, Meters::new(0.145), 10.0, 4, Cycle::FourStroke).ok()?;
    Some(EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::petrol(95.0),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2_500.0 / libm::pow(0.12, 1.75),
            blower: None,
            turbo: None,
            intercooler: 0.0,
            intercooler_loss: 0.0,
            throttle: 2.4e-3,
            idle: 1e-5,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 2e-3,
            intake_volume: 3e-3,
            exhaust_volume: 2e-3,
            tailpipe: 2e-3,
        },
        breathing: 0.90,
        tuning: Some(Tuning {
            runner: Runner { bore: 0.040, length: [0.45; 2] },
            valves: Valves::four(square.value()),
            phaser: Some(Phaser::vane()),
        }),
        friction: ChenFlynn::petrol(),
        oil: OilGrade::sae_5w30(),
        pump: OilPump::sized(4.0e5, 300.0, 5.0e5),
        reciprocating: 0.5,
        balance_shafts: true,
        inertia: 0.13,
        leak: 3e-6,
        injection: Injection::common_rail(0.0),
        spark: Spark { knock_control: true, ..Spark::typical(22.0) },
        boost: None,
        thermal: Thermal::default(),
        governor: None,
    })
}

/// Oil as thin as transmission oil is hot.
const OIL: PascalSeconds = PascalSeconds::new(0.007);

/// A pack of `faces`, some 40 N·m a face with all its pressure.
fn pack(faces: f64) -> WetSpec {
    WetSpec {
        plates: plates(faces, 0.085, 0.065, 0.12),
        piston: SquareMeters::new(0.0033),
        spring: Newtons::new(600.0),
        oil: OIL,
        gap: Meters::new(2.0e-4),
    }
}

/// A clutch's plates.
pub(in crate::machines) fn plates(faces: f64, outer: f64, inner: f64, friction: f64) -> ClutchSpec {
    ClutchSpec {
        faces,
        outer: Meters::new(outer),
        inner: Meters::new(inner),
        friction: Stribeck::flat(friction),
        runaway: KilogramMetersSquared::new(0.0),
    }
}

/// The automatic: Lepelletier's six speeds, 4.17 to 0.69 and 3.40 back, on 37 and 71 teeth, then 31, 38 and 85.
pub(super) fn automatic() -> AutomaticSpec {
    AutomaticSpec {
        first: 1.0 + 37.0 / 71.0,
        small: 85.0 / 31.0,
        large: 85.0 / 38.0,
        packs: [pack(12.0), pack(10.0), pack(10.0), pack(24.0), pack(14.0)],
        line: Pascals::from_bar(17.0),
        torque_phase: Seconds::new(0.10),
        inertia_phase: Seconds::new(0.25),
        margin: 1.3,
        release: 1.0,
        efficiency: 0.96,
    }
}

/// The twin clutch's gears, and their make.
pub(super) const TWIN: [f64; 6] = [3.62, 2.05, 1.37, 1.00, 0.80, 0.66];

pub(super) fn twin() -> DctSpec {
    DctSpec {
        clutch: plates(8.0, 0.08, 0.06, 0.12),
        clamp: Newtons::new(6_000.0),
        gears: TWIN.to_vec(),
        synchro: SynchroSpec {
            gears: Vec::new(),
            mu: 0.1,
            radius: Meters::new(0.04),
            angle: Radians::new(6.5 * PI / 180.0),
            index: RadiansPerSecond::new(2.0),
        },
        fork: Newtons::new(900.0),
        ramp: Seconds::new(0.15),
    }
}

/// The belt and its pulleys: 2.60 to 0.42.
pub(super) fn belt() -> CvtSpec {
    CvtSpec {
        range: [0.42, 2.60],
        radii: Meters::new(0.11),
        friction: 0.09,
        sheave: Radians::new(11.0 * PI / 180.0),
        track: Meters::new(0.008),
        efficiency: 0.87,
    }
}

/// The converter in front of the automatic and of the belt: 236 mm, twice the torque at a stall of some 2,300 rpm.
pub(super) fn converter() -> Option<ConverterLaw> {
    let (diameter, density) = (0.236, 850.0);
    let capacity = ConverterLaw::capacity_for(2_300.0 * RPM / libm::sqrt(165.0), diameter, density);
    ConverterLaw::new(diameter, density, capacity, 2.0, 0.86)
}

/// Its lock-up clutch: shut past the coupling point from 1,300 rpm, open under 1,100.
pub(super) fn lock_up() -> LockUpSpec {
    LockUpSpec {
        clutch: WetSpec {
            plates: plates(2.0, 0.11, 0.09, 0.12),
            piston: SquareMeters::new(0.016),
            spring: Newtons::new(300.0),
            oil: OIL,
            gap: Meters::new(5e-4),
        },
        ratio: 0.85,
        shuts: RadiansPerSecond::new(1_300.0 * RPM),
        opens: RadiansPerSecond::new(1_100.0 * RPM),
        pressure: Pascals::from_bar(8.0),
        fill: Seconds::new(0.3),
    }
}
