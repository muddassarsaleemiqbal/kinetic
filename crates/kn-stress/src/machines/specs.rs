//! The benches' and scenes' reference machines, built here as content (`kn-engine`'s, `kn-electric-machine`'s and
//! `kn-storage`'s own test machines are private to their tests): each is a copy of the validated case's, cited, so the
//! benches run what the cases checked.

use core::f64::consts::PI;

use kn_electric_machine::pmsm::{Inverter, Magnet, PmsmParams};
use kn_electric_machine::synchronous::{AvrSettings, Supply, SyncParams};
use kn_electric_machine::thermal::{Bodies, Cooling, InsulationClass, Losses, MachineHeat, copper_factor};
use kn_engine::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use kn_engine::combustion::Timing;
use kn_engine::engine::{Boost, EngineSpec, Injection, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::governor::Governor;
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_net::Node;
use kn_net::ac::{MotorCircuit, Starting};
use kn_net::dc::{DcMachine, Field, Saturation};
use kn_storage::cell::Chemistry;
use kn_storage::lead_acid::{cell_heat, cranking_cell};
use kn_storage::lithium::cell;
use kn_storage::pack::{Bms, Pack, Thermal as PackThermal};
use kn_units::{
    Amps, Coulombs, Farads, Henries, Hertz, Joules, JoulesPerKelvin, Kelvin, Kilograms, Meters, Ohms, Radians,
    RadiansPerSecond, Seconds, VoltAmperes, VoltSecondsPerRadian, Volts, Watts, WattsPerKelvin,
};

/// A genset's set speed, rad/s: a four-pole alternator at 50 Hz.
pub const SET_SPEED: f64 = 1500.0 * PI / 30.0;
/// 50 Hz in electrical rad/s.
pub const OMEGA_50: f64 = 2.0 * PI * 50.0;
/// The genset's engine, flywheel and rotor, kg·m²: `H = J ω² / 2S` = 0.30 s on 100 kVA (`kn-engine`'s MECH-06).
pub const GENSET_INERTIA: f64 = 2.43;

/// MECH-05's 4.5 L turbocharged, charge-cooled four (108 × 123 mm, the class of John Deere's 4045;
/// `kn-engine/src/engine/tests.rs`, `four_five`), with `governor`.
#[must_use]
pub fn four_five(governor: Option<Governor>) -> Option<EngineSpec> {
    let geometry =
        Geometry::new(Meters::new(0.108), Meters::new(0.123), Meters::new(0.203), 17.0, 4, Cycle::FourStroke).ok()?;
    let rated: f64 = 0.17;
    Some(EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / kn_math::det::pow(rated, 1.75),
            blower: None,
            turbo: Some(Turbo {
                compressor: Compressor::typical(0.053),
                turbine: Turbine {
                    diameter: 0.050,
                    area: 5.4e-4,
                    variable: false,
                    wastegate: 2.0e-4,
                    eta_max: 0.72,
                    bsr_best: 0.7,
                },
                rotor: Rotor::scaled(0.053),
            }),
            intercooler: 0.75,
            intercooler_loss: 8e3 / (rated * rated),
            throttle: 0.0,
            idle: 0.0,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 6e-3,
            intake_volume: 2e-3,
            exhaust_volume: 3e-3,
            tailpipe: 0.0,
        },
        breathing: 0.92,
        tuning: None,
        friction: ChenFlynn::diesel(),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(4.0e5, 2200.0 * PI / 30.0, 5.0e5),
        reciprocating: 2.2,
        balance_shafts: true,
        inertia: 1.6,
        leak: 3e-6,
        injection: Injection { soc: 6.0 * PI / 180.0, ..Injection::common_rail(0.100e-3) },
        spark: Spark::typical(25.0),
        boost: Some(Boost { limit: 2.6e5, band: 0.2e5, drive: 0.5e5, lag: 0.2, reset: 0.0 }),
        thermal: Thermal::default(),
        governor,
    })
}

/// A 10.4 L six for a 40 t dozer, about 250 kW at 1,900 rpm (the class of makers' 40 t crawlers): MECH-05's four made
/// larger by similarity (Heywood, *Internal Combustion Engine Fundamentals*, 2nd ed., 2018, §2.13: at one piston speed
/// and mean pressure, similar engines run alike). Every length is 1.155 times the four's, with half as many cylinders
/// again; so its volumes and its fuel are 2.31 times the four's, and its air, at 1/1.155 the speed, twice.
#[must_use]
pub fn ten_four(governor: Option<Governor>) -> Option<EngineSpec> {
    const LENGTH: f64 = 1.155;
    let cylinder = LENGTH * LENGTH * LENGTH;
    let six = grown(four_five(governor)?, LENGTH, 6, 1.5 * LENGTH * LENGTH)?;
    Some(EngineSpec {
        pump: OilPump::sized(4.0e5, 1900.0 * PI / 30.0, 5.0e5),
        injection: Injection { soc: six.injection.soc, ..Injection::common_rail(0.100e-3 * cylinder) },
        ..six
    })
}

/// A 6.7 L six, 150 kW at 2,000 rpm: MECH-05's four with half as many cylinders again (`grown`, at its own size), and its air with them.
#[must_use]
pub fn six_seven(governor: Option<Governor>) -> Option<EngineSpec> {
    let six = grown(four_five(governor)?, 1.0, 6, 1.5)?;
    Some(EngineSpec { pump: OilPump::sized(4.0e5, 2000.0 * PI / 30.0, 5.0e5), ..six })
}

/// A four like `four` made larger by similarity (Heywood, §2.13): every length `length` times the four's, with `cylinders`, and taking
/// `air` times its air. Its oil pump, its injection and its governor stay the four's.
fn grown(four: EngineSpec, length: f64, cylinders: usize, air: f64) -> Option<EngineSpec> {
    let g = four.geometry;
    let geometry = Geometry::new(
        Meters::new(g.bore * length),
        Meters::new(g.stroke * length),
        Meters::new(g.rod * length),
        g.compression_ratio,
        cylinders,
        g.cycle,
    )
    .ok()?;
    let cylinder = length * length * length;
    let all = f64::from(u8::try_from(cylinders).ok()?) / f64::from(u8::try_from(g.cylinders).ok()?) * cylinder;
    let turbo = four.air.turbo.map(|t| {
        let wheel = t.compressor.diameter * libm::sqrt(air);
        Turbo {
            compressor: Compressor::typical(wheel),
            turbine: Turbine {
                diameter: t.turbine.diameter * libm::sqrt(air),
                area: t.turbine.area * air,
                wastegate: t.turbine.wastegate * air,
                ..t.turbine
            },
            rotor: Rotor::scaled(wheel),
        }
    });
    Some(EngineSpec {
        geometry,
        air: AirPath {
            filter: four.air.filter / kn_math::det::pow(air, 1.75),
            blower: None,
            turbo,
            intercooler_loss: four.air.intercooler_loss / (air * air),
            boost_volume: four.air.boost_volume * all,
            intake_volume: four.air.intake_volume * all,
            exhaust_volume: four.air.exhaust_volume * all,
            ..four.air
        },
        reciprocating: four.reciprocating * cylinder,
        inertia: four.inertia * all * length * length,
        leak: four.leak * air,
        ..four
    })
}

/// MECH-06's genset engine: a 3.6 L turbocharged, charge-cooled four (98 × 120 mm) built for load acceptance
/// (`kn-engine/src/engine/genset.rs`; `docs/decisions.md` §244, §248), isochronous at 1,500 rpm, or on `droop`.
#[must_use]
pub fn genset_engine(droop: f64) -> Option<EngineSpec> {
    let geometry =
        Geometry::new(Meters::new(0.098), Meters::new(0.120), Meters::new(0.200), 17.0, 4, Cycle::FourStroke).ok()?;
    let rated: f64 = 0.13;
    Some(EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / kn_math::det::pow(rated, 1.75),
            blower: None,
            turbo: Some(Turbo {
                compressor: Compressor::typical(0.048),
                turbine: Turbine {
                    diameter: 0.045,
                    area: 2.65e-4,
                    variable: false,
                    wastegate: 2.25e-4,
                    eta_max: 0.72,
                    bsr_best: 0.7,
                },
                rotor: Rotor::scaled(0.048),
            }),
            intercooler: 0.75,
            intercooler_loss: 8e3 / (rated * rated),
            throttle: 0.0,
            idle: 0.0,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 5e-3,
            intake_volume: 2e-3,
            exhaust_volume: 2.5e-3,
            tailpipe: 0.0,
        },
        breathing: 0.92,
        tuning: None,
        friction: ChenFlynn::diesel(),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(4.0e5, SET_SPEED, 5.0e5),
        reciprocating: 2.0,
        balance_shafts: true,
        inertia: GENSET_INERTIA,
        leak: 3e-6,
        injection: Injection { soc: 4.0 * PI / 180.0, smoke_lambda: 1.18, ..Injection::common_rail(0.115e-3) },
        spark: Spark::typical(25.0),
        boost: Some(Boost { limit: 3.0e5, band: 1.0e5, drive: 0.5e5, lag: 0.2, reset: 1.0 }),
        thermal: Thermal::default(),
        governor: Some(Governor::placed(SET_SPEED, droop, GENSET_INERTIA, 650.0, 10.0)),
    })
}

/// MECH-06's alternator: 100 kVA, 400 V, four poles, with the per-unit reactances and time constants its maker gives a machine of 85 kVA (Stamford
/// UCI224G, winding 311, at 400 V and 50 Hz: `X_d` 2.20, `X_q` 1.01, `X'_d` 0.17, `X''_d` 0.12, `T'_do` 0.75 s, `T''_d` 8 ms, so
/// `T''_do = T''_d X'_d / X''_d`; 0.055 Ω a phase). The quadrature damper's time constant and the damping are not in it
/// (estimates). AC-08's machine of `validation.md` is `kn-electric-machine`'s.
#[must_use]
pub const fn alternator() -> SyncParams {
    SyncParams {
        rating: VoltAmperes::new(100e3),
        line: Volts::new(400.0),
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA_50),
        xd: 2.20,
        xq: 1.01,
        xd1: 0.17,
        xd2: 0.12,
        ra: 0.03,
        td0: Seconds::new(0.75),
        td0_2: Seconds::new(0.0113),
        tq0_2: Seconds::new(0.05),
        damping: 2.0,
    }
}

/// The sizes of generating set the benches have.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Genset {
    /// MECH-06's: 100 kVA.
    Hundred,
    /// A ship's: 250 kVA, MECH-06's made larger by similarity at the same speed: a 9.0 L six, 116 × 142 mm, taking 2.5 times the air and
    /// the fuel, on an alternator with the same per-unit constants.
    TwoFifty,
}

impl Genset {
    /// How many of MECH-06's it is.
    const fn size(self) -> f64 {
        match self {
            Self::Hundred => 1.0,
            Self::TwoFifty => 2.5,
        }
    }

    /// Its engine, its governor's droop `droop`. `None` if it cannot be built.
    #[must_use]
    pub fn engine(self, droop: f64) -> Option<EngineSpec> {
        // Six cylinders for four, each `2.5 / 1.5` times as large.
        const LENGTH: f64 = 1.185_631;
        let four = genset_engine(droop)?;
        if self == Self::Hundred {
            return Some(four);
        }
        let (size, fuel) = (self.size(), 0.115e-3 * LENGTH * LENGTH * LENGTH);
        let six = grown(four, LENGTH, 6, size)?;
        Some(EngineSpec {
            pump: OilPump::sized(4.0e5, SET_SPEED, 5.0e5),
            inertia: self.inertia(),
            injection: Injection {
                soc: six.injection.soc,
                smoke_lambda: six.injection.smoke_lambda,
                ..Injection::common_rail(fuel)
            },
            governor: Some(Governor::placed(SET_SPEED, droop, self.inertia(), 650.0 * size, 10.0)),
            ..six
        })
    }

    /// Its alternator.
    #[must_use]
    pub const fn alternator(self) -> SyncParams {
        let small = alternator();
        SyncParams { rating: VoltAmperes::new(100e3 * self.size()), ..small }
    }

    /// Its turning parts' inertia, kg·m²: `H` = 0.30 s whatever its size.
    #[must_use]
    pub const fn inertia(self) -> f64 {
        GENSET_INERTIA * self.size()
    }

    /// Its breaker's rated current, one size over its own (144 A, 361 A).
    #[must_use]
    pub const fn breaker(self) -> Amps {
        match self {
            Self::Hundred => Amps::new(250.0),
            Self::TwoFifty => Amps::new(400.0),
        }
    }
}

/// The alternator's regulator: `kn-electric-machine`'s AC-08 PI (kp 10, ki 20 per unit), a 0.05 s exciter, a ceiling
/// of 5 per unit, shunt-fed; `droop` its reactive droop.
#[must_use]
pub const fn regulator(droop: f64) -> AvrSettings {
    AvrSettings {
        set: 1.0,
        kp: 10.0,
        ki: 20.0,
        droop,
        knee: 0.0,
        ceiling: 5.0,
        exciter: Seconds::new(0.05),
        supply: Supply::Shunt,
    }
}

/// ST-02's 90 Ah, 760 CCA starting battery (SAE J537's rating fitted, `docs/decisions.md` §183, §545) at `celsius`: 23 kg,
/// which holds 4.1 kJ/K a cell, and 0.5 W/K a cell to the air (an estimate, §308).
#[must_use]
pub fn starting_battery(celsius: f64) -> Option<Pack> {
    let heat = cell_heat(Kilograms::new(23.0));
    let spec = cranking_cell(Coulombs::from_amp_hours(90.0), 1.25, Amps::new(760.0), heat)?;
    let thermal = PackThermal {
        heat_capacity: heat,
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(0.5),
        coolant: Kelvin::from_celsius(celsius)?,
    };
    Some(Pack::new(spec, 6, thermal))
}

/// A heavy-duty 12 V starter: EM-01's test starter (`kn-net-dc`; `k` 0.05 V·s/rad at `Φ = 1`, `Φ = 0.05 + tanh(i /
/// 300 A)`, 0.1 mH windings, 1 V brushes) with half its copper, armature 4 mΩ and series field 3 mΩ (estimates: a
/// diesel's starter carries about twice a car starter's current).
#[must_use]
pub fn starter(positive: Node) -> DcMachine {
    let field = Field::Series {
        resistance: Ohms::new(0.003),
        inductance: Henries::new(1e-4),
        saturation: Saturation { saturated: 1.0, knee: Amps::new(300.0), residual: 0.05 },
    };
    let k = VoltSecondsPerRadian::new(0.05);
    DcMachine::series(positive, Node::REFERENCE, k, Ohms::new(0.004), Henries::new(1e-4), field)
        .with_brushes(Volts::new(1.0), Amps::new(20.0))
        .with_brush_life(Coulombs::new(5.6e7), Radians::new(2.4e7))
        .with_burst(RadiansPerSecond::new(1_600.0))
}

/// The starter's heat (**estimates** for a 12 kg direct-drive starter): its armature's copper and commutator hold 700 J/K and
/// pass 8 W/K to the 5.5 kJ/K of iron round them, which gives still air 1.5 W/K; class H, as heavy starters are wound.
/// Its brushes last some 40,000 one-second cranks at 700 A and 300 rad/s, and its armature flies apart past 15,000 rpm.
#[must_use]
pub fn starter_heat(ambient: Kelvin) -> MachineHeat {
    let bodies = Bodies {
        winding: JoulesPerKelvin::new(700.0),
        frame: Some((JoulesPerKelvin::new(5_500.0), WattsPerKelvin::new(8.0))),
        rotor: None,
    };
    let cooling = Cooling {
        natural: WattsPerKelvin::new(1.5),
        fan: WattsPerKelvin::new(0.0),
        rated_speed: RadiansPerSecond::new(300.0),
    };
    MachineHeat::new(bodies, cooling, InsulationClass::H, InsulationClass::H, ambient)
}

/// The starter's pinion to the ring gear, armature turns a crank turn (an estimate: a 9-tooth pinion on a 144-tooth
/// ring, a heavy-duty direct-drive starter's range).
pub const STARTER_RATIO: f64 = 16.0;
/// The starter armature's inertia, kg·m² (EM-01's cranking rig's).
pub const STARTER_INERTIA: f64 = 0.002;

/// AC-04's motor (`validation.md` §2.2; `kn-net-ac`'s motor tests): 15 kW, four poles, 400 V, 50 Hz, its
/// star-equivalent circuit per phase. At full load it runs at `s` = 0.028 drawing 22.05 A; locked, 128.8 A.
#[must_use]
pub const fn ac04() -> MotorCircuit {
    MotorCircuit {
        r1: Ohms::new(0.35),
        x1: Ohms::new(0.85),
        r2: Ohms::new(0.30),
        x2: Ohms::new(0.85),
        outer: None,
        xm: Ohms::new(28.0),
        rc: None,
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA_50),
    }
}

/// AC-04's motor's heat: its winding insulated to class F and held to class B's rise at full load, as IE3 motors are
/// (`validation.md` THM-04, whose 19.36 kJ/K it has), in air at `ambient`.
#[must_use]
pub fn ac04_heat(ambient: Kelvin) -> MachineHeat {
    // Its circuit at full load, 82.4 N·m, drawing 22.05 A: its winding's loss at 120 °C, its cage's at the slip it has at
    // some 80 °C, 0.0355 against 0.028 at 20 °C, and no core's, which the circuit leaves out.
    let hot = copper_factor(Kelvin::from_celsius(120.0).unwrap_or(ambient));
    let copper = 3.0 * 22.05 * 22.05 * 0.35 * hot;
    let rated =
        Losses { copper: Watts::new(copper), core: Watts::ZERO, rotor: Watts::new(82.4 * 0.5 * OMEGA_50 * 0.0355) };
    let speed = RadiansPerSecond::new(0.972 * OMEGA_50 / 2.0);
    let classes = (InsulationClass::F, InsulationClass::B);
    MachineHeat::enclosed(19_360.0 / 12_565.2, (&rated, speed), classes, ambient)
}

/// A workshop's 1.5 kW, 230 V, 50 Hz compressor motor, four poles: its main winding, and its starting winding with 200 µF in it
/// (`kn-net-ac`'s test motor: estimates that give 9 N·m at 3 % slip and twice that at standstill), with 60 W of core loss.
#[must_use]
pub const fn workshop_motor() -> (MotorCircuit, Starting) {
    let circuit = MotorCircuit {
        r1: Ohms::new(1.1),
        x1: Ohms::new(1.7),
        r2: Ohms::new(1.5),
        x2: Ohms::new(1.7),
        outer: None,
        xm: Ohms::new(38.0),
        rc: Some(Ohms::new(230.0 * 230.0 / 60.0)),
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA_50),
    };
    let starting = Starting {
        turns: 1.2,
        resistance: Ohms::new(2.5),
        reactance: Ohms::new(2.4),
        capacitor: Farads::new(200e-6),
        loss: Ohms::new(0.5),
        switch: (0.75, 0.5),
    };
    (circuit, starting)
}

/// Its heat, starting at `ambient`: insulated to class F and designed to class B's rise at full load, half as heavy as the measured 4 kW
/// motor `MachineHeat::enclosed` scales (an estimate).
#[must_use]
pub fn workshop_heat(ambient: Kelvin) -> MachineHeat {
    let hot = copper_factor(Kelvin::from_celsius(120.0).unwrap_or(ambient));
    let rated = Losses { copper: Watts::new(12.9 * 12.9 * 1.1 * hot), core: Watts::new(60.0), rotor: Watts::new(85.0) };
    let speed = RadiansPerSecond::new(0.97 * OMEGA_50 / 2.0);
    MachineHeat::enclosed(0.5, (&rated, speed), (InsulationClass::F, InsulationClass::B), ambient)
}

/// EM-05's interior PMSM (`kn-electric-machine`'s PMSM tests): `L_d` 0.25 mH and `L_q` 0.60 mH (the validation
/// case's), 4 pole pairs, 0.08 Wb, 10 mΩ and a 400 A peak limit (estimates typical of an 80 kW traction machine).
#[must_use]
pub const fn em05() -> PmsmParams {
    PmsmParams {
        pole_pairs: 4,
        ld: Henries::new(0.25e-3),
        lq: Henries::new(0.60e-3),
        flux: VoltSecondsPerRadian::new(0.08),
        remanence: -0.0011,
        rs: Ohms::new(0.01),
        current: Amps::new(400.0),
    }
}

/// What its iron loses ([`kn_electric_machine::pmsm::TractionDrive::with_iron`]): set so that at 80 kW and 7,000 rpm it is as efficient as a motor of
/// its size measured, over 97 % (`machines/axle/tests.rs`).
pub const EM05_IRON: f64 = 1.5;

/// Its magnets: N38UH (Arnold Magnetic Technologies, sintered neodymium catalogue, 2015: 1.26 T, at least 1,990 kA/m, −0.12 and
/// −0.51 % a kelvin); a recoil permeability of 1.05, worked at 0.8 of their remanence with 0.7 of the stator's flux
/// through them (estimates of an interior magnet's).
#[must_use]
pub const fn em05_magnet() -> Magnet {
    Magnet {
        remanence: 1.26,
        coercivity: 1.99e6,
        coefficients: (-0.0012, -0.0051),
        recoil: 1.05,
        working: 0.8,
        linked: 0.7,
    }
}

/// Its heat, all of it and its coolant at `coolant`: 5 kg of copper, 25 kg of core and housing in a coolant jacket, and a 12 kg
/// rotor warmed across the air gap (estimates of an 80 kW traction machine's), insulated to class H.
#[must_use]
pub fn em05_heat(coolant: Kelvin) -> MachineHeat {
    let bodies = Bodies {
        winding: JoulesPerKelvin::new(1_900.0),
        frame: Some((JoulesPerKelvin::new(12_000.0), WattsPerKelvin::new(120.0))),
        rotor: Some((JoulesPerKelvin::new(5_500.0), WattsPerKelvin::new(10.0))),
    };
    let jacket = Cooling {
        natural: WattsPerKelvin::new(250.0),
        fan: WattsPerKelvin::new(0.0),
        rated_speed: RadiansPerSecond::new(1.0),
    };
    MachineHeat::new(bodies, jacket, InsulationClass::H, InsulationClass::H, coolant)
}

/// EM-05's inverter: a 600 A, 750 V IGBT module set (estimates, as `kn-electric-machine`'s test), switching at the 5 kHz of the measured one
/// whose efficiency it has (`machines/axle/tests.rs`).
#[must_use]
pub const fn traction_inverter() -> Inverter {
    Inverter {
        knee: Volts::new(0.8),
        on: Ohms::new(2e-3),
        switching: Joules::new(0.06),
        reference_voltage: Volts::new(400.0),
        reference_current: Amps::new(300.0),
        frequency: Hertz::new(5e3),
    }
}

/// An EV pack: 96 NMC cells of 50 Ah in series (about 355 V, 18 kWh; an estimate of a small car's), each 900 J/K, 1 W/K
/// to its neighbours and 2 W/K to its cold plate at 25 °C (estimates), behind the design's NMC BMS (2.8–4.2 V, 400 A,
/// 60 °C, no charge below 0 °C), its contactors asked to close (they pre-charge first).
#[must_use]
pub fn ev_pack() -> Option<Pack> {
    let thermal = PackThermal {
        heat_capacity: JoulesPerKelvin::new(900.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(2.0),
        coolant: Kelvin::from_celsius(25.0)?,
    };
    let mut pack = Pack::new(cell(Chemistry::Nmc, EV_AMP_HOURS), EV_SERIES, thermal).with_bms(Bms::new(
        (2.8, 4.2),
        400.0,
        273.15 + 60.0,
        273.15,
    ));
    pack.bms_mut()?.close();
    Some(pack)
}

/// The EV pack's cells in series and each one's capacity, Ah.
pub const EV_SERIES: usize = 96;
/// See [`EV_SERIES`].
pub const EV_AMP_HOURS: f64 = 50.0;
