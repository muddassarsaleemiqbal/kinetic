//! ENG-01: the brake efficiency across bore sizes at equal mean piston speed: a 50 mm garden single, an 84 mm pickup
//! six and a 170 mm genset V12, each with the air path, friction class and combustion system of its class
//! (`machines-engines.md` §3.2 names the three; decisions §243). Every specification is an estimate of its class.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::Meters;

use super::*;
use crate::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::spec::{Cycle, Fuel, Geometry, Layout};

const DT: f64 = 1.0 / 240.0;

/// The diesels' compression ratio, and the garden engine's (a spark engine is knock-limited to about 8–9).
const DIESEL_RC: f64 = 17.0;
const GARDEN_RC: f64 = 8.5;

/// An engine of `n` cylinders, `bore` × `stroke` (m), rod two strokes, its friction class moved to its bore, naturally
/// aspirated through open ports until a class adds its parts.
fn shell(bore: f64, stroke: f64, rc: f64, n: usize, layout: Layout, fuel: Fuel) -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(bore), Meters::new(stroke), Meters::new(2.0 * stroke), rc, n, Cycle::FourStroke)
            .unwrap();
    let swept = geometry.swept();
    let litres = 1e3 * swept * geometry.count();
    let class = if fuel.is_diesel() { ChenFlynn::diesel() } else { ChenFlynn::petrol() };
    EngineSpec {
        geometry,
        layout,
        fuel,
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 0.0,
            blower: None,
            turbo: None,
            intercooler: 0.0,
            intercooler_loss: 0.0,
            throttle: 0.0,
            idle: 0.0,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 1e-3 * litres,
            intake_volume: 1e-3 * litres,
            exhaust_volume: 1e-3 * litres,
            tailpipe: 2e-3 * litres,
        },
        breathing: 0.92,
        tuning: None,
        friction: class.at_bore(bore),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(4.0e5, 200.0, 5.0e5),
        reciprocating: 2.0 * 1000.0 * swept,
        balance_shafts: false,
        inertia: 0.5 * litres,
        leak: 3e-6,
        injection: Injection { soc: 2.0 * PI / 180.0, ..Injection::common_rail(0.0) },
        spark: Spark::typical(25.0),
        boost: None,
        thermal: Thermal::default(),
        governor: None,
    }
}

/// The garden engine: a 50 × 55 mm air-cooled single, spark-ignited on 87 RON at `r_c` 8.5, carburetted rich (`λ`
/// 0.87 at full throttle) through a 16 mm throat (`η_v` 0.80), a fixed magneto spark at 25° before TDC and a slow 70°
/// burn in a quiescent chamber, with no knock control.
pub fn garden() -> EngineSpec {
    let mut s = shell(0.050, 0.055, GARDEN_RC, 1, Layout::Inline, Fuel::petrol(87.0));
    s.oil = OilGrade::sae_5w30();
    s.air.throttle = 2.0e-4;
    s.air.idle = 1e-6;
    s.breathing = 0.80;
    s.spark = Spark { knock_control: false, lambda: 0.87, duration: 70.0 * PI / 180.0, ..Spark::typical(25.0) };
    s
}

/// A turbocharged, charge-cooled direct-injection diesel whose turbocharger is sized for `boost` (Pa absolute) at
/// mean piston speed `sp`, its full rack at `lambda` on that boost: the turbine and compressor scaled from MECH-05's
/// 4.5 L by the rated air flow (diameters as its square root, areas as it).
pub(super) fn charged(
    geometry: (f64, f64, usize, Layout),
    boost: f64,
    sp: f64,
    lambda: f64,
    variable: bool,
) -> EngineSpec {
    let (bore, stroke, n, layout) = geometry;
    let mut s = shell(bore, stroke, DIESEL_RC, n, layout, Fuel::diesel());
    let swept = s.geometry.swept();
    let litres = 1e3 * swept * s.geometry.count();
    let rho = boost / (287.0 * 320.0);
    let flow = 0.92 * rho * swept * s.geometry.count() * (sp * PI / stroke) / (4.0 * PI);
    let r = flow / 0.17;
    let d = 0.053 * det::sqrt(r);
    s.air.filter = 2500.0 / det::pow(flow, 1.75);
    s.air.turbo = Some(Turbo {
        compressor: Compressor::typical(d),
        turbine: Turbine {
            diameter: 0.050 * det::sqrt(r),
            area: 5.4e-4 * r,
            variable,
            wastegate: if variable { 0.0 } else { 2.0e-4 * r },
            eta_max: 0.72,
            bsr_best: 0.7,
        },
        rotor: Rotor::scaled(d),
    });
    (s.air.intercooler, s.air.intercooler_loss, s.air.tailpipe) = (0.75, 8e3 / (flow * flow), 0.0);
    (s.air.boost_volume, s.air.intake_volume, s.air.exhaust_volume) =
        (1.3e-3 * litres, 0.5e-3 * litres, 0.7e-3 * litres);
    s.boost = Some(Boost { limit: boost, band: 0.2e5, drive: 0.5e5, lag: 0.2, reset: 0.0 });
    s.injection.full = 0.92 * rho * swept / (14.5 * lambda);
    s
}

/// The pickup diesel: an 84 × 90 mm inline six on a VGT at 2.6 bar, full rack at `λ` 1.7.
pub fn pickup() -> EngineSpec {
    charged((0.084, 0.090, 6, Layout::Inline), 2.6e5, 8.0, 1.7, true)
}

/// The genset V12: 170 × 190 mm at 60°, a wastegated turbocharger at 3.0 bar, full rack at `λ` 1.8.
pub fn genset() -> EngineSpec {
    charged((0.170, 0.190, 12, Layout::Vee(PI / 3.0)), 3.0e5, 8.0, 1.8, false)
}

/// One full-load point at mean piston speed `sp` (m/s), held by a dynamometer that brings the engine up from 75 % of
/// it over the first 10 s (so a turbocharger spools as it would on the way there), then holds it 20 s.
pub struct Point {
    /// Brake efficiency over the last 10 s.
    pub efficiency: f64,
    /// Wall heat and friction over the last 10 s, as shares of the fuel's heat.
    pub wall: f64,
    /// See `wall`.
    pub friction: f64,
    /// Brake mean effective pressure over the last 10 s, bar.
    pub bmep: f64,
    /// The first law's error over the whole run, as a share of the fuel's heat.
    pub law: f64,
}

/// Runs the point on a warm day at sea level.
pub fn point(spec: EngineSpec, sp: f64) -> Point {
    point_in(spec, sp, (101_325.0, 293.15, 0.0))
}

/// Runs the point in air of this pressure (Pa) and temperature (K), and this share of the pressure water vapour's.
pub fn point_in(spec: EngineSpec, sp: f64, (p_ambient, t_ambient, vapour): (f64, f64, f64)) -> Point {
    let target = sp * PI / spec.geometry.stroke;
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let (mut theta, mut work, mut total, mut start) = (0.0, 0.0, 0.0, Books::default());
    for k in 0..240_u32 * 30 {
        let omega = target * (0.75 + 0.25 * (f64::from(k) / 2400.0).min(1.0));
        // It is brought up to its place with its boost on, as a machine climbs there.
        let up = (f64::from(k) / 2400.0).min(1.0);
        let to = |from: f64, there: f64| from + (there - from) * up;
        let air = (to(101_325.0, p_ambient), to(293.15, t_ambient));
        let warm = Inputs::warm(theta, omega, DT, 1.0);
        let out = e.step(&Inputs { p_ambient: air.0, t_ambient: air.1, vapour, ..warm });
        theta += omega * DT;
        let w = (out.torque - out.damping * omega) * omega * DT;
        total += w;
        if k == 240 * 20 {
            start = e.books;
        }
        if k > 240 * 20 {
            work += w;
        }
    }
    let b = e.books;
    let q = b.chemical - start.chemical;
    let g = &e.spec.geometry;
    let cycles = 10.0 * target / e.table.period;
    let out = total + b.friction + b.wall + b.blowby + b.exhaust + b.unburnt();
    Point {
        efficiency: work / q,
        wall: (b.wall - start.wall) / q,
        friction: (b.friction - start.friction) / q,
        bmep: work / (g.swept() * g.count() * cycles) / 1e5,
        law: (out - b.chemical).abs() / b.chemical,
    }
}

#[test]
fn eng_01_efficiency_rises_with_bore_from_a_garden_single_to_a_genset_v12() {
    // ENG-01: η_b 24 ± 3 % → 40 ± 3 % → 44 ± 3 % at each equal S̄p of 6, 8 and 10 m/s, and the first law within 0.5 %
    // for every run. The diesels share r_c 17; the garden engine, a spark engine, runs at its own 8.5 (decisions §243).
    for sp in [6.0, 8.0, 10.0] {
        let mut last = 0.0;
        for (name, spec, want) in
            [("50 mm garden", garden(), 0.24), ("84 mm pickup", pickup(), 0.40), ("170 mm genset", genset(), 0.44)]
        {
            let p = point(spec, sp);
            println!(
                "{sp} m/s, {name}: η_b {:.1} %, BMEP {:.1} bar, wall {:.1} % and friction {:.1} % of the fuel, \
                 first law off {:.3} %",
                100.0 * p.efficiency,
                p.bmep,
                100.0 * p.wall,
                100.0 * p.friction,
                100.0 * p.law
            );
            assert!(p.law < 0.005, "first law off {}", p.law);
            assert!(p.efficiency > last, "{name} at {sp} m/s: {} after {last}", p.efficiency);
            assert!(
                (p.efficiency - want).abs() <= 0.03,
                "{name} at {sp} m/s: η_b {} against {want} ± 0.03",
                p.efficiency
            );
            last = p.efficiency;
        }
    }
}

/// What thin, hot and damp air take (`air-water-atmosphere.md` §1.2, §2.1). The garden engine, which draws its own air,
/// loses what ISO 1585's correction for a spark engine says it does, `P ∝ p_dry^1.2 T^−0.6`, within 3 % of its power up to
/// 3,000 m and on a hot, damp day. The pickup's turbocharger makes up the height: it keeps its power to 3,000 m, its
/// wheel held under the speed it would burst at.
#[test]
fn thin_hot_and_damp_air_takes_power_as_iso_1585_has_it() {
    let sea = (101_325.0, 288.15, 0.0);
    let garden_at = |air| point_in(garden(), 8.0, air).bmep;
    let pickup_at = |air| point_in(pickup(), 8.0, air).bmep;
    let (g0, p0) = (garden_at(sea), pickup_at(sea));
    for (what, air) in [
        ("1,500 m", (84_556.0, 278.4, 0.0)),
        ("3,000 m", (70_121.0, 268.66, 0.0)),
        ("38 °C", (101_325.0, 311.15, 0.0)),
        ("38 °C and saturated", (101_325.0, 311.15, 0.0655)),
    ] {
        let (p, t, vapour): (f64, f64, f64) = air;
        let iso = det::pow(p * (1.0 - vapour) / sea.0, 1.2) * det::pow(sea.1 / t, 0.6);
        let (g, d) = (garden_at(air) / g0, pickup_at(air) / p0);
        println!("{what}: garden {g:.3} (ISO 1585 {iso:.3}), pickup {d:.3}");
        assert!((g - iso).abs() < 0.03, "{what}: {g} against {iso}");
        assert!((0.97..1.02).contains(&d), "{what}: the pickup keeps {d}");
    }
}
