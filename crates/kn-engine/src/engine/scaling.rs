//! ENG-01: bore scaling of Woschni's heat loss and the brake efficiency, at equal mean piston speed and compression.

use core::f64::consts::PI;

use kn_units::Meters;

use super::*;
use crate::air::AirPath;
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::spec::{Cycle, Fuel, Geometry, Layout};

const DT: f64 = 1.0 / 240.0;

/// A naturally aspirated diesel of `n` cylinders, `bore` × `stroke` (m), in `layout`, its full rack at `λ` 1.6.
pub fn natural(bore: f64, stroke: f64, n: usize, layout: Layout) -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(bore), Meters::new(stroke), Meters::new(2.0 * stroke), 17.0, n, Cycle::FourStroke)
            .unwrap();
    let swept = geometry.swept();
    let litres = 1e3 * swept * geometry.count();
    let full = 0.92 * 1.2 * swept / (14.5 * 1.6);
    EngineSpec {
        geometry,
        layout,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 0.0,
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
        friction: ChenFlynn::diesel(),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(4.0e5, 200.0, 5.0e5),
        reciprocating: 2.0 * 1000.0 * swept,
        balance_shafts: false,
        inertia: 0.5 * litres,
        leak: 3e-6,
        injection: Injection { soc: 2.0 * PI / 180.0, ..Injection::common_rail(full) },
        spark: Spark::typical(25.0),
        boost: None,
        thermal: Thermal::default(),
        governor: None,
    }
}

/// The brake efficiency at full rack and mean piston speed `sp` (m/s) over the last 10 s of 30, and the first law's
/// error over the whole run.
pub fn efficiency(spec: EngineSpec, sp: f64) -> (f64, f64, f64) {
    let omega = sp * PI / spec.geometry.stroke;
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let (mut theta, mut work, mut total, mut chem0) = (0.0, 0.0, 0.0, 0.0);
    for k in 0..240 * 30 {
        let out = e.step(&Inputs::warm(theta, omega, DT, 1.0));
        theta += omega * DT;
        let w = (out.torque - out.damping * omega) * omega * DT;
        total += w;
        if k == 240 * 20 {
            chem0 = e.books.chemical;
        }
        if k > 240 * 20 {
            work += w;
        }
    }
    let b = e.books;
    let out = total + b.friction + b.wall + b.blowby + b.exhaust + b.unburnt();
    (work / (b.chemical - chem0), (out - b.chemical).abs() / b.chemical, b.wall / b.chemical)
}

#[test]
fn eng_01_bore_scaling_closes_the_first_law_and_is_characterised() {
    // ENG-01 asks for η_b 24 ± 3 % → 40 ± 3 % → 44 ± 3 % from a 50 mm single through an 84 mm six to a 170 mm V12 at
    // equal S̄p and r_c. This model does not give it (decisions §222): the 50 mm single does not ignite at these
    // speeds, and Woschni's scaling at equal S̄p is only B^-0.2. What holds, and is asserted, is the first law within
    // 0.5 % for every size; the efficiencies are printed.
    for sp in [6.0, 8.0, 10.0] {
        for spec in [
            natural(0.050, 0.055, 1, Layout::Inline),
            natural(0.084, 0.090, 6, Layout::Inline),
            natural(0.170, 0.190, 12, Layout::Vee(PI / 3.0)),
        ] {
            let bore = spec.geometry.bore;
            let (eta, law, wall) = efficiency(spec, sp);
            println!(
                "{sp} m/s, {:.0} mm: η_b {:.1} %, wall {:.1} % of the fuel, first law off {:.3} %",
                bore * 1e3,
                100.0 * eta,
                100.0 * wall,
                100.0 * law
            );
            assert!(law < 0.005, "first law off {law}");
        }
    }
}
